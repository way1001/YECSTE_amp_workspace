#include "xil_types.h"
#include "xstatus.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include "event_groups.h"
#include "cpu0_eeprom_params.h"
#include "cpu0_ch1_pipeline.h"
#include "cpu0_ch1_rt_dma.h"
#include "cpu0_quality_snapshot.h"
#include "cpu0_realtime_snapshot.h"
#define CPU0_MODBUS_COMPAT_DEFINE
#include "cpu0_modbus_compat.h"
#include "modbus/user_mb_app.h"
#include "cpu1_ecat_snapshot.h"

extern u16 *targetVariables[];
extern u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
extern USHORT usSRegHoldEEPROMBuf[S_REG_HOLDING_EEPROM_NREGS];
extern u16 ZeroVoltage;
static uint32_t g_last_quality_sample_sequence;
typedef struct {
    uint32_t start_distance_milli;
    uint32_t target_distance_milli;
    uint32_t sample_count;
    int64_t sample_sum;
} Cpu0SegmentAccumulator;

typedef struct {
    int32_t *values;
    uint32_t capacity;
    uint32_t count;
    uint32_t index;
    int64_t sum;
    int64_t sum_sq;
    int64_t sum_deviation;
} Cpu0SegmentWindow;

static uint32_t g_quality_distance_milli;
static int32_t g_cv_window_1m[CPU0_QUALITY_HISTORY_SIZE];
static int32_t g_cv_window_5m[20];
static int32_t g_cv_window_10m[10];
static Cpu0SegmentAccumulator g_segment_1m = {0U, 1000U, 0U, 0};
static Cpu0SegmentAccumulator g_segment_5m = {0U, 5000U, 0U, 0};
static Cpu0SegmentAccumulator g_segment_10m = {0U, 10000U, 0U, 0};
static Cpu0SegmentWindow g_segment_window_1m = {g_cv_window_1m, 100U, 0U, 0U, 0, 0, 0};
static Cpu0SegmentWindow g_segment_window_5m = {g_cv_window_5m, 20U, 0U, 0U, 0, 0, 0};
static Cpu0SegmentWindow g_segment_window_10m = {g_cv_window_10m, 10U, 0U, 0U, 0, 0, 0};
static void cpu0_reset_quality_segments(void);
static uint32_t g_full_distance_milli;
static int64_t g_full_raw_sum;
static int64_t g_full_raw_sum_sq;
static int64_t g_full_deviation_sum;
static uint32_t g_full_count;
static uint8_t g_full_stats_valid;

/* CPU0-owned calibration accumulators. CPU1 only publishes the real-time sample. */
static uint64_t g_cal_distance_mm;
static TickType_t g_weight_cal_last_motion;
volatile uint32_t g_weight_cal_distance_mm;
static int64_t g_cal_sum;
static uint32_t g_cal_count;
static uint32_t g_cal_target_mm;

/* 单核 adc_dma_ctrl.c 中由实时帧处理维护的状态，迁移到 CPU0 任务上下文。 */
#define CPU0_ALARM_STOP 0x0001U
#define CPU0_ALARM_D 0x0002U
#define CPU0_ALARM_TG 0x0004U
#define CPU0_ALARM_AS 0x0008U
#define CPU0_ALARM_CV 0x0010U
#define CPU0_ALARM_TP2 0x0020U
#define CPU0_ALARM_ENC 0x0040U
#define CPU0_MIN_DEFECT_LENGTH_MILLI 20000U

static int32_t g_rt_prev_valid;
static uint32_t g_rt_invalid_streak;
static uint32_t g_rt_defect_length_milli;
static int64_t g_rt_defect_sum;
static uint32_t g_rt_defect_count;
static uint32_t g_rt_defect_total;
static uint32_t g_rt_defect_history[6];
static uint32_t g_rt_elapsed_ms;
static uint32_t g_rt_stop_distance_milli;
static uint32_t g_rt_stop_timer_frames;
static uint32_t g_rt_previous_alarm_bits;

static int32_t cpu0_abs_i32(int32_t value)
{
    return value < 0 ? -value : value;
}

static uint32_t cpu0_process_rt_quality(const Cpu0Ch1RealtimeSnapshot *snapshot,
                                        const Cpu0RealtimeSnapshot *control,
                                        Cpu0QualitySnapshot *quality)
{
    int32_t delta = (int32_t)FrontCalibration - (int32_t)ZeroVoltage;
    int32_t min_valid;
    int32_t max_valid;
    int32_t defect_threshold;
    int32_t tp2_threshold;
    uint32_t frame_distance_milli = quality->frame_distance_milli;
    uint32_t point_distance_milli = frame_distance_milli / CPU0_RT_SAMPLES;
    uint32_t alarm_bits = control->alarm_bits & (CPU0_ALARM_D | CPU0_ALARM_ENC);
    uint32_t valid_count = 0U;
    int64_t valid_sum = 0;
    unsigned i;
    unsigned history_index;
    const int monitoring_speed = quality->line_speed_milli > (uint32_t)TGMinSpeed * 1000U;
    const int monitoring_enabled = monitoring_speed && TotalMonitorSwitch &&
        (StateQuantity & 1U) != 0U;

    for (i = 0U; i < 6U; ++i)
        quality->defect_history[i] = g_rt_defect_history[i];
    quality->defect_count = g_rt_defect_total;

    if (delta < 100) delta = 100;
    defect_threshold = (int32_t)FrontCalibration +
        (int32_t)((float)delta * (0.2f + (float)TP1CountLimit / 10000.0f));
    tp2_threshold = (int32_t)FrontCalibration +
        (int32_t)((float)delta * (0.2f + (float)TP2StopLimit / 10000.0f));
    min_valid = (int32_t)FrontCalibration - 2 * delta;
    max_valid = (int32_t)FrontCalibration + 2 * delta;
    if (min_valid < 0) min_valid = 0;

    if (control->primary_speed_milli == 0U) {
        cpu0_reset_quality_segments();
        g_rt_prev_valid = 0;
        g_rt_invalid_streak = 0U;
        g_rt_defect_length_milli = 0U;
        g_rt_defect_sum = 0;
        g_rt_defect_count = 0U;
        g_rt_stop_timer_frames = 0U;
        g_rt_stop_distance_milli = 0U;
        g_rt_previous_alarm_bits = 0U;
        quality->window_1m_ready = 0U;
        quality->window_5m_ready = 0U;
        quality->window_10m_ready = 0U;
        quality->cv_1m_raw = 0;
        quality->cv_5m_raw = 0;
        quality->cv_10m_raw = 0;
        quality->a_1m = 0;
        quality->a_5m = 0;
        quality->a_10m = 0;
        alarm_bits = 0U;
    }

    for (i = 0U; i < snapshot->sample_count && i < CPU0_RT_SAMPLES; ++i) {
        int32_t value = snapshot->samples[i];
        int valid = value >= min_valid && value <= max_valid;
        if (valid && g_rt_prev_valid != 0) {
            valid = cpu0_abs_i32(value - g_rt_prev_valid) <= delta;
        }
        if (valid) {
            valid_sum += value;
            ++valid_count;
            g_rt_prev_valid = value;
            g_rt_invalid_streak = 0U;
            if (control->primary_speed_milli != 0U) {
                g_rt_defect_length_milli += point_distance_milli;
                g_rt_defect_sum += value;
                ++g_rt_defect_count;
                if (g_rt_defect_length_milli >= CPU0_MIN_DEFECT_LENGTH_MILLI &&
                    g_rt_defect_count != 0U) {
                    int32_t average = (int32_t)(g_rt_defect_sum / g_rt_defect_count);
                    if (average > defect_threshold) {
                        ++g_rt_defect_total;
                        ++g_rt_defect_history[0];
                        quality->defect_count = g_rt_defect_total;
                        quality->defect_history[0] = g_rt_defect_history[0];
                    }
                    if (monitoring_enabled && TP2MonitorSwitch && average > tp2_threshold) {
                        int32_t denominator = (int32_t)FrontCalibration - (int32_t)ZeroVoltage;
                        if (denominator > 0) {
                            int32_t percent = ((average - (int32_t)FrontCalibration) * 10000) /
                                               denominator - 2000;
                            if (percent < 0) percent = 0;
                            quality->tp2_alarm_value = percent > 65535 ? 65535 : percent;
                        }
                        alarm_bits |= CPU0_ALARM_TP2;
                    }
                    g_rt_defect_length_milli = 0U;
                    g_rt_defect_sum = 0;
                    g_rt_defect_count = 0U;
                }
            }
        } else if (value >= 0 && value < 16383) {
            if (value >= min_valid && value <= max_valid && ++g_rt_invalid_streak >= 10U) {
                g_rt_prev_valid = (int32_t)FrontCalibration;
                g_rt_invalid_streak = 0U;
            }
        }
    }

    if (valid_count != 0U) {
        quality->sample_average = (int32_t)(valid_sum / valid_count);
        quality->sample_count = valid_count;
        quality->thickness_raw = quality->sample_average;
    }

    if (control->primary_speed_milli != 0U &&
        (StateQuantity & 1U) != 0U) {
        g_rt_elapsed_ms += 20U;
        if (g_rt_elapsed_ms >= 7200000U) {
            for (history_index = 5U; history_index > 0U; --history_index)
                g_rt_defect_history[history_index] = g_rt_defect_history[history_index - 1U];
            g_rt_defect_history[0] = 0U;
            g_rt_defect_total = 0U;
            g_rt_elapsed_ms = 0U;
        }
        for (history_index = 0U; history_index < 6U; ++history_index)
            quality->defect_history[history_index] = g_rt_defect_history[history_index];
        if (monitoring_speed && TGMonitorSwitch &&
            (control->output_thickness_um < TGMinDistance ||
             control->output_thickness_um > TGMaxDistance)) {
            alarm_bits |= CPU0_ALARM_TG;
        }
        if (monitoring_enabled) {
            /* 与单核一致，停车长度用于选择统计窗口，单位为 m。 */
            const int cv_ready = CVStopLength >= 100U ? g_full_stats_valid :
                (CVStopLength >= 10U ? quality->window_10m_ready : quality->window_1m_ready);
            const int as_ready = ASStopLength >= 100U ? g_full_stats_valid :
                (ASStopLength >= 10U ? quality->window_10m_ready : quality->window_1m_ready);
            const int32_t cv = CVStopLength >= 100U ? quality->cv_full_raw :
                (CVStopLength >= 10U ? quality->cv_10m_raw : quality->cv_1m_raw);
            const int32_t as = ASStopLength >= 100U ? quality->a_full :
                (ASStopLength >= 10U ? quality->a_10m : quality->a_1m);
            if (CVMonitorSwitch && cv_ready && cv > (int32_t)CVStopLimit) {
                alarm_bits |= CPU0_ALARM_CV;
                quality->cv_alarm_value = cv;
            }
            if (ASMonitorSwitch && as_ready && cpu0_abs_i32(as) > (int32_t)ASStopLimit) {
                alarm_bits |= CPU0_ALARM_AS;
                quality->as_alarm_value = as;
            }
        }
    }

    if (alarm_bits != 0U && g_rt_previous_alarm_bits == 0U &&
        (StateQuantity & 1U) != 0U) {
        g_rt_stop_timer_frames = 50U;
        g_rt_stop_distance_milli = 0U;
    }
    if (g_rt_stop_timer_frames != 0U) {
        alarm_bits |= CPU0_ALARM_STOP;
        --g_rt_stop_timer_frames;
        g_rt_stop_distance_milli += frame_distance_milli;
    }
    g_rt_previous_alarm_bits = alarm_bits & ~CPU0_ALARM_STOP;
    quality->alarm_bits = alarm_bits;
    return alarm_bits;
}

int cpu0_save_calibration_value(uint16_t address, uint16_t *target, int32_t result)
{
    if (target == 0 || result <= 0 || result > UINT16_MAX) return 0;
    uint16_t value = (uint16_t)result;
    WriteBuffer[0] = (u8)(address >> 8U);
    WriteBuffer[1] = (u8)address;
    WriteBuffer[2] = (u8)value;
    WriteBuffer[3] = (u8)(value >> 8U);
    if (EepromWriteData(4U) != XST_SUCCESS) return 0;
    usSRegHoldEEPROMBuf[(address - 0x1000U) / 2U] = value;
    *target = value;
    return 1;
}

static int cpu0_save_speed_calibration(void)
{
    static const struct {
        uint16_t speed_address;
        uint16_t *speed;
        uint16_t *voltage;
    } stages[] = {
        [CALIB_TYPE_RATED]   = {0x104CU, &BackRollerRatedSpeed,  &BackRollerRatedSpeedCal},
        [CALIB_TYPE_HIGH]    = {0x104EU, &BackRollerHighSpeed,   &BackRollerHighSpeedCal},
        [CALIB_TYPE_MEDIUM]  = {0x1050U, &BackRollerMediumSpeed, &BackRollerMediumSpeedCal},
        [CALIB_TYPE_CREEP]   = {0x1052U, &BackRollerCreepSpeed,  &BackRollerCreepSpeedCal},
        [CALIB_TYPE_INCHING] = {0x1054U, &BackRollerInchingSpeed,&BackRollerInchingSpeedCal},
    };
    unsigned stage = (unsigned)g_calibration_type;
    if (stage >= sizeof(stages) / sizeof(stages[0]) ||
        g_calibration_speed <= 0 || g_calibration_speed > UINT16_MAX ||
        g_calibration_voltage <= 0 || g_calibration_voltage > UINT16_MAX ||
        (stage == CALIB_TYPE_RATED &&
         (g_calibration_result <= 0 || g_calibration_result > UINT16_MAX)))
        return 0;

    uint16_t address = stages[stage].speed_address;
    if (!cpu0_save_calibration_value(address, stages[stage].speed, g_calibration_speed) ||
        !cpu0_save_calibration_value(address + 0x0AU, stages[stage].voltage, g_calibration_voltage))
        return 0;

    return stage != CALIB_TYPE_RATED ||
        cpu0_save_calibration_value(0x103AU, &RatedSpeedCalibration, g_calibration_result);
}

static double cpu0_sqrt(double value)
{
    double estimate;
    unsigned i;
    if (value <= 0.0) return 0.0;
    estimate = value > 1.0 ? value : 1.0;
    for (i = 0U; i < 12U; ++i)
        estimate = 0.5 * (estimate + value / estimate);
    return estimate;
}

static void cpu0_calc_cv_a(int64_t sum, int64_t sum_sq, uint32_t count,
                           int64_t deviation_sum, uint16_t reference,
                           int32_t *cv, int32_t *a)
{
    double mean;
    double variance;
    if (cv == 0 || a == 0 || count == 0U) return;
    mean = (double)sum / (double)count;
    variance = ((double)sum_sq / (double)count) - mean * mean;
    if (variance < 0.0) variance = 0.0;
    *cv = mean > 1.0 ? (int32_t)((cpu0_sqrt(variance) / mean) * 10000.0 + 0.5) : 0;
    *a = reference > 1U ? (int32_t)(((double)deviation_sum /
                                     (double)count / (double)reference) * 10000.0 + 0.5) : 0;
}

static void cpu0_segment_window_add(Cpu0SegmentWindow *window,
                                    int32_t segment_average,
                                    int32_t reference,
                                    int32_t *cv,
                                    int32_t *a,
                                    uint32_t *ready)
{
    int32_t old_average;
    int32_t deviation;
    double mean;
    double variance;
    if (!window || !cv || !a || !ready) return;
    if (window->count == window->capacity) {
        old_average = window->values[window->index];
        window->sum -= old_average;
        window->sum_sq -= (int64_t)old_average * old_average;
        window->sum_deviation -= old_average - (reference - (int32_t)ZeroVoltage);
    } else {
        ++window->count;
    }
    window->values[window->index] = segment_average;
    window->sum += segment_average;
    window->sum_sq += (int64_t)segment_average * segment_average;
    deviation = segment_average - (reference - (int32_t)ZeroVoltage);
    window->sum_deviation += deviation;
    window->index = (window->index + 1U) % window->capacity;
    if (window->count != window->capacity) return;
    mean = (double)window->sum / (double)window->capacity;
    variance = (double)window->sum_sq / (double)window->capacity - mean * mean;
    if (variance < 0.0) variance = 0.0;
    *cv = mean > 1.0 ? (int32_t)((cpu0_sqrt(variance) / mean) * 10000.0 + 0.5) : 0;
    *a = reference > 1 ? (int32_t)(((double)window->sum_deviation /
                                    (double)window->capacity /
                                    (double)reference) * 10000.0 + 0.5) : 0;
    *ready = 1U;
}

static void cpu0_segment_add(Cpu0SegmentAccumulator *segment,
                             Cpu0SegmentWindow *window,
                             int32_t thickness,
                             int32_t reference,
                             int32_t *cv,
                             int32_t *a,
                             uint32_t *ready,
                             uint16_t *cv_history,
                             int16_t *a_history,
                             uint8_t *history_index,
                             uint8_t cv_divisor)
{
    uint32_t distance_from_start;
    int32_t segment_average;
    int32_t cv_value;
    if (!segment || !window || !cv || !a || !ready) return;
    if (segment->sample_count == 0U)
        segment->start_distance_milli = g_quality_distance_milli;
    distance_from_start = g_quality_distance_milli - segment->start_distance_milli;
    if (distance_from_start < segment->target_distance_milli) {
        segment->sample_sum += thickness;
        ++segment->sample_count;
        return;
    }
    if (segment->sample_count != 0U) {
        segment_average = (int32_t)(segment->sample_sum / (int64_t)segment->sample_count);
        cpu0_segment_window_add(window, segment_average, reference, &cv_value, a, ready);
        if (*ready) {
            *cv = cv_divisor > 1U ? cv_value / cv_divisor : cv_value;
            if (cv_history && a_history && history_index) {
                cv_history[*history_index] = *cv < 0 ? 0U :
                    (*cv > 65535 ? 65535U : (uint16_t)*cv);
                a_history[*history_index] = *a < -32768 ? -32768 :
                    (*a > 32767 ? 32767 : (int16_t)*a);
                *history_index = (uint8_t)((*history_index + 1U) % CPU0_QUALITY_HISTORY_SIZE);
            }
        }
    }
    segment->start_distance_milli = g_quality_distance_milli;
    segment->sample_count = 1U;
    segment->sample_sum = thickness;
}

static void cpu0_reset_quality_segments(void)
{
    unsigned i;
    g_quality_distance_milli = 0U;
    g_full_distance_milli = 0U;
    g_full_raw_sum = 0;
    g_full_raw_sum_sq = 0;
    g_full_deviation_sum = 0;
    g_full_count = 0U;
    g_full_stats_valid = 0U;
    g_segment_1m.start_distance_milli = 0U;
    g_segment_1m.sample_count = 0U;
    g_segment_1m.sample_sum = 0;
    g_segment_5m.start_distance_milli = 0U;
    g_segment_5m.sample_count = 0U;
    g_segment_5m.sample_sum = 0;
    g_segment_10m.start_distance_milli = 0U;
    g_segment_10m.sample_count = 0U;
    g_segment_10m.sample_sum = 0;
    for (i = 0U; i < 3U; ++i) {
        Cpu0SegmentWindow *window = i == 0U ? &g_segment_window_1m :
            (i == 1U ? &g_segment_window_5m : &g_segment_window_10m);
        window->count = 0U;
        window->index = 0U;
        window->sum = 0;
        window->sum_sq = 0;
        window->sum_deviation = 0;
    }
}

SemaphoreHandle_t xLWIP_Ready_Sem;
EventGroupHandle_t xLWIP_EventGroup;
volatile int g_adc_ch0_avg;
volatile int g_adc_ch1_avg;

#define AUTO_DZ_METRE_UM 1000000U
#define AUTO_DZ_SEGMENTS 100U
typedef enum { DZ_IDLE, DZ_WAIT_FIFO, DZ_MEASURE, DZ_RESTORE } AutoDzState;

uint16_t g_auto_dz_trial_mm;
static volatile AutoDzState g_dz_state;
static volatile uint8_t g_dz_stop;
static uint16_t g_dz_max, g_dz_step, g_dz_best;
static int32_t g_dz_best_cv;
static uint32_t g_dz_frame, g_dz_distance;
static int64_t g_dz_sum;
static int32_t g_dz_values[AUTO_DZ_SEGMENTS];
static Cpu0SegmentWindow g_dz_window = {
    .values = g_dz_values, .capacity = AUTO_DZ_SEGMENTS
};

static void auto_dz_reset_window(void)
{
    g_dz_window = (Cpu0SegmentWindow){.values = g_dz_values, .capacity = AUTO_DZ_SEGMENTS};
    g_dz_distance = 0U;
    g_dz_sum = 0;
}

static void auto_dz_measure(uint32_t distance_um, int32_t thickness)
{
    /* Split DMA frames at metre boundaries to accumulate exactly 100 one-metre means. */
    while (distance_um != 0U) {
        uint32_t part = AUTO_DZ_METRE_UM - g_dz_distance;
        if (part > distance_um) part = distance_um;
        g_dz_sum += (int64_t)part * thickness;
        g_dz_distance += part;
        distance_um -= part;
        if (g_dz_distance != AUTO_DZ_METRE_UM) continue;
        int32_t cv = 0, a = 0;
        uint32_t ready = 0U;
        cpu0_segment_window_add(&g_dz_window, (int32_t)(g_dz_sum / AUTO_DZ_METRE_UM),
                               FrontCalibration, &cv, &a, &ready);
        g_dz_sum = 0;
        g_dz_distance = 0U;
        if (!ready) continue;
        cv /= 2; /* Match the single-core g_cv_1m scaling. */
        if (g_dz_window.sum > AUTO_DZ_SEGMENTS && cv < g_dz_best_cv) {
            g_dz_best = g_auto_dz_trial_mm;
            g_dz_best_cv = cv;
        }
        uint32_t next = (uint32_t)g_auto_dz_trial_mm + g_dz_step;
        g_auto_dz_trial_mm = next <= g_dz_max ? (uint16_t)next : 0U;
        g_dz_state = g_auto_dz_trial_mm != 0U ? DZ_WAIT_FIFO : DZ_RESTORE;
        return;
    }
}

static void auto_dz_service(uint32_t frame, uint32_t distance_um, int32_t thickness)
{
    if (g_dz_stop) {
        g_dz_stop = 0U;
        if (g_dz_state != DZ_IDLE) {
            g_dz_best = 0U;
            g_auto_dz_trial_mm = 0U;
            g_dz_state = DZ_RESTORE;
        }
    }
    if (!g_auto_deadzone_start && g_dz_state == DZ_IDLE) return;

    volatile uint32_t *guard = cpu1_status_guard();
    uint32_t before = *guard;
    amp_barrier();
    Cpu1ControlStatus status = *cpu1_status_snapshot();
    amp_barrier();
    if (!cpu1_snapshot_guard_valid(before, *guard) ||
        status.version != CPU1_SNAPSHOT_VERSION) return;

    if (g_dz_state == DZ_RESTORE) {
        if (status.active_deadzone_mm != DeadZoneLength) return;
        taskENTER_CRITICAL();
        RealTimeAutoDzRef = g_dz_best;
        g_auto_dz_ref_valid = g_dz_best != 0U;
        g_dz_state = DZ_IDLE;
        taskEXIT_CRITICAL();
        return;
    }

    float speed = (float)status.primary_speed_milli * 0.125663706f;
    int speed_ok = status.ecat_state == 8U && (StateQuantity & 1U) &&
        RatedSpeed != 0U && speed >= RatedSpeed * 900.0f && speed <= RatedSpeed * 1100.0f;
    g_auto_deadzone_start = 0U;
    if (g_dz_state == DZ_IDLE) {
        uint32_t base = AutoDeadzoneBase, range = AutoDeadzoneRange, step = AutoDeadzoneStep;
        uint32_t lower = base > range ? base - range : 1U;
        uint32_t upper = base + range;
        if (upper > CPU1_AUTO_DZ_MAX_MM) upper = CPU1_AUTO_DZ_MAX_MM;
        if (!speed_ok || !status.active_deadzone_mm || !DeadZoneLength ||
            base == 0U || base > CPU1_AUTO_DZ_MAX_MM || step == 0U ||
            (upper - lower) / step + 1U > 500U) return;
        AutoDeadzoneDiscardRef();
        g_dz_max = (uint16_t)upper;
        g_dz_step = (uint16_t)step;
        g_dz_best = 0U;
        g_dz_best_cv = INT32_MAX;
        g_auto_dz_trial_mm = (uint16_t)lower;
        g_dz_state = DZ_WAIT_FIFO;
        return;
    }
    if (!speed_ok || status.active_deadzone_mm != g_auto_dz_trial_mm ||
        !status.fifo_deadzone_passed) {
        g_dz_state = DZ_WAIT_FIFO;
        return;
    }
    if (g_dz_state == DZ_WAIT_FIFO) {
        auto_dz_reset_window();
        g_dz_frame = frame;
        g_dz_state = DZ_MEASURE;
        return;
    }
    if (distance_um == 0U || frame == g_dz_frame) return;
    if (frame - g_dz_frame != 1U || thickness <= 0) auto_dz_reset_window();
    g_dz_frame = frame;
    if (thickness > 0) auto_dz_measure(distance_um, thickness);
}

void cpu0_modbus_compat_update(void)
{
    cpu0_ch1_rt_dma_service();
    volatile Cpu1ControlStatus *status = cpu1_status_snapshot();
    if (g_calibration_status == CALIB_RUNNING) {
        volatile uint32_t *guard = cpu1_status_guard();
        uint32_t before = *guard;
        amp_barrier();
        Cpu1ControlStatus result = *status;
        amp_barrier();
        if (cpu1_snapshot_guard_valid(before, *guard) &&
            result.version == CPU1_SNAPSHOT_VERSION &&
            result.speed_cal_request == g_speed_cal_request &&
            result.speed_cal_status != CALIB_IDLE) {
            g_speed_cal_current_len = result.speed_cal_length_mm;
            g_speed_cal_progress = result.speed_cal_progress;
            CalibrationStatus_t next_status = (CalibrationStatus_t)result.speed_cal_status;
            if (next_status == CALIB_SUCCESS) {
                g_calibration_result = result.speed_cal_result;
                g_calibration_speed = result.speed_cal_speed;
                g_calibration_voltage = result.speed_cal_voltage;
                if (!cpu0_save_speed_calibration())
                    next_status = CALIB_FAIL_SAVE;
                xil_printf("[SpeedCal] request=%u type=%u result=%d status=%u\r\n",
                           (unsigned)result.speed_cal_request, (unsigned)g_calibration_type,
                           (int)g_calibration_result, (unsigned)next_status);
            }
            if (result.speed_cal_request == g_speed_cal_request)
                g_calibration_status = next_status;
        }
    }
    Cpu0RealtimeSnapshot runtime;
    int runtime_valid = cpu0_realtime_snapshot_read(&runtime);
    if (runtime_valid) {
        RealTimeTG = runtime.thickness_raw > 65535U
            ? 0U : (USHORT)runtime.thickness_raw;
        RealTimeTGDistance = runtime.output_thickness_um > 65535U
            ? 65535U : (USHORT)runtime.output_thickness_um;
        RealTimeAlarmStatus = runtime.alarm_bits > 65535U
            ? 65535U : (USHORT)runtime.alarm_bits;
    }
    g_adc_ch0_avg = (int32_t)status->thickness_raw;
    if (g_weight_cal_status == WEIGHT_CAL_RUNNING &&
        xTaskGetTickCount() - g_weight_cal_last_motion >= pdMS_TO_TICKS(30000U))
        g_weight_cal_status = WEIGHT_CAL_FAIL_TIMEOUT;
    Cpu0Ch1RealtimeSnapshot snapshot;
    uint32_t dz_frame = g_last_quality_sample_sequence;
    uint32_t dz_distance_um = 0U;
    int32_t dz_thickness = 0;
    if (cpu0_ch1_pipeline_read_rt(&snapshot) && snapshot.valid) {
        static uint32_t last_frame;
        static volatile uint32_t skipped_frames;
        int new_frame = snapshot.sequence != last_frame;
        if (new_frame) {
            skipped_frames += snapshot.sequence - last_frame - 1U;
            last_frame = snapshot.sequence;
        }
        int32_t sum = 0;
        snapshot.minimum = snapshot.maximum = snapshot.samples[0];
        for (unsigned i = 0; i < snapshot.sample_count; ++i) {
            int32_t sample = snapshot.samples[i];
            sum += sample;
            if (sample < snapshot.minimum) snapshot.minimum = sample;
            if (sample > snapshot.maximum) snapshot.maximum = sample;
        }
        snapshot.average = sum / (int32_t)snapshot.sample_count;
        g_adc_ch1_avg = snapshot.average;
        if (new_frame && runtime_valid && g_weight_cal_status == WEIGHT_CAL_RUNNING) {
            /* Single-core weight calibration integrates primary roller speed
             * once per 20 ms CH1 frame and averages those same frames. */
            if (runtime.primary_speed_milli == 0U) {
                g_weight_cal_status = WEIGHT_CAL_FAIL_ZERO;
            } else {
                float speed_mm_s = runtime.primary_speed_milli *
                    (40.0f * 3.1415926535f) / 60000.0f;
                uint32_t distance_mm = (uint32_t)(speed_mm_s * 0.02f);
                if (distance_mm != 0U) {
                    g_weight_cal_last_motion = xTaskGetTickCount();
                    g_cal_distance_mm += distance_mm;
                    if (g_cal_distance_mm > g_cal_target_mm)
                        g_cal_distance_mm = g_cal_target_mm;
                    g_weight_cal_distance_mm = (uint32_t)g_cal_distance_mm;
                    g_weight_cal_progress = (int32_t)(g_cal_distance_mm * 100U / g_cal_target_mm);
                    g_cal_sum += snapshot.average;
                    ++g_cal_count;
                    if (g_cal_distance_mm == g_cal_target_mm) {
                        g_weight_cal_result = (int32_t)(g_cal_sum / (int64_t)g_cal_count);
                        if (cpu0_save_calibration_value(0x104AU, &FrontCalibration,
                                                        g_weight_cal_result)) {
                            update_defect_threshold();
                            g_weight_cal_status = WEIGHT_CAL_SUCCESS;
                        } else {
                            xil_printf("[WeightCal] Failed to save nominal voltage: %d\r\n",
                                       (int)g_weight_cal_result);
                            g_weight_cal_status = WEIGHT_CAL_FAIL_SAVE;
                        }
                    }
                }
            }
        }
        static Cpu0QualitySnapshot quality;
        {
            quality.sequence = snapshot.sequence;
            quality.valid = 1U;
            quality.sample_count = snapshot.sample_count;
            quality.sample_average = snapshot.average;
            quality.sample_minimum = snapshot.minimum;
            quality.sample_maximum = snapshot.maximum;
            quality.dma_ioc_count = snapshot.dma_ioc_count;
            quality.dma_error_count = snapshot.dma_error_count;
            quality.dma_restart_count = snapshot.dma_restart_count;
            g_cv_1m = quality.cv_1m_raw;
            /* 点表称为5m，单核实际使用5m段结果，保持该兼容语义。 */
            g_cv_5m = quality.cv_5m_raw;
            g_cv_10m = quality.cv_10m_raw;
            g_cv_full = quality.cv_full_raw;
            g_cv_100m_sliding = quality.cv_full;
            g_raw_cv_full = quality.cv_full_raw;
            g_a_1m = quality.a_1m;
            g_a_5m = quality.a_5m;
            g_a_10m = quality.a_10m;
            g_a_full = quality.a_full;
            g_a_100m_sliding = quality.a_full;
            g_history_idx = quality.history_index;
            g_history_idx_1m = quality.history_index_1m;
            g_history_idx_5m = quality.history_index_5m;
            g_history_idx_10m = quality.history_index_10m;
            g_history_idx_a5m = quality.history_index_5m;
            for (unsigned i = 0U; i < CPU0_QUALITY_HISTORY_SIZE; ++i) {
                g_cv_history[i] = quality.cv_history[i];
                g_cv_history_1m[i] = quality.cv_history_1m[i];
                g_cv_history_5m[i] = quality.cv_history_5m[i];
                g_cv_history_10m[i] = quality.cv_history_10m[i];
                g_a_history[i] = quality.a_history[i];
                g_a_history_5m[i] = quality.a_history_5m[i];
            }
            quality.thickness_raw = snapshot.average - (int32_t)ZeroVoltage;
            quality.thickness_deviation = snapshot.average - (int32_t)FrontCalibration;
            Cpu0RealtimeSnapshot control;
            if (cpu0_realtime_snapshot_read(&control)) {
                cpu0_ch1_spectrum_service(control.primary_speed_milli);
                quality.position_mm = control.position_mm;
                quality.speed_milli = control.primary_speed_milli;
                quality.velocity_rpm_milli = control.primary_speed_milli;
                quality.alarm_bits = control.alarm_bits;
                quality.d_alarm_value = control.d_alarm_value;
                /* 单核使用 40 mm 罗拉周长，RPM 转 m/min 后再放大 1000。 */
                quality.line_speed_milli = (uint32_t)
                    ((float)control.primary_speed_milli * 40.0f * 3.1415926535f * 0.001f);
                /* RT DMA 为 100 点、5 kHz，当前帧周期为 20 ms。 */
                quality.frame_distance_milli = (uint32_t)
                    ((float)quality.line_speed_milli * (1000.0f / 60.0f) * 0.02f);
                if (snapshot.sequence != g_last_quality_sample_sequence) {
                    g_last_quality_sample_sequence = snapshot.sequence;
                    dz_frame = snapshot.sequence;
                    dz_distance_um = quality.frame_distance_milli;
                    dz_thickness = snapshot.average - (int32_t)ZeroVoltage;
                    {
                        uint32_t local_alarm_bits =
                            cpu0_process_rt_quality(&snapshot, &control, &quality);
                        RealTimeFWD = quality.sample_average < 0 ? 0U :
                            (quality.sample_average > 65535 ? 65535U :
                             (USHORT)quality.sample_average);
                        RealTimeDefectCount_2h = quality.defect_count > 65535U ?
                            65535U : (USHORT)quality.defect_count;
                        RealTimeDefectCount_Prev1 = quality.defect_history[1] > 65535U ?
                            65535U : (USHORT)quality.defect_history[1];
                        RealTimeDefectCount_Prev2 = quality.defect_history[2] > 65535U ?
                            65535U : (USHORT)quality.defect_history[2];
                        RealTimeDefectCount_Prev3 = quality.defect_history[3] > 65535U ?
                            65535U : (USHORT)quality.defect_history[3];
                        RealTimeDefectCount_Prev4 = quality.defect_history[4] > 65535U ?
                            65535U : (USHORT)quality.defect_history[4];
                        RealTimeDefectCount_Prev5 = quality.defect_history[5] > 65535U ?
                            65535U : (USHORT)quality.defect_history[5];
                        RealTimeCVAlarm = quality.cv_alarm_value < 0 ? 0U :
                            (quality.cv_alarm_value > 65535 ? 65535U :
                             (USHORT)quality.cv_alarm_value);
                        RealTimeASAlarm = (USHORT)(int16_t)(quality.as_alarm_value < -32768 ?
                            -32768 : (quality.as_alarm_value > 32767 ? 32767 :
                             quality.as_alarm_value));
                        RealTimeTP2Alarm = quality.tp2_alarm_value < 0 ? 0U :
                            (quality.tp2_alarm_value > 65535 ? 65535U :
                             (USHORT)quality.tp2_alarm_value);
                        RealTimeStopLength = g_rt_stop_distance_milli / 1000U > 65535U ?
                            65535U : (USHORT)(g_rt_stop_distance_milli / 1000U);
                        {
                            int32_t d_value = quality.d_alarm_value;
                            if (d_value < -32768) d_value = -32768;
                            if (d_value > 32767) d_value = 32767;
                            RealTimeDAlarm = (USHORT)(int16_t)d_value;
                        }
                        RealTimeAlarmStatus = local_alarm_bits > 65535U ?
                            65535U : (USHORT)local_alarm_bits;
                    }
                    if (control.primary_speed_milli != 0U && (StateQuantity & 1U) != 0U) {
                        g_quality_distance_milli += quality.frame_distance_milli;
                    cpu0_segment_add(&g_segment_1m, &g_segment_window_1m,
                                     quality.thickness_raw,
                                     FrontCalibration, &quality.cv_1m_raw,
                                     &quality.a_1m, &quality.window_1m_ready,
                                     quality.cv_history_1m, quality.a_history_1m,
                                     &quality.history_index_1m, 2U);
                    cpu0_segment_add(&g_segment_5m, &g_segment_window_5m,
                                     quality.thickness_raw,
                                     FrontCalibration, &quality.cv_5m_raw,
                                     &quality.a_5m, &quality.window_5m_ready,
                                     quality.cv_history_5m, quality.a_history_5m,
                                     &quality.history_index_5m, 2U);
                    cpu0_segment_add(&g_segment_10m, &g_segment_window_10m,
                                     quality.thickness_raw,
                                     FrontCalibration, &quality.cv_10m_raw,
                                     &quality.a_10m, &quality.window_10m_ready,
                                     quality.cv_history_10m, quality.a_history_10m,
                                     &quality.history_index_10m, 1U);
                    if (quality.window_1m_ready)
                        quality.window_1m_count = g_segment_window_1m.capacity;
                    if (quality.window_5m_ready)
                        quality.window_5m_count = g_segment_window_5m.capacity;
                    if (quality.window_10m_ready)
                        quality.window_10m_count = g_segment_window_10m.capacity;
                    }
                    if (control.primary_speed_milli != 0U && (StateQuantity & 1U) != 0U) {
                        g_full_distance_milli += quality.frame_distance_milli;
                        g_full_raw_sum += quality.thickness_raw;
                        g_full_raw_sum_sq += (int64_t)quality.thickness_raw * quality.thickness_raw;
                        g_full_deviation_sum += quality.thickness_deviation;
                        ++g_full_count;
                        if (g_full_distance_milli >= 100000U) {
                            cpu0_calc_cv_a(g_full_raw_sum, g_full_raw_sum_sq, g_full_count,
                                           g_full_deviation_sum, FrontCalibration,
                                           &quality.cv_full_raw, &quality.a_full);
                            g_full_stats_valid = 1U;
                            quality.cv_history[quality.history_index] =
                                quality.cv_full_raw < 0 ? 0U : (uint16_t)quality.cv_full_raw;
                            quality.a_history[quality.history_index] =
                                quality.a_full < -32768 ? -32768 : (quality.a_full > 32767 ? 32767 : (int16_t)quality.a_full);
                            quality.history_index = (uint8_t)((quality.history_index + 1U) % CPU0_QUALITY_HISTORY_SIZE);
                            g_full_distance_milli = 0U;
                            g_full_raw_sum = 0;
                            g_full_raw_sum_sq = 0;
                            g_full_deviation_sum = 0;
                            g_full_count = 0U;
                        }
                    }
                }
                /* 窗口累计必须使用主速度和真实 DMA 帧周期换算距离。
                 * position_mm 是控制侧输入，暂不作为质量窗口触发源。 */
                if (snapshot.sequence != g_last_quality_sample_sequence)
                    g_last_quality_sample_sequence = snapshot.sequence;
            }
            quality.sample_sequence = snapshot.sequence;
            cpu0_quality_snapshot_publish(&quality);
        }
    }
    auto_dz_service(dz_frame, dz_distance_um, dz_thickness);
}

    /* Modbus 业务寄存器的 CPU0 镜像；后续由 EEPROM/网页配置统一更新。 */
CPU0_MODBUS_U16_LIST;

volatile CalibrationStatus_t g_calibration_status;
volatile CalibrationType_t g_calibration_type;
volatile int32_t g_calibration_speed, g_calibration_voltage;
volatile WeightCalStatus_t g_weight_cal_status;
volatile int32_t g_weight_cal_result, g_weight_cal_progress;
volatile int32_t g_raw_cv_full, g_cv_1m, g_cv_5m, g_cv_10m, g_cv_full, g_cv_100m_sliding;
volatile int32_t g_a_1m, g_a_5m, g_a_10m, g_a_full, g_a_100m_sliding;
volatile uint16_t g_cv_history[HISTORY_SIZE], g_cv_history_1m[HISTORY_SIZE], g_cv_history_5m[HISTORY_SIZE], g_cv_history_10m[HISTORY_SIZE];
volatile int16_t g_a_history[HISTORY_SIZE], g_a_history_5m[HISTORY_SIZE];
volatile uint8_t g_history_idx, g_history_idx_1m, g_history_idx_5m, g_history_idx_10m, g_history_idx_a5m;

int SetStateQuantity(u16 state) { StateQuantity = state; return 0; }
void update_defect_threshold(void) {}
volatile uint32_t g_speed_cal_request, g_speed_cal_options;
void reset_speed_calibration(void) {
    taskENTER_CRITICAL();
    g_speed_cal_options = 0U;
    ++g_speed_cal_request;
    g_calibration_status = CALIB_IDLE;
    g_speed_cal_progress = 0;
    g_speed_cal_current_len = 0;
    taskEXIT_CRITICAL();
}
void start_speed_calibration(CalibrationType_t type) {
    taskENTER_CRITICAL();
    if (g_calibration_status != CALIB_RUNNING) {
        g_calibration_type = type;
        g_speed_cal_options = ((uint32_t)type << 16) |
            (CalibrationLength != 0U ? CalibrationLength : 10U);
        ++g_speed_cal_request;
        g_calibration_result = 0;
        g_speed_cal_progress = 0;
        g_speed_cal_current_len = 0;
        g_calibration_status = CALIB_RUNNING;
    }
    taskEXIT_CRITICAL();
}
CalibrationStatus_t get_speed_calibration_status(void) { return g_calibration_status; }
int32_t get_speed_calibration_result(void) { return g_calibration_result; }
void reset_weight_calibration(void) { g_weight_cal_status = WEIGHT_CAL_IDLE; g_cal_distance_mm = 0U; g_cal_sum = 0; g_cal_count = 0U; }
void start_weight_calibration(u16 sample_length) {
    taskENTER_CRITICAL();
    if (g_weight_cal_status == WEIGHT_CAL_RUNNING) {
        taskEXIT_CRITICAL();
        return;
    }
    g_weight_cal_distance_mm = 0U;
    g_weight_cal_last_motion = xTaskGetTickCount();
    g_cal_distance_mm = 0U;
    g_cal_sum = 0;
    g_cal_count = 0U;
    g_cal_target_mm = (uint32_t)sample_length * 1000U;
    g_weight_cal_progress = 0;
    g_weight_cal_result = 0;
    g_weight_cal_status = sample_length != 0U ? WEIGHT_CAL_RUNNING : WEIGHT_CAL_FAIL_ZERO;
    taskEXIT_CRITICAL();
}
WeightCalStatus_t get_weight_calibration_status(void) { return g_weight_cal_status; }
int32_t get_weight_calibration_result(void) { return g_weight_cal_result; }
void initialize_calibration(void) {}
uint8_t AutoDeadzoneGetState(void)
{
    return g_auto_deadzone_start || g_dz_state != DZ_IDLE;
}

void AutoDeadzoneStop(void)
{
    g_auto_deadzone_start = 0U;
    g_dz_stop = 1U;
}

void AutoDeadzoneDiscardRef(void)
{
    taskENTER_CRITICAL();
    g_auto_dz_ref_valid = 0U;
    RealTimeAutoDzRef = 0U;
    taskEXIT_CRITICAL();
}

int AutoDeadzoneApply(void)
{
    if (AutoDeadzoneGetState() || !g_auto_dz_ref_valid) return 1;
    uint16_t reference = RealTimeAutoDzRef;
    if (!cpu0_save_calibration_value(0x1008U, &DeadZoneLength, reference)) return 0;
    AutoDeadzoneDiscardRef();
    return 1;
}
volatile int32_t g_speed_cal_progress, g_speed_cal_current_len, g_calibration_result;
volatile u8 g_auto_deadzone_start, g_auto_dz_ref_valid;
volatile u32 g_spectrum_data[256];
volatile uint16_t g_spec_smooth_export[256];
volatile int g_spectrum_ready;

void cpu0_modbus_compat_init(void)
{
    StateQuantity = cpu0_state_quantity;
    RearDraft = cpu0_rear_draft;
    TotalDraftMultiple = cpu0_total_draft_multiple;
    DeadZoneLength = cpu0_deadzone_length;
    MagnificationRatio = cpu0_magnification_ratio;
    TGCalibrationZero = cpu0_tg_calibration_zero;
    TGCalibrationCeiling = cpu0_tg_calibration_ceiling;
    TGCalibrationFloor = cpu0_tg_calibration_floor;
}
