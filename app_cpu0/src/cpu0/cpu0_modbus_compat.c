#include <math.h>
#include "xil_printf.h"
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
extern USHORT usSRegHoldEEPROMBuf[S_REG_HOLDING_EEPROM_NREGS];
extern u16 ZeroVoltage;
static uint32_t g_last_quality_sample_sequence;
/* Single writer: data bridge. Excludes unrelated Web/Modbus reads. */
volatile uint32_t g_bridge_reads, g_bridge_read_fail, g_bridge_fail_peak;
uint32_t g_cpu0_quality_alarm_bits;
static TickType_t g_last_quality_frame_tick;
static volatile TickType_t front_sample_tick;
static volatile uint8_t front_sample_seen;

/* Zero calibration also runs at standstill, independently of quality windows. */
int cpu0_front_zero_sample(u16 *value)
{
    taskENTER_CRITICAL();
    int sample = g_adc_ch1_avg;
    int valid = front_sample_seen && sample >= 0 && sample <= UINT16_MAX &&
                xTaskGetTickCount() - front_sample_tick < pdMS_TO_TICKS(100U);
    taskEXIT_CRITICAL();
    if (!valid) return 0;
    *value = (u16)sample;
    return 1;
}
typedef struct {
    uint32_t distance_um;
    uint32_t target_um;
    int64_t weighted_sum;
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

/* Store segment means in hundredths of an ADC count. */
#define CV_SEGMENT_SCALE 100

static int32_t g_cv_window_1m[CPU0_QUALITY_HISTORY_SIZE];
static int32_t g_cv_window_5m[20];
static int32_t g_cv_window_10m[10];
static Cpu0SegmentAccumulator g_segment_1m = {.target_um = 1000000U};
static Cpu0SegmentAccumulator g_segment_5m = {.target_um = 5000000U};
static Cpu0SegmentAccumulator g_segment_10m = {.target_um = 10000000U};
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
static float g_full_cv_ema;

/* CPU0-owned calibration accumulators. CPU1 only publishes the real-time sample. */
static uint64_t g_cal_distance_mm;
static TickType_t g_weight_cal_last_motion;
static TickType_t weight_speed_tick;
static uint32_t weight_speed;
static int weight_speed_valid;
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
#define CPU0_QUALITY_ALARM_MASK (CPU0_ALARM_TG | CPU0_ALARM_AS | CPU0_ALARM_CV | CPU0_ALARM_TP2)
#define CPU0_MIN_DEFECT_LENGTH_MILLI 20000U

static int32_t g_rt_prev_valid;
static int32_t g_rt_last_filtered_average;
static uint8_t g_rt_have_filtered_average;
static uint32_t g_rt_invalid_streak;
static uint32_t g_rt_defect_length_milli;
static int64_t g_rt_defect_sum;
static uint32_t g_rt_defect_count;
static uint32_t g_rt_defect_total;
static uint32_t g_rt_defect_history[6];
static uint32_t g_rt_elapsed_ms;
static uint32_t g_rt_stop_distance_milli;
static TickType_t g_rt_stop_started;
static uint32_t g_rt_quality_alarm_latch;
static uint8_t g_rt_stop_active;
static uint8_t g_rt_previous_alarm;
static uint8_t g_rt_was_stopped = 1U;
static uint8_t g_rt_cv_display_pending;
static uint8_t g_rt_as_display_pending;

static uint32_t cpu0_update_stop_alarm(uint32_t alarm_bits, uint32_t frame_distance_milli,
                                      int run_enabled, TickType_t now)
{
    int alarm_any = alarm_bits != 0U;
    if (alarm_any && !g_rt_previous_alarm && run_enabled) {
        g_rt_stop_active = 1U;
        g_rt_stop_started = now;
        g_rt_stop_distance_milli = 0U;
    }
    g_rt_previous_alarm = (uint8_t)alarm_any;
    if (g_rt_stop_active && now - g_rt_stop_started >= pdMS_TO_TICKS(1000U))
        g_rt_stop_active = 0U;
    if (g_rt_stop_active) {
        alarm_bits |= CPU0_ALARM_STOP;
        g_rt_stop_distance_milli += frame_distance_milli;
    }
    return alarm_bits;
}

static int32_t cpu0_abs_i32(int32_t value)
{
    return value < 0 ? -value : value;
}

static uint32_t cpu0_process_rt_quality(const Cpu0Ch1RealtimeSnapshot *snapshot,
                                        const Cpu0RealtimeSnapshot *control,
                                        Cpu0QualitySnapshot *quality)
{
    int32_t delta = (int32_t)FrontCalibration - (int32_t)ZeroVoltage;
    int32_t step_limit = delta / 3;
    if (step_limit < 100) step_limit = 100;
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
    if (!(StateQuantity & 1U)) {
        g_rt_quality_alarm_latch &= ~(CPU0_ALARM_AS | CPU0_ALARM_CV);
        alarm_bits &= ~CPU0_ALARM_D;
        g_rt_stop_active = 0U;
    }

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
        g_rt_have_filtered_average = 0U;
        g_rt_invalid_streak = 0U;
        g_rt_defect_length_milli = 0U;
        g_rt_defect_sum = 0;
        g_rt_defect_count = 0U;
        g_rt_was_stopped = 1U;
        g_rt_stop_active = 0U;
        g_rt_quality_alarm_latch = 0U;
        g_rt_previous_alarm = 0U;
        quality->window_1m_ready = 0U;
        quality->window_5m_ready = 0U;
        quality->window_10m_ready = 0U;
        quality->window_1m_count = 0U;
        quality->window_5m_count = 0U;
        quality->window_10m_count = 0U;
        alarm_bits = 0U;
    } else if (g_rt_was_stopped) {
        g_rt_was_stopped = 0U;
        g_rt_stop_distance_milli = 0U;
        g_rt_cv_display_pending = 1U;
        g_rt_as_display_pending = 1U;
        quality->tp2_alarm_value = 0;
    }

    for (i = 0U; i < snapshot->sample_count && i < CPU0_RT_SAMPLES; ++i) {
        int32_t value = snapshot->samples[i];
        int valid = value >= min_valid && value <= max_valid;
        if (valid && g_rt_prev_valid != 0) {
            valid = cpu0_abs_i32(value - g_rt_prev_valid) <= step_limit;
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

    quality->sample_count = valid_count;
    if (valid_count != 0U) {
        quality->sample_average = (int32_t)(valid_sum / valid_count);
        if (control->primary_speed_milli != 0U) {
            g_rt_last_filtered_average = quality->sample_average;
            g_rt_have_filtered_average = 1U;
        }
    } else if (g_rt_have_filtered_average) {
        quality->sample_average = g_rt_last_filtered_average;
    }
    if (valid_count != 0U || g_rt_have_filtered_average) {
        quality->thickness_raw = quality->sample_average - (int32_t)ZeroVoltage;
        quality->thickness_deviation = quality->sample_average - (int32_t)FrontCalibration;
    } else {
        /* No filtered history yet. Exclude this frame from CV/A. */
        quality->thickness_raw = -1;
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
            (control->ecat_compensated_thickness_um < TGMinDistance ||
             control->ecat_compensated_thickness_um > TGMaxDistance)) {
            alarm_bits |= CPU0_ALARM_TG;
        }
    }
    if (control->primary_speed_milli != 0U) {
        /* Keep the previous display until each selected window has new data. */
        const int cv_ready = CVStopLength >= 100U ? g_full_stats_valid :
            (CVStopLength >= 10U ? quality->window_10m_ready : quality->window_1m_ready);
        const int as_ready = ASStopLength >= 100U ? g_full_stats_valid :
            (ASStopLength >= 10U ? quality->window_10m_ready : quality->window_1m_ready);
        if (cv_ready) {
            const int32_t cv = CVStopLength >= 100U ? quality->cv_full :
                (CVStopLength >= 10U ? quality->cv_10m_raw : quality->cv_1m_raw);
            if (g_rt_cv_display_pending) {
                quality->cv_alarm_value = cv;
                g_rt_cv_display_pending = 0U;
            }
            if (monitoring_enabled && CVMonitorSwitch && cv > (int32_t)CVStopLimit) {
                alarm_bits |= CPU0_ALARM_CV;
                quality->cv_alarm_value = cv;
            }
        }
        if (as_ready) {
            const int32_t as = ASStopLength >= 100U ? quality->a_full :
                (ASStopLength >= 10U ? quality->a_10m : quality->a_1m);
            if (g_rt_as_display_pending) {
                quality->as_alarm_value = as;
                g_rt_as_display_pending = 0U;
            }
            if (monitoring_enabled && ASMonitorSwitch && cpu0_abs_i32(as) > (int32_t)ASStopLimit) {
                alarm_bits |= CPU0_ALARM_AS;
                quality->as_alarm_value = as;
            }
        }
    }

    g_rt_quality_alarm_latch |= alarm_bits & CPU0_QUALITY_ALARM_MASK;
    alarm_bits = cpu0_update_stop_alarm(alarm_bits | g_rt_quality_alarm_latch,
        frame_distance_milli, (StateQuantity & 1U) != 0U, xTaskGetTickCount());
    quality->alarm_bits = alarm_bits;
    return alarm_bits;
}

int cpu0_save_calibration_value(uint16_t address, uint16_t *target, int32_t result)
{
    if (!target || result <= 0 || result > UINT16_MAX ||
        address < 0x1000U || (address & 1U)) return 0;
    unsigned index = (address - 0x1000U) / 2U;
    return index < CPU0_MODBUS_PARAM_COUNT && targetVariables[index] == target &&
           cpu0_write_param(index, (u16)result) == XST_SUCCESS;
}

enum { SAVE_SPEED = 1U, SAVE_WEIGHT = 2U };
static TaskHandle_t save_task;
static volatile uint32_t saving;

static int save_speed_result(void)
{
    unsigned stage = (unsigned)g_calibration_type;
    if (stage > CALIB_TYPE_INCHING ||
        g_calibration_speed <= 0 || g_calibration_speed > UINT16_MAX ||
        g_calibration_voltage <= 0 || g_calibration_voltage > UINT16_MAX)
        return 0;
    Cpu0ParamWrite fields[8] = {
        {38U + stage, g_calibration_speed}, {43U + stage, g_calibration_voltage}
    };
    unsigned n = 2U;
    if (stage == CALIB_TYPE_RATED) {
        if (g_calibration_result <= 0 || g_calibration_result > UINT16_MAX) return 0;
        fields[n++] = (Cpu0ParamWrite){29U, g_calibration_result};
        fields[n++] = (Cpu0ParamWrite){36U, 1000U};
        fields[n++] = (Cpu0ParamWrite){30U, 1000U};
        fields[n++] = (Cpu0ParamWrite){31U, 1000U};
        fields[n++] = (Cpu0ParamWrite){64U, 1000U};
    }
    fields[n++] = (Cpu0ParamWrite){0U, StateQuantity | 1U};
    return cpu0_commit_calibration(fields, n) == XST_SUCCESS;
}

/* One outstanding result per kind. RUNNING and saving pin its inputs until
   the worker finishes. Notifications for different kinds may coalesce. */
static void calibration_save_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t bits;
        if (xTaskNotifyWait(0U, UINT32_MAX, &bits, portMAX_DELAY) != pdTRUE) continue;
        if (bits & SAVE_SPEED) {
            int ok = save_speed_result();
            taskENTER_CRITICAL();
            g_calibration_status = ok ? CALIB_SUCCESS : CALIB_FAIL_SAVE;
            if (ok) g_speed_cal_progress = 100;
            saving &= ~SAVE_SPEED;
            taskEXIT_CRITICAL();
            if (!ok) xil_printf("[SpeedCal] EEPROM save failed\r\n");
        }
        if (bits & SAVE_WEIGHT) {
            int32_t value = g_weight_cal_result;
            Cpu0ParamWrite fields[] = {{37U, (u16)value}, {52U, 1U}};
            int ok = value > 0 && value <= UINT16_MAX &&
                     cpu0_commit_calibration(fields, 2U) == XST_SUCCESS;
            if (ok) update_defect_threshold();
            taskENTER_CRITICAL();
            g_weight_cal_status = ok ? WEIGHT_CAL_SUCCESS : WEIGHT_CAL_FAIL_SAVE;
            if (ok) g_weight_cal_progress = 100;
            saving &= ~SAVE_WEIGHT;
            taskEXIT_CRITICAL();
            if (!ok) xil_printf("[WeightCal] EEPROM save failed\r\n");
        }
    }
}

int cpu0_start_save_task(void)
{
    return xTaskCreate(calibration_save_task, "cal_save", 1024, NULL,
                       tskIDLE_PRIORITY + 1, &save_task) == pdPASS;
}

static int32_t cpu0_cv_display(int32_t raw, float *ema)
{
    float delta = raw - *ema;
    float weight = fabsf(delta) > 50.0f ? 0.8f : 0.15f;
    *ema = *ema == 0.0f ? (float)raw : *ema + delta * weight;
    float clamped = fminf(1200.0f, fmaxf(20.0f, *ema));
    float exponent = fminf(20.0f, fmaxf(-20.0f,
        (CVCalibrationReferenceValue - clamped) / 100.0f));
    float factor = fminf(10.0f, fmaxf(0.0f,
        1.0f + (CVDisplayAdjustmentFactor / 1000.0f - 1.0f) * expf(exponent)));
    return (int32_t)(clamped * factor + 0.5f);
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
    *cv = mean > 1.0 ? (int32_t)((sqrt(variance) / mean) * 10000.0 + 0.5) : 0;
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
    const int32_t nominal_thickness =
        (reference - (int32_t)ZeroVoltage) * CV_SEGMENT_SCALE;
    double mean;
    double variance;
    if (!window || !cv || !a || !ready) return;
    if (window->count == window->capacity) {
        old_average = window->values[window->index];
        window->sum -= old_average;
        window->sum_sq -= (int64_t)old_average * old_average;
        window->sum_deviation -= old_average - nominal_thickness;
    } else {
        ++window->count;
    }
    window->values[window->index] = segment_average;
    window->sum += segment_average;
    window->sum_sq += (int64_t)segment_average * segment_average;
    window->sum_deviation += segment_average - nominal_thickness;
    window->index = (window->index + 1U) % window->capacity;
    if (window->count != window->capacity) return;
    mean = ((double)window->sum / CV_SEGMENT_SCALE) / window->capacity;
    variance = ((double)window->sum_sq / (CV_SEGMENT_SCALE * CV_SEGMENT_SCALE)) /
               window->capacity - mean * mean;
    if (variance < 0.0) variance = 0.0;
    *cv = mean > 1.0
        ? (int32_t)((sqrt(variance) / mean) * 10000.0 + 0.5) : 0;
    *a = reference > 1 ? (int32_t)((((double)window->sum_deviation / CV_SEGMENT_SCALE) /
                                    (double)window->capacity /
                                    (double)reference) * 10000.0 + 0.5) : 0;
    *ready = 1U;
}

/* Split the frame at an exact boundary and carry its remainder to the next segment. */
static int cpu0_segment_accumulate(Cpu0SegmentAccumulator *segment, uint32_t *distance_um,
                                   int32_t thickness, int fractional_cv,
                                   int32_t *segment_average)
{
    uint32_t part = segment->target_um - segment->distance_um;
    if (part > *distance_um) part = *distance_um;
    segment->weighted_sum += (int64_t)part * thickness;
    segment->distance_um += part;
    *distance_um -= part;
    if (segment->distance_um != segment->target_um) return 0;
    if (fractional_cv)
        *segment_average = (int32_t)(segment->weighted_sum * CV_SEGMENT_SCALE /
                                     segment->target_um);
    else
        *segment_average = (int32_t)(segment->weighted_sum / segment->target_um) *
                           CV_SEGMENT_SCALE;
    segment->distance_um = 0U;
    segment->weighted_sum = 0;
    return 1;
}

static void cpu0_segment_add(Cpu0SegmentAccumulator *segment,
                             Cpu0SegmentWindow *window,
                             uint32_t distance_um,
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
    while (distance_um != 0U) {
        int32_t average, cv_value;
        if (!cpu0_segment_accumulate(segment, &distance_um, thickness,
                                     1, &average)) return;
        cpu0_segment_window_add(window, average, reference, &cv_value, a, ready);
        if (!*ready) continue;
        *cv = cv_value / cv_divisor;
        cv_history[*history_index] = *cv > 65535 ? 65535U : (uint16_t)*cv;
        a_history[*history_index] = *a < -32768 ? -32768 :
            (*a > 32767 ? 32767 : (int16_t)*a);
        *history_index = (uint8_t)((*history_index + 1U) % CPU0_QUALITY_HISTORY_SIZE);
    }
}

static void cpu0_reset_quality_segments(void)
{
    unsigned i;
    g_full_distance_milli = 0U;
    g_full_raw_sum = 0;
    g_full_raw_sum_sq = 0;
    g_full_deviation_sum = 0;
    g_full_count = 0U;
    g_full_stats_valid = 0U;
    g_full_cv_ema = 0.0f;
    g_segment_1m.distance_um = 0U;
    g_segment_1m.weighted_sum = 0;
    g_segment_5m.distance_um = 0U;
    g_segment_5m.weighted_sum = 0;
    g_segment_10m.distance_um = 0U;
    g_segment_10m.weighted_sum = 0;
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
typedef enum {
    DZ_REASON_NONE = 0, DZ_REASON_SPEED, DZ_REASON_NOT_OP, DZ_REASON_DISABLED,
    DZ_REASON_CANDIDATE, DZ_REASON_FIFO, DZ_REASON_CPU1, DZ_REASON_CONFIG,
    DZ_REASON_DMA_GAP, DZ_REASON_THICKNESS, DZ_REASON_STOPPED,
    DZ_REASON_NO_RESULT, DZ_REASON_RESTORE_TIMEOUT
} AutoDzReason;

uint16_t g_auto_dz_trial_mm;
static volatile AutoDzState g_dz_state;
static AutoDeadzoneTelemetry g_dz_telemetry;
static AutoDzReason g_dz_reason;
static TickType_t g_dz_restore_started;
static uint32_t g_dz_restore_guard;
static volatile uint8_t g_dz_stop;
static uint16_t g_dz_max, g_dz_step, g_dz_best;
static int32_t g_dz_best_cv;
static uint32_t g_dz_frame;
static uint32_t g_dz_interruptions;
static TickType_t g_dz_last_log;
static uint16_t g_dz_last_measured_candidate;
static Cpu0SegmentAccumulator g_dz_segment = {.target_um = AUTO_DZ_METRE_UM};
static int32_t g_dz_values[AUTO_DZ_SEGMENTS];
static Cpu0SegmentWindow g_dz_window = {
    .values = g_dz_values, .capacity = AUTO_DZ_SEGMENTS
};

static void auto_dz_reset_window(void)
{
    g_dz_window = (Cpu0SegmentWindow){.values = g_dz_values, .capacity = AUTO_DZ_SEGMENTS};
    g_dz_segment.distance_um = 0U;
    g_dz_segment.weighted_sum = 0;
}

static void auto_dz_begin_restore(void)
{
    g_auto_dz_trial_mm = 0U;
    g_dz_restore_guard = *cpu1_status_guard();
    g_dz_restore_started = xTaskGetTickCount();
    g_dz_state = DZ_RESTORE;
}

static void auto_dz_measure(uint32_t distance_um, int32_t thickness)
{
    /* Split DMA frames at metre boundaries to accumulate exactly 100 one-metre means. */
    while (distance_um != 0U) {
        int32_t average, cv = 0, a = 0;
        if (!cpu0_segment_accumulate(&g_dz_segment, &distance_um, thickness, 0, &average)) return;
        uint32_t ready = 0U;
        cpu0_segment_window_add(&g_dz_window, average, FrontCalibration, &cv, &a, &ready);
        if (!ready && g_dz_window.count % 10U == 0U) {
            xil_printf("[AutoDZ] candidate=%u mm, progress=%u/100 m\r\n",
                       (unsigned)g_auto_dz_trial_mm, (unsigned)g_dz_window.count);
        }
        if (!ready) continue;
        cv /= 2; /* Match the single-core g_cv_1m scaling. */
        if (g_dz_window.sum > AUTO_DZ_SEGMENTS * CV_SEGMENT_SCALE && cv < g_dz_best_cv) {
            g_dz_best = g_auto_dz_trial_mm;
            g_dz_best_cv = cv;
        }
        xil_printf("[AutoDZ] candidate=%u mm, CV(x100)=%d, best=%u mm\r\n",
                   (unsigned)g_auto_dz_trial_mm, (int)cv, (unsigned)g_dz_best);
        uint32_t next = (uint32_t)g_auto_dz_trial_mm + g_dz_step;
        if (next <= g_dz_max) {
            g_auto_dz_trial_mm = (uint16_t)next;
            g_dz_reason = DZ_REASON_CANDIDATE;
            g_dz_state = DZ_WAIT_FIFO;
        } else {
            g_dz_reason = g_dz_best != 0U ? DZ_REASON_NONE : DZ_REASON_NO_RESULT;
            auto_dz_begin_restore();
        }
        return;
    }
}

static int auto_dz_wait_log_due(void)
{
    TickType_t now = xTaskGetTickCount();
    if (now - g_dz_last_log < pdMS_TO_TICKS(5000U)) return 0;
    g_dz_last_log = now;
    return 1;
}

static uint64_t cpu0_front_sensor_speed_milli(uint64_t line_speed_milli)
{
    const uint16_t fixed_gear = FrontTensFixedGear;
    const uint16_t change_gear = FrontTensChangeGearA;
    if (fixed_gear > 0U && fixed_gear < UINT16_MAX &&
        change_gear > 0U && change_gear < UINT16_MAX)
        return line_speed_milli * fixed_gear / change_gear;
    return line_speed_milli;
}

static void auto_dz_service(int runtime_valid, uint32_t frame, uint32_t distance_um,
                            int32_t thickness)
{
    if (g_dz_stop) {
        g_dz_stop = 0U;
        if (g_dz_state != DZ_IDLE) {
            xil_printf("[AutoDZ] stopped, restoring configured deadzone\r\n");
            g_dz_best = 0U;
            g_dz_reason = DZ_REASON_STOPPED;
            if (g_dz_state != DZ_RESTORE) auto_dz_begin_restore();
        }
    }
    if (!g_auto_deadzone_start && g_dz_state == DZ_IDLE) return;
    if (!runtime_valid && g_dz_state != DZ_IDLE && g_dz_state != DZ_RESTORE) {
        xil_printf("[AutoDZ] CPU1 status expired, restoring configured deadzone\r\n");
        g_dz_best = 0U;
        g_dz_reason = DZ_REASON_CPU1;
        auto_dz_begin_restore();
    }
    if (g_dz_state == DZ_RESTORE &&
        xTaskGetTickCount() - g_dz_restore_started >= pdMS_TO_TICKS(2000U)) {
        g_auto_deadzone_start = 0U;
        g_dz_reason = DZ_REASON_RESTORE_TIMEOUT;
        g_dz_state = DZ_IDLE;
        xil_printf("[AutoDZ] restore confirmation timeout\r\n");
        return;
    }
    if (g_dz_state == DZ_IDLE && !runtime_valid) {
        g_auto_deadzone_start = 0U;
        g_dz_reason = DZ_REASON_CPU1;
        return;
    }

    volatile uint32_t *guard = cpu1_status_guard();
    uint32_t before = *guard;
    amp_barrier();
    Cpu1ControlStatus status = *cpu1_status_snapshot();
    amp_barrier();
    if (!cpu1_snapshot_guard_valid(before, *guard) ||
        status.version != CPU1_SNAPSHOT_VERSION) {
        if (auto_dz_wait_log_due())
            xil_printf("[AutoDZ] waiting for CPU1 snapshot, ABI=%u expected=%u\r\n",
                       (unsigned)status.version, (unsigned)CPU1_SNAPSHOT_VERSION);
        return;
    }

    if (g_dz_state == DZ_RESTORE) {
        if (!runtime_valid || before == g_dz_restore_guard ||
            status.active_deadzone_mm != DeadZoneLength) {
            if (auto_dz_wait_log_due())
                xil_printf("[AutoDZ] restoring: active=%u mm configured=%u mm\r\n",
                           (unsigned)status.active_deadzone_mm, (unsigned)DeadZoneLength);
            return;
        }
        taskENTER_CRITICAL();
        g_auto_deadzone_start = 0U;
        RealTimeAutoDzRef = g_dz_best;
        g_auto_dz_ref_valid = g_dz_best != 0U;
        g_dz_state = DZ_IDLE;
        taskEXIT_CRITICAL();
        xil_printf("[AutoDZ] finished: restored=%u mm, recommendation=%u mm\r\n",
                   (unsigned)DeadZoneLength, (unsigned)g_dz_best);
        return;
    }

    uint64_t speed = cpu0_front_sensor_speed_milli(
        (uint32_t)((float)status.primary_speed_milli * 0.125663706f));
    AutoDzReason condition = DZ_REASON_NONE;
    if (status.ecat_state != 8U) condition = DZ_REASON_NOT_OP;
    else if (!(StateQuantity & 1U)) condition = DZ_REASON_DISABLED;
    else if (RatedSpeed == 0U) condition = DZ_REASON_CONFIG;
    else if (speed < RatedSpeed * 900U || speed > RatedSpeed * 1100U)
        condition = DZ_REASON_SPEED;
    g_auto_deadzone_start = 0U;
    if (g_dz_state == DZ_IDLE) {
        uint32_t base = AutoDeadzoneBase, range = AutoDeadzoneRange, step = AutoDeadzoneStep;
        uint32_t lower = base > range ? base - range : 1U;
        uint32_t upper = base + range;
        if (upper > CPU1_AUTO_DZ_MAX_MM) upper = CPU1_AUTO_DZ_MAX_MM;
        if (condition != DZ_REASON_NONE || !status.active_deadzone_mm || !DeadZoneLength) {
            g_dz_reason = condition != DZ_REASON_NONE ? condition : DZ_REASON_CONFIG;
            xil_printf("[AutoDZ] rejected: AL=0x%x run=%u status=%u speed(x10)=%u rated=%u FIFO=%u configured=%u\r\n",
                       (unsigned)status.ecat_state, (unsigned)(StateQuantity & 1U),
                       (unsigned)runtime_valid, (unsigned)(speed / 100U),
                       (unsigned)RatedSpeed, (unsigned)status.active_deadzone_mm,
                       (unsigned)DeadZoneLength);
            return;
        }
        if (base == 0U || base > CPU1_AUTO_DZ_MAX_MM || step == 0U ||
            (upper - lower) / step + 1U > 500U) {
            g_dz_reason = DZ_REASON_CONFIG;
            xil_printf("[AutoDZ] rejected: base=%u step=%u range=%u mm\r\n",
                       (unsigned)base, (unsigned)step, (unsigned)range);
            return;
        }
        AutoDeadzoneDiscardRef();
        g_dz_max = (uint16_t)upper;
        g_dz_step = (uint16_t)step;
        g_dz_best = 0U;
        g_dz_best_cv = INT32_MAX;
        g_dz_interruptions = 0U;
        g_dz_last_measured_candidate = 0U;
        g_dz_last_log = xTaskGetTickCount();
        g_auto_dz_trial_mm = (uint16_t)lower;
        g_dz_reason = DZ_REASON_CANDIDATE;
        g_dz_state = DZ_WAIT_FIFO;
        xil_printf("[AutoDZ] started: %u..%u mm, step=%u mm, %u candidates\r\n",
                   (unsigned)lower, (unsigned)upper, (unsigned)step,
                   (unsigned)((upper - lower) / step + 1U));
        return;
    }
    if (condition == DZ_REASON_NONE && status.active_deadzone_mm != g_auto_dz_trial_mm)
        condition = DZ_REASON_CANDIDATE;
    if (condition == DZ_REASON_NONE && !status.fifo_deadzone_passed)
        condition = DZ_REASON_FIFO;
    if (condition != DZ_REASON_NONE) {
        int interrupted = g_dz_state == DZ_MEASURE;
        if (interrupted) ++g_dz_interruptions;
        g_dz_reason = condition;
        g_dz_state = DZ_WAIT_FIFO;
        if (interrupted || auto_dz_wait_log_due())
            xil_printf("[AutoDZ] waiting: reason=%u AL=0x%x trial=%u active=%u FIFO=%u speed(x10)=%u progress=%u\r\n",
                       (unsigned)condition, (unsigned)status.ecat_state,
                       (unsigned)g_auto_dz_trial_mm, (unsigned)status.active_deadzone_mm,
                       (unsigned)status.fifo_deadzone_passed, (unsigned)(speed / 100U),
                       (unsigned)g_dz_window.count);
        return;
    }
    if (g_dz_state == DZ_WAIT_FIFO) {
        auto_dz_reset_window();
        g_dz_frame = frame;
        g_dz_state = DZ_MEASURE;
        if (g_dz_last_measured_candidate != g_auto_dz_trial_mm) {
            g_dz_reason = DZ_REASON_NONE;
            g_dz_last_measured_candidate = g_auto_dz_trial_mm;
            xil_printf("[AutoDZ] measuring: candidate=%u mm, target=100 m\r\n",
                       (unsigned)g_auto_dz_trial_mm);
        }
        return;
    }
    if (auto_dz_wait_log_due())
        xil_printf("[AutoDZ] measuring: candidate=%u mm, progress=%u/100 m, DMA frame=%u, window resets=%u\r\n",
                   (unsigned)g_auto_dz_trial_mm, (unsigned)g_dz_window.count,
                   (unsigned)g_dz_frame, (unsigned)g_dz_interruptions);
    if (distance_um == 0U || frame == g_dz_frame) return;
    if (frame - g_dz_frame != 1U || thickness <= 0) {
        ++g_dz_interruptions;
        g_dz_reason = thickness <= 0 ? DZ_REASON_THICKNESS : DZ_REASON_DMA_GAP;
        auto_dz_reset_window();
    }
    g_dz_frame = frame;
    if (thickness > 0) auto_dz_measure(distance_um, thickness);
}

static uint32_t g_speed_cal_pending_options;
static uint32_t g_speed_cal_start_guard;
static TickType_t g_speed_cal_wait_started;

void cpu0_modbus_compat_update(void)
{
    cpu0_ch1_rt_dma_service();
    volatile Cpu1ControlStatus *status = cpu1_status_snapshot();
    if (!(saving & SAVE_SPEED) && g_calibration_status == CALIB_RUNNING) {
        volatile uint32_t *guard = cpu1_status_guard();
        uint32_t before = *guard;
        amp_barrier();
        Cpu1ControlStatus result = *status;
        amp_barrier();
        int status_valid = cpu1_snapshot_guard_valid(before, *guard) &&
            result.version == CPU1_SNAPSHOT_VERSION;
        if (g_speed_cal_pending_options != 0U) {
            taskENTER_CRITICAL();
            if (g_speed_cal_pending_options != 0U) {
                if (status_valid && before != g_speed_cal_start_guard &&
                    result.ecat_cycles != 0U && !(result.applied_state_quantity & 1U) &&
                    !(StateQuantity & 1U)) {
                    g_speed_cal_options = g_speed_cal_pending_options;
                    g_speed_cal_pending_options = 0U;
                    ++g_speed_cal_request;
                } else if (xTaskGetTickCount() - g_speed_cal_wait_started >= pdMS_TO_TICKS(1000U)) {
                    g_speed_cal_pending_options = 0U;
                    g_calibration_status = CALIB_FAIL_TIMEOUT;
                }
            }
            taskEXIT_CRITICAL();
        } else if (status_valid &&
            result.speed_cal_request == g_speed_cal_request &&
            result.speed_cal_status != CALIB_IDLE) {
            taskENTER_CRITICAL();
            if (g_calibration_status == CALIB_RUNNING &&
                result.speed_cal_request == g_speed_cal_request) {
                g_speed_cal_current_len = result.speed_cal_length_mm;
                if (result.speed_cal_status == CALIB_SUCCESS) {
                    g_calibration_result = result.speed_cal_result;
                    g_calibration_speed = result.speed_cal_speed;
                    g_calibration_voltage = result.speed_cal_voltage;
                    g_speed_cal_progress = 99;
                    saving |= SAVE_SPEED;
                    xTaskNotify(save_task, SAVE_SPEED, eSetBits);
                } else {
                    g_speed_cal_progress = result.speed_cal_progress;
                    g_calibration_status = (CalibrationStatus_t)result.speed_cal_status;
                }
            }
            taskEXIT_CRITICAL();
        }
    }
    static Cpu0RealtimeSnapshot runtime;
    static TickType_t runtime_last_change;
    static uint8_t runtime_seen;
    Cpu0RealtimeSnapshot latest;
    TickType_t now = xTaskGetTickCount();
    int runtime_read_ok = cpu0_realtime_snapshot_read(&latest);
    static uint32_t consecutive_fail;
    if (runtime_seen || runtime_read_ok) ++g_bridge_reads;
    if (!runtime_seen || runtime_read_ok) {
        consecutive_fail = 0U;
    } else {
        ++g_bridge_read_fail;
        if (++consecutive_fail > g_bridge_fail_peak)
            g_bridge_fail_peak = consecutive_fail;
    }
    if (runtime_read_ok) {
        if (!runtime_seen || latest.status_sequence != runtime.status_sequence)
            runtime_last_change = now;
        runtime = latest;
        runtime_seen = 1U;
    }
    int runtime_valid = runtime_seen && now - runtime_last_change < pdMS_TO_TICKS(100U);
    /* Reuse the bridge freshness policy even if a request overlaps a CPU1 write. */
    taskENTER_CRITICAL();
    weight_speed_valid = runtime_valid;
    weight_speed_tick = runtime_last_change;
    weight_speed = runtime.primary_speed_milli;
    taskEXIT_CRITICAL();
    if (runtime_valid) {
        RealTimeTG = runtime.thickness_raw > 65535U
            ? 0U : (USHORT)runtime.thickness_raw;
        RealTimeTGDistance = (USHORT)runtime.tg_measured_um;
    }
    if (!runtime_valid || now - g_last_quality_frame_tick >= pdMS_TO_TICKS(100U))
        g_cpu0_quality_alarm_bits = 0U;
    if (!(StateQuantity & 1U))
        g_cpu0_quality_alarm_bits &= ~(CPU0_ALARM_AS | CPU0_ALARM_CV | CPU0_ALARM_STOP);
    if (g_rt_stop_active && now - g_rt_stop_started >= pdMS_TO_TICKS(1000U)) {
        g_rt_stop_active = 0U;
        g_cpu0_quality_alarm_bits &= ~CPU0_ALARM_STOP;
    }
    uint32_t cpu1_alarm_mask = CPU0_ALARM_ENC;
    if (StateQuantity & 1U) cpu1_alarm_mask |= CPU0_ALARM_D;
    RealTimeAlarmStatus = (USHORT)((runtime_valid && runtime.primary_speed_milli != 0U ?
        runtime.alarm_bits & cpu1_alarm_mask : 0U) | g_cpu0_quality_alarm_bits);
    RealTimeDraftRatio = runtime_valid ? (USHORT)runtime.realtime_draft_ratio : 0U;
    RealTimeDValue = runtime_valid ? (USHORT)(int16_t)runtime.realtime_d_value : 0U;
    g_adc_ch0_avg = runtime_valid ? (int32_t)runtime.thickness_raw : 0;
    if (!(saving & SAVE_WEIGHT) && g_weight_cal_status == WEIGHT_CAL_RUNNING &&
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
        if (new_frame) {
            taskENTER_CRITICAL();
            g_adc_ch1_avg = snapshot.average;
            front_sample_tick = xTaskGetTickCount();
            front_sample_seen = 1U;
            taskEXIT_CRITICAL();
        }
        taskENTER_CRITICAL();
        if (new_frame && runtime_valid && !(saving & SAVE_WEIGHT) &&
            g_weight_cal_status == WEIGHT_CAL_RUNNING) {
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
                        g_weight_cal_progress = 99;
                        saving |= SAVE_WEIGHT;
                        xTaskNotify(save_task, SAVE_WEIGHT, eSetBits);
                    }
                }
            }
        }
        taskEXIT_CRITICAL();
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
            g_cv_full = quality.cv_full;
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
            if (runtime_valid) {
                const Cpu0RealtimeSnapshot control = runtime;
                if (runtime_read_ok)
                    cpu0_ch1_spectrum_service(control.primary_speed_milli,
                                              control.status_sequence);
                quality.position_mm = control.position_mm;
                quality.speed_milli = control.primary_speed_milli;
                quality.velocity_rpm_milli = control.primary_speed_milli;
                quality.alarm_bits = (control.alarm_bits & (CPU0_ALARM_D | CPU0_ALARM_ENC)) |
                    g_cpu0_quality_alarm_bits;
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
                    const uint64_t front_speed_milli =
                        cpu0_front_sensor_speed_milli(quality.line_speed_milli);
                    /* m/min x1000 converted to micrometres per 20 ms frame. */
                    const uint64_t front_distance_um = front_speed_milli / 3U;
                    dz_distance_um = front_distance_um <= UINT32_MAX
                        ? (uint32_t)front_distance_um : 0U;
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
                        g_last_quality_frame_tick = xTaskGetTickCount();
                        g_cpu0_quality_alarm_bits = local_alarm_bits &
                            (CPU0_ALARM_STOP | CPU0_QUALITY_ALARM_MASK);
                        RealTimeAlarmStatus = (USHORT)local_alarm_bits;
                    }
                    int valid_thickness = quality.thickness_raw >= 0 && quality.thickness_raw <= 10000;
                    int statistics_enabled = front_distance_um != 0U &&
                        front_distance_um <= UINT32_MAX - 100000000U &&
                        front_speed_milli >= (uint32_t)RatedSpeed * 900U && valid_thickness;
                    static int32_t previous_thickness[2];
                    static unsigned previous_count;
                    static uint32_t previous_sequence;
                    int32_t statistics_thickness = quality.thickness_raw;
                    if (!statistics_enabled || quality.sample_count == 0U ||
                        snapshot.sequence - previous_sequence != 1U)
                        previous_count = 0U;
                    if (statistics_enabled && quality.sample_count != 0U) {
                        /* Average up to three consecutive frames after spike rejection. */
                        for (unsigned j = 0U; j < previous_count; ++j)
                            statistics_thickness += previous_thickness[j];
                        int32_t count = (int32_t)previous_count + 1;
                        statistics_thickness = (statistics_thickness + count / 2) / count;
                        previous_thickness[1] = previous_thickness[0];
                        previous_thickness[0] = quality.thickness_raw;
                        if (previous_count < 2U) ++previous_count;
                    }
                    previous_sequence = snapshot.sequence;
                    if (statistics_enabled) {
                        uint32_t distance_um = (uint32_t)front_distance_um;
                        cpu0_segment_add(&g_segment_1m, &g_segment_window_1m,
                                         distance_um,
                                         statistics_thickness,
                                         FrontCalibration, &quality.cv_1m_raw,
                                         &quality.a_1m, &quality.window_1m_ready,
                                         quality.cv_history_1m, quality.a_history_1m,
                                         &quality.history_index_1m, 2U);
                        cpu0_segment_add(&g_segment_5m, &g_segment_window_5m,
                                         distance_um,
                                         statistics_thickness,
                                         FrontCalibration, &quality.cv_5m_raw,
                                         &quality.a_5m, &quality.window_5m_ready,
                                         quality.cv_history_5m, quality.a_history_5m,
                                         &quality.history_index_5m, 2U);
                        cpu0_segment_add(&g_segment_10m, &g_segment_window_10m,
                                         distance_um,
                                         statistics_thickness,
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
                    if (statistics_enabled) {
                        g_full_distance_milli += (uint32_t)front_distance_um;
                        /* Full-length statistics use the frame before cross-frame averaging. */
                        g_full_raw_sum += quality.thickness_raw;
                        g_full_raw_sum_sq += (int64_t)quality.thickness_raw * quality.thickness_raw;
                        g_full_deviation_sum += quality.thickness_deviation;
                        ++g_full_count;
                        if (g_full_distance_milli >= 100000000U) {
                            cpu0_calc_cv_a(g_full_raw_sum, g_full_raw_sum_sq, g_full_count,
                                           g_full_deviation_sum, FrontCalibration,
                                           &quality.cv_full_raw, &quality.a_full);
                            quality.cv_full = cpu0_cv_display(quality.cv_full_raw, &g_full_cv_ema);
                            g_full_stats_valid = 1U;
                            quality.cv_history[quality.history_index] = (uint16_t)quality.cv_full;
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
    auto_dz_service(runtime_valid, dz_frame, dz_distance_um, dz_thickness);
    taskENTER_CRITICAL();
    g_dz_telemetry.state = (uint16_t)g_dz_state;
    g_dz_telemetry.candidate_mm = g_auto_dz_trial_mm;
    g_dz_telemetry.reason = (uint16_t)g_dz_reason;
    g_dz_telemetry.progress_percent = g_dz_state == DZ_MEASURE
        ? (uint16_t)g_dz_window.count : 0U;
    taskEXIT_CRITICAL();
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

void update_defect_threshold(void) {}
volatile uint32_t g_speed_cal_request, g_speed_cal_options;
int reset_speed_calibration(void) {
    taskENTER_CRITICAL();
    if (saving & SAVE_SPEED) {
        taskEXIT_CRITICAL();
        return 0;
    }
    g_speed_cal_pending_options = 0U;
    g_speed_cal_options = 0U;
    ++g_speed_cal_request;
    g_calibration_status = CALIB_IDLE;
    g_speed_cal_progress = 0;
    g_speed_cal_current_len = 0;
    taskEXIT_CRITICAL();
    return 1;
}
void start_speed_calibration(CalibrationType_t type) {
    taskENTER_CRITICAL();
    if (g_calibration_status != CALIB_RUNNING) {
        StateQuantity &= (u16)~1U;
        g_calibration_type = type;
        g_speed_cal_pending_options = ((uint32_t)type << 16) |
            (CalibrationLength != 0U ? CalibrationLength : 10U);
        g_speed_cal_start_guard = *cpu1_status_guard();
        g_speed_cal_wait_started = xTaskGetTickCount();
        g_calibration_result = 0;
        g_speed_cal_progress = 0;
        g_speed_cal_current_len = 0;
        g_calibration_status = CALIB_RUNNING;
    }
    taskEXIT_CRITICAL();
}
CalibrationStatus_t get_speed_calibration_status(void) { return g_calibration_status; }
int32_t get_speed_calibration_result(void) { return g_calibration_result; }
int reset_weight_calibration(void) {
    taskENTER_CRITICAL();
    if (saving & SAVE_WEIGHT) {
        taskEXIT_CRITICAL();
        return 0;
    }
    g_weight_cal_status = WEIGHT_CAL_IDLE;
    g_weight_cal_distance_mm = 0U;
    g_weight_cal_progress = 0;
    g_weight_cal_result = 0;
    g_cal_target_mm = 0U;
    g_cal_distance_mm = 0U;
    g_cal_sum = 0;
    g_cal_count = 0U;
    taskEXIT_CRITICAL();
    return 1;
}
int start_weight_calibration(u16 sample_length) {
    taskENTER_CRITICAL();
    if (g_weight_cal_status == WEIGHT_CAL_RUNNING ||
        (sample_length && (!weight_speed_valid ||
         xTaskGetTickCount() - weight_speed_tick >= pdMS_TO_TICKS(100U)))) {
        taskEXIT_CRITICAL();
        return 0;
    }
    int speed_is_zero = weight_speed == 0U;
    g_weight_cal_distance_mm = 0U;
    g_weight_cal_last_motion = xTaskGetTickCount();
    g_cal_distance_mm = 0U;
    g_cal_sum = 0;
    g_cal_count = 0U;
    g_cal_target_mm = (uint32_t)sample_length * 1000U;
    g_weight_cal_progress = 0;
    g_weight_cal_result = 0;
    if (sample_length != 0U && !speed_is_zero) {
        TotalMonitorSwitch = 0U;
        g_weight_cal_status = WEIGHT_CAL_RUNNING;
    } else {
        g_weight_cal_status = WEIGHT_CAL_FAIL_ZERO;
    }
    taskEXIT_CRITICAL();
    if (sample_length == 0U || speed_is_zero)
        xil_printf("[WeightCal] Start rejected: %s\r\n",
                   sample_length == 0U ? "sample length is zero" : "primary speed is zero");
    return 1;
}

WeightCalView cpu0_weight_cal_view(void)
{
    taskENTER_CRITICAL();
    WeightCalView view = {
        .status = g_weight_cal_status,
        .distance_mm = g_weight_cal_distance_mm,
        .sample_length = g_cal_target_mm ? (u16)(g_cal_target_mm / 1000U) : SampleLength,
        .voltage = FrontCalibration,
        .progress = g_weight_cal_status == WEIGHT_CAL_SUCCESS ? 100U :
                    g_weight_cal_status == WEIGHT_CAL_RUNNING ? (u16)g_weight_cal_progress : 0U
    };
    taskEXIT_CRITICAL();
    return view;
}
WeightCalStatus_t get_weight_calibration_status(void) { return g_weight_cal_status; }
int32_t get_weight_calibration_result(void) { return g_weight_cal_result; }
void initialize_calibration(void) {}
uint8_t AutoDeadzoneGetState(void)
{
    return g_auto_deadzone_start || g_dz_state != DZ_IDLE;
}

AutoDeadzoneTelemetry AutoDeadzoneReadTelemetry(void)
{
    taskENTER_CRITICAL();
    AutoDeadzoneTelemetry telemetry = g_dz_telemetry;
    if (telemetry.state == DZ_IDLE) {
        if (g_auto_deadzone_start) {
            telemetry.state = 5U; /* Start request pending. */
            telemetry.reason = DZ_REASON_NONE;
        } else if (g_auto_dz_ref_valid)
            telemetry.state = 4U; /* Search complete, reference available. */
    }
    taskEXIT_CRITICAL();
    return telemetry;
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
    if (AutoDeadzoneGetState() || !g_auto_dz_ref_valid) return 0;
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
