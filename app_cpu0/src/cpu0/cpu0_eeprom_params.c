#include "xil_types.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "xstatus.h"
#include "eeprom.h"
#include "cpu0_eeprom_params.h"
#include "amp_shared.h"
#include "cpu1_ecat_snapshot.h"
#include "modbus/user_mb_app.h"
#include "cpu0_modbus_compat.h"
#include "xil_printf.h"
#include "cpu0_eeprom_boot.h"
#include "cpu0_storage_trace.h"

#if CPU0_EEPROM_LOG && CPU0_EEPROM_TIMING
Cpu0EepromIo cpu0_param_io;

static void report_save_profile(const Cpu0Trace *e)
{
    static const char *const names[EE_PHASE_COUNT] = {
        "cache", "prep", "invalidate", "slot", "slot_check", "commit",
        "record_check", "primary", "primary_check", "done"
    };
    if (!e->phase_count) return;
    const uint32_t *p = e->phase_ms;
    xil_printf("[EEPROM TIME] ms cache=%u prep=%u invalidate=%u slot=%u slot_check=%u commit=%u record_check=%u primary=%u primary_check=%u done=%u\r\n",
               p[EE_CACHE], p[EE_PREP], p[EE_INVALIDATE], p[EE_SLOT], p[EE_SLOT_VERIFY],
               p[EE_COMMIT], p[EE_RECORD_CHECK], p[EE_PRIMARY], p[EE_PRIMARY_VERIFY], p[EE_DONE]);
    xil_printf("[EEPROM IO] last=%s reads=%u writes=%u skipped=%u retries=%u\r\n",
               names[e->phase_count-1], e->io.reads, e->io.writes, e->io.skipped, e->io.retries);
}
#endif

#if CPU0_EEPROM_LOG || CPU0_MODBUS_TIMING
/* Multiple task producers, one low priority heartbeat consumer. */
enum { TRACE_CAP = 32 };
static Cpu0Trace trace_events[TRACE_CAP];
static unsigned trace_head, trace_tail, trace_lost;

void cpu0_trace_push(const Cpu0Trace *event)
{
    taskENTER_CRITICAL();
    if (trace_head - trace_tail < TRACE_CAP)
        trace_events[trace_head++ % TRACE_CAP] = *event;
    else
        ++trace_lost;
    taskEXIT_CRITICAL();
}

void cpu0_trace_drain(void)
{
    for (unsigned n = 0; n < 4; ++n) {
        Cpu0Trace event;
        taskENTER_CRITICAL();
        unsigned lost = trace_lost;
        trace_lost = 0;
        int available = trace_tail != trace_head;
        if (available) event = trace_events[trace_tail++ % TRACE_CAP];
        taskEXIT_CRITICAL();
        if (lost) xil_printf("[TRACE] dropped=%u\r\n", lost);
        if (!available) break;
        if (event.fc) {
            xil_printf("[MB] tid=%u FC%02u addr=%u %s=%u %s wait_ms=%u exec_ms=%u total_ms=%u\r\n",
                       event.seq, event.fc, event.index, event.fc == 6 ? "value" : "count",
                       event.count, event.status, event.wait_ms, event.ms, event.wait_ms+event.ms);
        } else if (event.slot) {
            xil_printf("[EEPROM] %s idx=%u %u->%u changed=%u slot=%c seq=%u CRC32=0x%08x commit+verify=OK ms=%u\r\n",
                       event.status, event.index, event.before, event.after, event.count,
                       event.slot, event.seq, event.crc, event.ms);
        } else {
            xil_printf("[EEPROM] %s idx=%u ms=%u\r\n", event.status, event.index, event.ms);
        }
#if CPU0_EEPROM_LOG && CPU0_EEPROM_TIMING
        if (!event.fc) report_save_profile(&event);
#endif
    }
}
#endif

extern USHORT usSRegHoldEEPROMBuf[S_REG_HOLDING_EEPROM_NREGS];
extern u16 *targetVariables[];

_Static_assert(CPU0_MODBUS_PARAM_COUNT * 2U == BOOT_BYTES &&
               S_REG_HOLDING_EEPROM_NREGS >= CPU0_MODBUS_PARAM_COUNT,
               "Parameter mirror layout mismatch");

/* Serialize parameter writers through verification and mirror publication.
   The periodic bridge never takes this mutex. */
static SemaphoreHandle_t param_mutex;
#if CPU0_EEPROM_JOURNAL
#if CPU0_EEPROM_LOG && CPU0_EEPROM_TIMING
/* param_mutex serializes the entire profile. Boot replay has no active profile. */
static TickType_t phase_start;
static uint32_t phase_ms[EE_PHASE_COUNT];
static unsigned active_phase = EE_PHASE_COUNT;

static void save_phase(unsigned next, TickType_t now)
{
    if (active_phase == EE_PHASE_COUNT) return;
    phase_ms[active_phase] = (now - phase_start) * portTICK_PERIOD_MS;
    phase_start = now;
    active_phase = next;
}
#define J_PHASE(next) save_phase((next), xTaskGetTickCount())
#define J_SKIP_PAGE() (++cpu0_param_io.skipped)
#endif
#include "cpu0_eeprom_journal.h"
_Static_assert((int)J_LEN == (int)BOOT_BYTES, "Journal size mismatch");

static void stage_word(unsigned index, u16 value)
{
    journal.target[2*index] = (u8)value;
    journal.target[2*index+1] = (u8)(value >> 8);
}

#if CPU0_EEPROM_LOG
static TickType_t save_start;
static unsigned save_first;

static void save_trace_end(Cpu0Trace *e)
{
    TickType_t now = xTaskGetTickCount();
    e->ms = (now - save_start) * portTICK_PERIOD_MS;
#if CPU0_EEPROM_TIMING
    e->phase_count = active_phase + 1;
    save_phase(EE_PHASE_COUNT, now);
    memcpy(e->phase_ms, phase_ms, sizeof phase_ms);
    e->io = cpu0_param_io;
#endif
    cpu0_trace_push(e);
}
#endif

static int begin_save(unsigned first)
{
#if CPU0_EEPROM_LOG
    save_first = first;
    save_start = xTaskGetTickCount();
#if CPU0_EEPROM_TIMING
    phase_start = save_start;
    active_phase = EE_CACHE;
    memset(phase_ms, 0, sizeof phase_ms);
    cpu0_param_io = (Cpu0EepromIo){0};
#endif
#else
    (void)first;
#endif
    if (j_begin()) return 1;
#if CPU0_EEPROM_LOG
    Cpu0Trace e = {.status = "cache invalid or blocked", .index = first};
    save_trace_end(&e);
#endif
    return 0;
}

static int finish_save(unsigned kind)
{
#if CPU0_EEPROM_LOG
    Cpu0Trace e = {.index = save_first, .status = "rejected"};
#if CPU0_STORAGE_VERBOSE || CPU0_EEPROM_TIMING
    for (unsigned i = 0; i < J_LEN; i += 2) {
        const uint8_t *a = journal.primary+i, *b = journal.target+i;
        if (a[0] == b[0] && a[1] == b[1]) continue;
        if (!e.count++) {
            e.index = i/2;
            e.before = a[0] | (a[1] << 8);
            e.after = b[0] | (b[1] << 8);
        }
    }
#endif
#endif
    int result = XST_FAILURE;
    if (!j_loadable(journal.target)) {
        journal.blocked = 0; /* Rejected before the first write. */
    } else if (j_commit(kind)) {
        result = XST_SUCCESS;
#if CPU0_EEPROM_LOG && (CPU0_STORAGE_VERBOSE || CPU0_EEPROM_TIMING)
        e.status = e.count ? "SAVE" : "unchanged";
        if (e.count && journal.latest >= 0) {
            const uint8_t *r = journal.slots[journal.latest];
            e.slot = 'A' + journal.latest;
            e.seq = j_get(r+8);
            e.crc = j_get(r+28);
        }
#endif
    }
#if CPU0_EEPROM_LOG
    if (journal.blocked) e.status = "transaction unresolved, saves blocked until reboot";
    if (CPU0_STORAGE_VERBOSE || CPU0_EEPROM_TIMING || result != XST_SUCCESS || journal.blocked)
        save_trace_end(&e);
#endif
    return result;
}
#else
static int write_page(unsigned first, const u16 *values, unsigned count)
{
    if (!values || !count || first >= CPU0_MODBUS_PARAM_COUNT ||
        count > CPU0_MODBUS_PARAM_COUNT - first)
        return XST_FAILURE;
    unsigned address = 0x1000U + 2U * first;
    if (address % PAGE_SIZE + 2U * count > PAGE_SIZE) return XST_FAILURE;
    u8 buffer[2U + PAGE_SIZE] = {(u8)(address >> 8), (u8)address};
    for (unsigned i = 0; i < count; ++i) {
        if (!targetVariables[first + i]) return XST_FAILURE;
        buffer[2U + 2U * i] = (u8)values[i];
        buffer[3U + 2U * i] = (u8)(values[i] >> 8);
    }
    return EepromWriteData(buffer, 2U + 2U * count);
}

#endif

static void publish_word(unsigned index, u16 value)
{
    usSRegHoldEEPROMBuf[index] = value;
    *targetVariables[index] = value;
}

static int switch_busy(unsigned first, unsigned count)
{
    return (first == 0U && g_calibration_status == CALIB_RUNNING) ||
           (first <= 52U && count > 52U - first && g_weight_cal_status == WEIGHT_CAL_RUNNING);
}

int cpu0_write_params(unsigned first, const u16 *values, unsigned count)
{
    if (!values || !count || first >= CPU0_MODBUS_PARAM_COUNT ||
        count > CPU0_MODBUS_PARAM_COUNT - first) return XST_FAILURE;
    if (switch_busy(first, count) || !param_mutex ||
        xSemaphoreTake(param_mutex, pdMS_TO_TICKS(40U)) != pdTRUE)
        return XST_FAILURE;
    /* Do not queue a stale switch value behind a calibration commit. */
    if (switch_busy(first, count)) {
        xSemaphoreGive(param_mutex);
        return XST_FAILURE;
    }
#if CPU0_EEPROM_JOURNAL
    int result = XST_FAILURE;
    if (begin_save(first)) {
        for (unsigned i = 0; i < count; ++i) stage_word(first+i, values[i]);
        result = finish_save(count == 1 && first == 4 ? 5 : 3);
    }
#else
    int result = write_page(first, values, count);
#endif
    if (result == XST_SUCCESS) {
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < count; ++i)
            publish_word(first + i, values[i]);
        /* Calibration may have started during I2C. Keep its runtime override. */
        if (g_calibration_status == CALIB_RUNNING) StateQuantity &= (u16)~1U;
        if (g_weight_cal_status == WEIGHT_CAL_RUNNING) TotalMonitorSwitch = 0U;
        taskEXIT_CRITICAL();
    }
    xSemaphoreGive(param_mutex);
    return result;
}

/* Legacy mode writes the enable word last. Journal mode stages the group. */
int cpu0_commit_calibration(Cpu0ParamWrite *fields, unsigned count)
{
    if (!fields || !count || count > 8U || !param_mutex) return XST_FAILURE;
    for (unsigned i = 0; i < count; ++i)
        if (fields[i].index >= CPU0_MODBUS_PARAM_COUNT || !fields[i].value ||
            !targetVariables[fields[i].index]) return XST_FAILURE;
    if (xSemaphoreTake(param_mutex, pdMS_TO_TICKS(250U)) != pdTRUE)
        return XST_FAILURE;
    if (fields[count - 1U].index == 0U)
        fields[count - 1U].value = StateQuantity | 1U;
#if CPU0_EEPROM_JOURNAL
    int result = XST_FAILURE;
    if (begin_save(fields[0].index)) {
        for (unsigned i = 0; i < count; ++i)
            stage_word(fields[i].index, fields[i].value);
        result = finish_save(fields[count-1].index == 52U ? 2 : 1);
    }
#else
    int result = XST_SUCCESS;
    for (unsigned i = 0; i < count; ++i) {
        result = write_page(fields[i].index, &fields[i].value, 1U);
        if (result != XST_SUCCESS) break;
    }
#endif
    if (result == XST_SUCCESS) {
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < count; ++i)
            publish_word(fields[i].index, fields[i].value);
        taskEXIT_CRITICAL();
    }
    xSemaphoreGive(param_mutex);
    return result;
}

int cpu0_eeprom_load(void)
{
    uint8_t image[BOOT_BYTES];
#if CPU0_EEPROM_LOG
    xil_printf("[EEPROM] AT24C64D init OK journal=%u\r\n", CPU0_EEPROM_JOURNAL);
#endif
    if (!param_mutex) param_mutex = xSemaphoreCreateMutex();
    if (!param_mutex) return XST_FAILURE;
    for (unsigned i = 0; i < CPU0_MODBUS_PARAM_COUNT; ++i)
        if (!targetVariables[i]) return XST_FAILURE;
#if CPU0_EEPROM_FORCE_DEFAULTS
#if CPU0_EEPROM_JOURNAL
    _Static_assert((unsigned)J_A == BOOT_SLOTS && J_B + J_SLOT == BOOT_END &&
                   J_A + J_SLOT == J_B, "factory journal layout");
#endif
    xil_printf("[EEPROM] FORCE FACTORY DEFAULTS enabled: resetting 72 parameters and A/B\r\n");
    const char *failure = boot_force_defaults(image);
    if (failure) {
        xil_printf("[EEPROM] Factory reset failed: %s\r\n", failure);
        return XST_FAILURE;
    }
    xil_printf("[EEPROM] Factory defaults verified, flag=0xF4\r\n");
#endif
#if CPU0_EEPROM_JOURNAL
    int recovered = j_boot_scan();
#if CPU0_EEPROM_LOG
    /* The scan retains the slot bytes from before replay, including PENDING. */
    for (int i = 0; i < 2; ++i) {
        if (!(journal.scanned & (1U << i))) continue;
        const uint8_t *r = journal.slots[i];
        int state = j_inspect(r);
        if (state >= J_PENDING)
            xil_printf("[EEPROM] Slot %c: %s seq=%u CRC32=0x%08x OK\r\n",
                       'A'+i, state == J_PENDING ? "PENDING" : "DONE",
                       j_get(r+8), j_get(r+28));
        else
            xil_printf("[EEPROM] Slot %c: %s\r\n", 'A'+i, state == J_EMPTY ? "EMPTY" :
                       state == J_PREPARING ? "PREPARING" : "INVALID");
    }
    if (recovered && journal.latest >= 0 &&
        j_inspect(journal.slots[journal.latest]) == J_PENDING)
        xil_printf("[EEPROM] Recovery complete slot=%c primary verified\r\n", 'A'+journal.latest);
#endif
    if (!recovered) {
        xil_printf("[EEPROM] journal recovery failed\r\n");
        return XST_FAILURE;
    }
#endif
    const char *error = boot_load_image(image);
#if CPU0_EEPROM_JOURNAL
    if (!error && !j_cache_boot(image))
        error = "invalid or inconsistent boot image";
#endif
    if (error) {
        xil_printf("[EEPROM] %s\r\n", error);
        return XST_FAILURE;
    }

    taskENTER_CRITICAL();
    for (unsigned i = 0; i < CPU0_MODBUS_PARAM_COUNT; ++i) {
        u16 value = image[2*i] | ((u16)image[2*i+1] << 8);
        if (i == 69U && (!value || value == 0xffffU))
            value = cpu0_factory_defaults[i];
        publish_word(i, value);
    }
    taskEXIT_CRITICAL();
#if CPU0_EEPROM_LOG
    xil_printf("[EEPROM] flag=0x%02x %s loaded=%u/%u\r\n", boot_initial_flag,
               boot_provisioned ? "defaults verified, flag now 0xF4" : "existing",
               CPU0_MODBUS_PARAM_COUNT, CPU0_MODBUS_PARAM_COUNT);
    xil_printf("[EEPROM] RearDraft=%u TotalDraft=%u DeadZone=%u PresetWeight=%u\r\n",
               RearDraft, TotalDraftMultiple, DeadZoneLength, PresetWeight);
#endif
    return XST_SUCCESS;
}

void cpu0_publish_command(void)
{
    Cpu1ControlCommand local = {0};
    Cpu1ControlCommand *command = &local;
    static uint32_t publish_sequence;
    uint32_t sequence = amp_next_publish_seq(publish_sequence);
    publish_sequence = sequence;
    command->version = CPU1_SNAPSHOT_VERSION;
    command->sequence = sequence;
    taskENTER_CRITICAL();
    command->speed_cal_request = g_speed_cal_request;
    command->speed_cal_options = g_speed_cal_options;
    command->state_quantity = StateQuantity;
    command->rear_draft = RearDraft;
    command->t1_diameter = T1Diameter;
    command->t2_diameter = T2Diameter;
    command->total_draft_multiple = TotalDraftMultiple;
    command->deadzone_mm = DeadZoneLength;
    command->trial_deadzone_mm = g_auto_dz_trial_mm;
    command->start_comp_coeff = StartCompCoeff;
    command->stop_comp_coeff = StopCompCoeff;
    command->first_stage_start_comp_coeff = FirstStageStartCompCoeff;
    command->inching_comp_coeff = InchingCompCoeff;
    command->creep_comp_coeff = CreepCompCoeff;
    command->tg_min_speed = TGMinSpeed;
    command->d_value = DValue;
    command->quality_alarm_bits = g_cpu0_quality_alarm_bits;
    command->magnification_permille = MagnificationRatio;
    command->rollers_tratio = CPU0_FIXED_ROLLERS_TRATIO;
    command->rollers_diameter = CPU0_FIXED_ROLLERS_DIAMETER;
    command->rated_speed = RatedSpeed;
    command->creep_speed = CreepSpeed;
    command->front_tens_fixed_gear = FrontTensFixedGear;
    command->front_tens_change_gear_a = FrontTensChangeGearA;
    command->inching_speed = InchingSpeed;
    command->rated_speed_calibration = RatedSpeedCalibration;
    command->creep_speed_calibration = CreepSpeedCalibration;
    command->inching_speed_calibration = InchingSpeedCalibration;
    command->convex_calibration_zero = CPU0_FIXED_CONVEX_CALIBRATION_ZERO;
    command->convex_calibration_ceiling = CPU0_FIXED_CONVEX_CALIBRATION_CEILING;
    command->convex_calibration_floor = CPU0_FIXED_CONVEX_CALIBRATION_FLOOR;
    command->tg_calibration_zero = TGCalibrationZero;
    command->tg_calibration_ceiling = TGCalibrationCeiling;
    command->tg_calibration_floor = TGCalibrationFloor;
    command->weight_adjustment_coefficient = WeightAdjustmentCoefficient;
    command->back_roller_rated_speed = BackRollerRatedSpeed;
    command->back_roller_creep_speed = BackRollerCreepSpeed;
    command->back_roller_inching_speed = BackRollerInchingSpeed;
    command->back_roller_rated_speed_cal = BackRollerRatedSpeedCal;
    command->back_roller_creep_speed_cal = BackRollerCreepSpeedCal;
    command->back_roller_inching_speed_cal = BackRollerInchingSpeedCal;
    taskEXIT_CRITICAL();
    cpu1_snapshot_write_begin(cpu1_command_guard(), sequence);
    *cpu1_command_snapshot() = local;
    cpu1_snapshot_write_end(cpu1_command_guard(), sequence);
}
