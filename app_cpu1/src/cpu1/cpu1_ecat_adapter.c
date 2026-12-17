#include "FreeRTOS.h"
#include "task.h"
#include "xil_printf.h"
#include "amp_shared.h"
#include "cpu1_ecat_snapshot.h"
#include "cpu1_appl_io.h"
#include "cpu1_control_runtime.h"
#include "cpu1_params.h"
#include "cpu1_timing.h"
#include "cpu1_profile.h"
#include "cpu1_sm_diag.h"
#include "time_utils.h"
#include "position_fifo.h"
#include "ax58100hw.h"
#include "esc.h"
#include "ecatslv.h"
#include "mailbox.h"
#include "line.h"
#include "timer.h"
#include <stdint.h>

/* Missing production entry points must fail the link. */
extern unsigned short MainInit(void);
extern void MainLoop(void);
extern unsigned char HW_Init(void);
extern void HW_StartInterrupts(void);
extern volatile PositionFIFO *g_pPositionFIFO;
extern u16 DeadZoneLength;
extern Cpu1AlarmState g_alarm_status;
extern volatile float g_outputThickness;
extern uint32_t g_cpu1_quality_alarm_bits;
extern int16_t g_cpu1_realtime_d_value;
extern uint16_t StateQuantity;
extern uint16_t g_cpu1_realtime_draft_ratio, g_cpu1_tg_measured_um;
extern volatile float s_ecatOutputThickness;
extern volatile int32_t g_d_alarm_value;

volatile uint16_t g_cpu1_al_status_code;
Cpu1SmDiag cpu1_sm_enable, cpu1_sm_disable;
Cpu1SmFault cpu1_sm_fault;

static void publish_timing(const AmpTiming *sample)
{
    volatile AmpTimingBlock *block = amp_timing();
    uint32_t next = (block->guard & ~1U) + 2U;
    block->guard = next - 1U;
    amp_barrier();
    block->sample = *sample;
    amp_barrier();
    block->guard = next;
}

/* Task context only. Stop the local SSC sources, leave the RTOS heartbeat
   alive and publish diagnostics before trying any more ESC accesses. */
static void stop_on_sm_fault(AmpTiming *timing, int running)
{
    volatile AmpShared *shared = amp_shared();
    volatile AmpSlot *slot = &shared->cpu[1];
    if (running) {
        ESC_DisableInterrupt();
#if DC_SUPPORTED
        SYNC0_DisableInterrupt();
        SYNC1_DisableInterrupt();
#endif
        TIMER_DisableInterrupt();
        TIMER_Stop();
    }
    bEcatInputUpdateRunning = bEcatOutputUpdateRunning = FALSE;
    bMbxRunning = bEcatWaitForAlControlRes = FALSE;
    bDcSyncActive = bEscIntEnabled = FALSE;
    *cpu1_status_guard() = 0U;
    slot->session = 0U;
    slot->ecat_init = AMP_SM_FAULT;
    timing->session = shared->cpu[0].session;
    timing->cycles = slot->ecat_cycles;
    timing->sm_fault_op = cpu1_sm_fault.operation;
    timing->sm_fault_channel = cpu1_sm_fault.channel;
    timing->sm_fault_readback = cpu1_sm_fault.readback;
    timing->sm_fault_us = cpu1_sm_fault.elapsed_us;
    timing->sm_fault_polls = cpu1_sm_fault.polls;
    publish_timing(timing);
    g_cpu1_al_status_code = ALSTATUSCODE_UNSPECIFIEDERROR;
    SetALStatus(STATE_INIT | STATE_CHANGE, ALSTATUSCODE_UNSPECIFIEDERROR);
    for (;;) vTaskSuspend(NULL);
}

void cpu1_ecat_task(void *argument)
{
    (void)argument;
    /* ARM_CA9 with configUSE_TASK_FPU_SUPPORT=1 opts in per task. */
    portTASK_USES_FLOATING_POINT();
    volatile AmpShared *shared = amp_shared();
    volatile AmpSlot *slot = &shared->cpu[1];
    slot->session = 0U;
    volatile Cpu1ControlStatus *status = cpu1_status_snapshot();
    uint32_t init_status = 0U;
    AmpTiming timing = {0};
    Cpu1TimingState phases = {0};
    timing.run_min_period_us = UINT32_MAX;
    publish_timing(&timing);
    timing.version = AMP_TIMING_ABI;
    uint32_t previous_start = 0U, report_cycles = 0U;
    int have_start = 0;
    timing.period_min_us = UINT32_MAX;
    uint32_t status_sequence = 0U;
    uint32_t al_count = 0U, last_al = 0U;

    slot->ecat_init = 0U;
    *cpu1_status_guard() = 0U;
    amp_barrier();
    slot->ecat_cycles = 0U;
    slot->ecat_last_us = 0U;
    slot->ecat_max_us = 0U;
    slot->ecat_stage = 0U;
    status->version = CPU1_SNAPSHOT_VERSION;
    status->sequence = 0U;
    status->ecat_state = slot->ecat_init;
    status->alarm_bits = 0U;
    status->speed_milli = 0U;
    status->output_thickness_um = 0U;
    status->primary_speed_milli = 0U;
    status->secondary_speed_milli = 0U;
    status->thickness_raw = 0U;
    status->position_mm = 0U;
    status->sample_sequence = 0U;
    status->pdo_valid = 0U;
    status->calibration_position_mm = 0U;
    status->calibration_sample_sequence = 0U;
    status->active_deadzone_mm = 0U;
    status->fifo_deadzone_passed = 0U;
    status->d_alarm_value = 0;
    status->realtime_d_value = 0;
    status->realtime_draft_ratio = 0U;
    status->tg_measured_um = 0U;
    status->ecat_compensated_thickness_um = 0.0f;
    status->applied_state_quantity = 0U;
    status->ecat_cycles = 0U;
    status->ecat_max_us = 0U;
    /* Keep the snapshot invalid until the first complete control cycle. */
    const char *stage = "LINE";
    init_status = (uint32_t)LINE_Init();
    if (init_status == 0U) {
        stage = "HW";
        init_status = (uint32_t)HW_Init();
    }
    if (init_status == 0U) {
        /* AX58100 has eight SyncManagers. Reject invalid PDI data before SSC. */
        UINT16 info = 0U;
        HW_EscReadWord(info, ESC_COMM_INFO_OFFSET);
        stage = "SM_COUNT";
        if (((SWAPWORD(info) & ESC_SM_CHANNELS_MASK) >> ESC_SM_CHANNELS_SHIFT) != 8U)
            init_status = 0x10000U | (uint32_t)info;
    }
    if (init_status == 0U) {
        stage = "SSC";
        init_status = (uint32_t)MainInit() << 8;
        if (cpu1_sm_fault.operation) stop_on_sm_fault(&timing, 0);
    }
    if (init_status != 0U) {
        slot->ecat_init = init_status;
        amp_barrier();
        xil_printf("[CPU1 ECAT] init failed stage=%s code=0x%x, task suspended\r\n",
                   stage, (unsigned)init_status);
        for (;;)
            vTaskSuspend(NULL);
    }
    HW_StartInterrupts();
    slot->ecat_init = AMP_MAGIC;
    status->ecat_state = AMP_MAGIC;
    amp_barrier();

    TickType_t last = xTaskGetTickCount();
    uint16_t applied_deadzone = 0U;
    extern uint32_t g_cpu1_trial_deadzone_mm;
    for (;;) {
        uint32_t start = getSystemTime_us();
        uint32_t period = start - previous_start;
        if (have_start) {
            if (period < timing.period_min_us)
                timing.period_min_us = period;
            if (period > timing.period_max_us) timing.period_max_us = period;
        }
        have_start = 1;
        previous_start = start;
        slot->ecat_stage = 1U;
        status_sequence = amp_next_publish_seq(status_sequence);
        cpu1_snapshot_write_begin(cpu1_status_guard(), status_sequence);
        status->sequence = status_sequence | 1U;

        /* CPU1 的应用 MainLoop 可能首次创建 FIFO，必须先同步 CPU0 参数。 */
        uint32_t session = shared->cpu[0].session;
        amp_barrier();
        uint32_t applied = cpu1_params_sync();
        if (applied && session != timing.session) {
            al_count = 0U;
            timing.session = session;
            slot->session = session; /* Published under the status guard. */
        }
        MainLoop();
        if (cpu1_sm_fault.operation) stop_on_sm_fault(&timing, 1);
        UINT16 al_status = 0U;
        UINT16 al_status_code = 0U;
        HW_EscReadWord(al_status, ESC_AL_STATUS_OFFSET);
        HW_EscReadWord(al_status_code, ESC_AL_STATUS_CODE_OFFSET);
        al_status = SWAPWORD(al_status);
        al_status_code = SWAPWORD(al_status_code);
        status->ecat_state = al_status;
        g_cpu1_al_status_code = al_status_code;
        uint32_t event = ((uint32_t)al_status_code << 16) | al_status;
        if (!al_count || event != last_al) {
            volatile Cpu1AlHistory *history = cpu1_al_history();
            history->session = timing.session;
            history->events[al_count % CPU1_AL_HISTORY] = event;
            history->count = ++al_count;
            last_al = event;
        }
        slot->ecat_stage = 2U;
        uint16_t desired_deadzone = g_cpu1_trial_deadzone_mm != 0U ?
            (uint16_t)g_cpu1_trial_deadzone_mm : DeadZoneLength;
        if (g_pPositionFIFO == NULL && desired_deadzone > 0U) {
            g_pPositionFIFO = initPositionFIFO(STATIC_QUEUE_CAPACITY,
                                               (float)desired_deadzone,
                                               TARGET_POSITION_INTERVAL_MM);
            if (g_pPositionFIFO != NULL) applied_deadzone = desired_deadzone;
        } else if (g_pPositionFIFO != NULL && desired_deadzone > 0U &&
                   desired_deadzone != applied_deadzone) {
            if (setDeadzoneLength(g_pPositionFIFO, (float)desired_deadzone))
                applied_deadzone = desired_deadzone;
        }
        status->active_deadzone_mm = g_pPositionFIFO != NULL ? applied_deadzone : 0U;
        status->fifo_deadzone_passed = isDeadzonePassed(g_pPositionFIFO);
        slot->ecat_stage = 3U;
        Cpu1ApplInputs inputs;
        Cpu1ApplOutputs outputs = {0};
        Cpu1AlarmState alarms;
        cpu1_appl_inputs_read(&inputs);
        status->primary_speed_milli = inputs.primary_speed_rpm > 0.0f
            ? (uint32_t)(inputs.primary_speed_rpm * 1000.0f) : 0U;
        status->secondary_speed_milli = inputs.secondary_speed_rpm > 0.0f
            ? (uint32_t)(inputs.secondary_speed_rpm * 1000.0f) : 0U;
        status->calibration_position_mm = inputs.position_mm;
        status->calibration_sample_sequence = inputs.sample_sequence;
        status->sample_sequence = inputs.sample_sequence;
        status->thickness_raw = (uint32_t)(int32_t)inputs.thickness_raw;
        status->pdo_valid = inputs.valid ? 1U : 0U;
        status->d_alarm_value = g_d_alarm_value;
        status->realtime_d_value = g_cpu1_realtime_d_value;
        status->realtime_draft_ratio = g_cpu1_realtime_draft_ratio;
        status->tg_measured_um = g_cpu1_tg_measured_um;
        status->ecat_compensated_thickness_um = s_ecatOutputThickness;
        status->applied_state_quantity = StateQuantity;
        status->speed_cal_request = g_cpu1_speed_cal_request;
        status->speed_cal_status = g_cpu1_calibration_status == CPU1_CALIB_FAIL_TIMEOUT ? 4U :
            g_cpu1_calibration_status >= CPU1_CALIB_FAIL_SPEED ? 3U : g_cpu1_calibration_status;
        status->speed_cal_length_mm = g_cpu1_speed_cal_current_len;
        status->speed_cal_progress = g_cpu1_speed_cal_progress;
        status->speed_cal_result = g_cpu1_calibration_result;
        status->speed_cal_speed = g_cpu1_calibration_speed;
        status->speed_cal_voltage = g_cpu1_calibration_voltage;
        slot->ecat_stage = 4U;
        outputs.sequence = inputs.sample_sequence;
        outputs.output_thickness_um = g_outputThickness;
        outputs.stop_request = g_cpu1_quality_alarm_bits & 1U;
        alarms = g_alarm_status;
        cpu1_appl_outputs_publish(&outputs);
        cpu1_appl_alarm_publish(&alarms);
        slot->ecat_stage = 5U;
        uint32_t elapsed = getSystemTime_us() - start;
        slot->ecat_cycles++;
        status->ecat_cycles = slot->ecat_cycles;
        slot->ecat_last_us = elapsed;
        if (elapsed > slot->ecat_max_us) slot->ecat_max_us = elapsed;
        status->ecat_max_us = slot->ecat_max_us;
        status->sequence = status_sequence;
        cpu1_snapshot_write_end(cpu1_status_guard(), status_sequence);
        slot->ecat_stage = 6U;
        amp_barrier();
        if (elapsed > 1000U) ++timing.overruns;
        cpu1_timing_record(&timing, &phases, period, elapsed, applied != 0U, g_command_stale_count);
        cpu1_command_timing(&timing, &phases, start, slot->ecat_cycles,
                            applied, g_command_stale_count, shared->cpu[0].net_phase,
                            shared->cpu[0].exchange_ready != 0U);
        if (++report_cycles == 100U) {
            report_cycles = 0U;
            timing.cycles = slot->ecat_cycles;
            timing.last_us = elapsed;
            timing.max_us = slot->ecat_max_us;
            uint32_t epoch = cpu1_profile_epoch;
            timing.profile = cpu1_profile;
            timing.fifo_dt_us = g_fifo_actual_dt_us;
            timing.command_stale = g_command_stale_count;
            timing.pdo_maps = g_pdo_rx_sequence;
            timing.sm_enable_calls = cpu1_sm_enable.calls;
            timing.sm_enable_us = cpu1_sm_enable.max_us;
            timing.sm_enable_channel = cpu1_sm_enable.channel;
            timing.sm_enable_polls = cpu1_sm_enable.max_polls;
            timing.sm_disable_calls = cpu1_sm_disable.calls;
            timing.sm_disable_us = cpu1_sm_disable.max_us;
            timing.sm_disable_channel = cpu1_sm_disable.channel;
            timing.sm_disable_polls = cpu1_sm_disable.max_polls;
            if (epoch == cpu1_profile_epoch)
                publish_timing(&timing);
            else
                report_cycles = 99U; /* Retry next cycle without waiting. */
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1));
    }
}










