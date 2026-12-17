#include "FreeRTOS.h"
#include "task.h"
#include "xil_printf.h"
#include "xstatus.h"
#include "amp_shared.h"
#if AMP_CPU_ID == 0
#include "xil_cache.h"
#include "xil_io.h"
#include "cpu0_eeprom_params.h"
#include "cpu0_storage_trace.h"
#include "cpu0_amp_diag.h"
#include "cpu0_status_session.h"
#include "cpu1_ecat_snapshot.h"
#include "eeprom.h"
#include "cpu0_ch1_rt_dma.h"
#include "cpu0_ch1_pipeline.h"
#include "sys/lwip_tcp_task.h"
#include "mb.h"
#include "semphr.h"
#include "http/web_ip_cfg.h"
int cpu0_start_save_task(void);
void cpu0_modbus_compat_update(void);
#endif
#if AMP_CPU_ID == 1
#include "cpu1_ecat_adapter.h"
#include "timer.h"
#endif
#ifndef AMP_CPU_ID
#error Define AMP_CPU_ID as 0 or 1
#endif
#if AMP_CPU_ID != 0 && AMP_CPU_ID != 1
#error Invalid AMP_CPU_ID
#endif
/* Inspect these globals in each ELF's debug context. */
volatile uint32_t g_local_heartbeat, g_peer_heartbeat, g_amp_error;

#if AMP_CPU_ID == 0
#define ZYNQ_SLCR_BOOT_MODE_REG 0xF800025CU
#define ZYNQ_BOOT_MODE_MASK 0x7U
#define ZYNQ_BOOT_MODE_QSPI 0x1U
#define ZYNQ_CPU1_BOOT_VECTOR 0xFFFFFFF0U
/* Must match the entry of the CPU1 ELF packaged in BOOT.BIN. */
#define AMP_CPU1_ENTRY 0x02000000U

static int cpu0_is_qspi_boot(void)
{
    return (Xil_In32(ZYNQ_SLCR_BOOT_MODE_REG) & ZYNQ_BOOT_MODE_MASK) ==
           ZYNQ_BOOT_MODE_QSPI;
}

static void cpu0_start_cpu1(void)
{
    /* Zynq BootROM parks CPU1 in WFE. Publish its entry through high OCM. */
    Xil_Out32(ZYNQ_CPU1_BOOT_VECTOR, AMP_CPU1_ENTRY);
    Xil_DCacheFlushRange(ZYNQ_CPU1_BOOT_VECTOR, sizeof(uint32_t));
    __asm__ volatile("dsb sy\n\tsev" ::: "memory");
    xil_printf("[AMP CPU0] QSPI: CPU1 wake sent, entry=0x%08x\r\n", AMP_CPU1_ENTRY);
}

extern SemaphoreHandle_t xLWIP_Ready_Sem;
extern void vMBTCPPortHousekeeping(void);

static void modbus_task(void *arg)
{
    eMBErrorCode status;
    (void)arg;

    /* lwip_init_task 在 CPU0 heartbeat 任务中创建，Modbus 任务可能先运行。 */
    while (xLWIP_Ready_Sem == NULL)
        vTaskDelay(pdMS_TO_TICKS(10));
    if (xSemaphoreTake(xLWIP_Ready_Sem, portMAX_DELAY) != pdTRUE) {
        xil_printf("[Modbus] lwIP ready semaphore failed\r\n");
        g_amp_error = 6U;
        vTaskDelete(NULL);
        return;
    }

    xil_printf("[Modbus] initializing TCP port %u\r\n", (unsigned)MB_TCP_PORT_USE_DEFAULT);
    status = eMBTCPInit(MB_TCP_PORT_USE_DEFAULT);
    if (status != MB_ENOERR) {
        xil_printf("[Modbus] eMBTCPInit status=%d\r\n", (int)status);
        g_amp_error = 7U;
        vTaskDelete(NULL);
        return;
    }
    status = eMBEnable();
    if (status != MB_ENOERR) {
        xil_printf("[Modbus] eMBEnable status=%d\r\n", (int)status);
        g_amp_error = 7U;
        vTaskDelete(NULL);
        return;
    }
    xil_printf("[Modbus] TCP server ready on port 502\r\n");

    for (;;) {
        (void)eMBPoll();
        vMBTCPPortHousekeeping();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

extern volatile uint32_t g_bridge_reads, g_bridge_read_fail, g_bridge_fail_peak;

/* Observe the applied FIFO setting, not the original command sequence.
   A busy snapshot is retried on a later heartbeat, never in a spin loop. */
static void report_fifo_once(void)
{
    static int reported;
    if (reported) return;
    Cpu1ControlStatus status;
    if (!cpu0_current_status_read(&status) || !status.active_deadzone_mm) return;
    reported = 1;
    xil_printf("[FIFO] CPU1 status_version=%u status_seq=%u active_deadzone_mm=%u\r\n",
               (unsigned)status.version, (unsigned)status.sequence, (unsigned)status.active_deadzone_mm);
}

static const char *al_error_name(unsigned code)
{
    /* SSC V5.13 ecatslv.h. Always print the raw code, including vendor codes. */
    switch (code) {
    case 0x01: return "Unspecified error";
    case 0x06: return "Firmware/SII mismatch";
    case 0x11: return "Invalid state transition";
    case 0x16: return "Invalid PREOP mailbox configuration";
    case 0x17: return "Invalid SM configuration";
    case 0x18: return "No valid inputs";
    case 0x19: return "No valid outputs";
    case 0x1a: return "Synchronization error";
    case 0x1b: return "SM watchdog";
    case 0x1c: return "Invalid SM types";
    case 0x1d: return "Invalid output configuration";
    case 0x1e: return "Invalid input configuration";
    case 0x1f: return "Invalid watchdog configuration";
    case 0x24: return "Invalid input mapping";
    case 0x25: return "Invalid output mapping";
    case 0x2e: return "Cycle time too short";
    case 0x30: return "Invalid DC sync configuration";
    case 0x32: return "DC PLL error";
    case 0x34: return "DC sync timeout";
    case 0x35: return "Invalid DC sync cycle";
    case 0x36: return "Invalid SYNC0 cycle";
    case 0x37: return "Invalid SYNC1 cycle";
    default: return "See SSC AL status code";
    }
}

static void report_al_changes(void)
{
    /* Heartbeat runs every 100 ms. Bound UART traffic even for alternating
       error/ack events. A quiet half second ends the burst early. */
    static uint32_t session, seen, printed[CPU1_AL_HISTORY];
    static unsigned used, suppressed, missed, age, quiet;
    uint32_t guard = *cpu1_status_guard();
    if (!guard || (guard & 1U)) return;
    amp_barrier();
    Cpu1AlHistory h = *cpu1_al_history();
    uint32_t echo = amp_shared()->cpu[1].session;
    amp_barrier();
    if (!cpu1_snapshot_guard_valid(guard, *cpu1_status_guard()) ||
        !cpu0_session_matches(echo) || h.session != echo) return;
    if (session != echo || seen > h.count) {
        session = echo;
        seen = 0;
        used = suppressed = missed = age = quiet = 0;
    }
    if (seen != h.count) quiet = 0;
    else if (!used) return;
    else ++quiet;
    if (h.count - seen > CPU1_AL_HISTORY) {
        missed += h.count - seen - CPU1_AL_HISTORY;
        seen = h.count - CPU1_AL_HISTORY;
    }
    while (seen < h.count) {
        uint32_t event = h.events[seen++ % CPU1_AL_HISTORY];
        unsigned i = 0;
        while (i < used && printed[i] != event) ++i;
        if (i < used || used == CPU1_AL_HISTORY) {
            ++suppressed;
            continue;
        }
        printed[used++] = event;
        unsigned state = event & 0xffffU, code = event >> 16;
        const char *name;
        switch (state & 15U) {
        case 1: name = "INIT"; break;
        case 2: name = "PREOP"; break;
        case 3: name = "BOOT"; break;
        case 4: name = "SAFEOP"; break;
        case 8: name = "OP"; break;
        default: name = "UNKNOWN"; break;
        }
        xil_printf("[ECAT STATE] %s state=0x%02x error=%u code=0x%04x %s\r\n",
                   name, state, (state >> 4) & 1U, code, code ? al_error_name(code) : "");
    }
    if (++age >= 100U || quiet >= 5U) {
        if (suppressed || missed) {
            uint32_t latest = h.events[(seen - 1U) % CPU1_AL_HISTORY];
            xil_printf("[ECAT SUMMARY] suppressed=%u missed=%u last=0x%02x code=0x%04x\r\n",
                       suppressed, missed, (unsigned)(latest & 0xffffU), (unsigned)(latest >> 16));
        }
        used = suppressed = missed = age = quiet = 0;
    }
}

#ifndef CPU0_ECAT_VERBOSE
#define CPU0_ECAT_VERBOSE 0
#endif

static void report_bridge(void)
{
    if (!CPU0_ECAT_VERBOSE) {
        static unsigned waits;
        if (waits++ % 6U == 0U)
            xil_printf("[AMP] waiting for valid CPU1 timing, heartbeat=%u\r\n",
                       (unsigned)g_peer_heartbeat);
        return;
    }
    taskENTER_CRITICAL();
    Cpu0BridgeDiag d = cpu0_bridge_diag;
    uint32_t phy_start = cpu0_phy_start, phy_end = cpu0_phy_end;
    uint32_t phase = amp_shared()->cpu[0].net_phase;
    taskEXIT_CRITICAL();
    uint32_t until = d.first_seq ? d.first_status : xTaskGetTickCount();
    xil_printf("[AMP START] session=%u confirmed=%u publish_ms=%u first_status_seq=%u wait_ms=%u pre_ok=%u pre_seq=%u pre_fail=%u\r\n",
               (unsigned)amp_shared()->cpu[0].session, (unsigned)(d.first_seq != 0U),
               (unsigned)(d.first_publish * portTICK_PERIOD_MS), (unsigned)d.first_seq,
               (unsigned)((until - d.first_publish) * portTICK_PERIOD_MS),
               (unsigned)d.pre_ok, (unsigned)d.pre_seq, (unsigned)d.pre_fail);
    xil_printf("[AMP NET] phase=%u phy_ms=%u..%u publish_gap_ms=%u at_ms=%u\r\n",
               (unsigned)phase, (unsigned)(phy_start * portTICK_PERIOD_MS),
               (unsigned)(phy_end * portTICK_PERIOD_MS),
               (unsigned)(d.max_publish_gap * portTICK_PERIOD_MS),
               (unsigned)(d.gap_start * portTICK_PERIOD_MS));
    if (d.first_seq)
        xil_printf("[AMP RUN] bridge_fail=%u/%u peak=%u\r\n",
                   (unsigned)d.failures, (unsigned)d.reads, (unsigned)d.peak);
}

/* Convert timer counts outside the real-time core. Nested handler times
   are inclusive, so the individual maxima cannot be added. */
static unsigned profile_ns(const AmpControlProfile *p, unsigned id)
{
    if (!p->tick_hz) return 0U;
    uint64_t ns = ((uint64_t)p->event[id].max_ticks * 1000000000ULL +
                   p->tick_hz / 2U) / p->tick_hz;
    return ns > UINT32_MAX ? UINT32_MAX : (unsigned)ns;
}

static void report_control_profile(const AmpTiming *t)
{
    const AmpControlProfile *p = &t->profile;
    xil_printf("[ECAT IRQ] calls/max_ns PDI=%u/%u SYNC0=%u/%u SYNC1=%u/%u TTC=%u/%u\r\n",
               (unsigned)p->event[AMP_PDI].calls, profile_ns(p, AMP_PDI),
               (unsigned)p->event[AMP_SYNC0].calls, profile_ns(p, AMP_SYNC0),
               (unsigned)p->event[AMP_SYNC1].calls, profile_ns(p, AMP_SYNC1),
               (unsigned)p->event[AMP_TTC].calls, profile_ns(p, AMP_TTC));
    xil_printf("[ECAT APPL] calls=%u max_ns=%u same_tick=%u no_fifo=%u\r\n",
               (unsigned)p->event[AMP_APPL].calls, profile_ns(p, AMP_APPL),
               (unsigned)p->same_tick, (unsigned)p->no_fifo);
    xil_printf("[FIFO RUN] calls=%u outputs=%u max_ns=%u dt_us=%u..%u gaps=%u missing_ticks=%u\r\n",
               (unsigned)p->event[AMP_FIFO].calls, (unsigned)p->fifo_outputs,
               profile_ns(p, AMP_FIFO),
               (unsigned)(p->fifo_min_us == UINT32_MAX ? 0U : p->fifo_min_us),
               (unsigned)p->fifo_max_us, (unsigned)p->fifo_gap_count,
               (unsigned)p->fifo_missing_ticks);
    xil_printf("[ECAT JITTER] abs_us 0-1=%u 2-5=%u 6-10=%u 11-20=%u gt20=%u first_gt10_cycle=%u pair_us=%u/%u\r\n",
               (unsigned)t->jitter_bins[0], (unsigned)t->jitter_bins[1],
               (unsigned)t->jitter_bins[2], (unsigned)t->jitter_bins[3],
               (unsigned)t->jitter_bins[4], (unsigned)t->jitter_first_cycle,
               (unsigned)t->jitter_first_us, (unsigned)t->jitter_next_us);
}

/* Called only by the low-priority 10 s heartbeat. Never wait for CPU1. */
static void report_timing(void)
{
    static AmpTiming previous;
    static uint32_t last_peak, quiet;
    volatile AmpTimingBlock *block = amp_timing();
    uint32_t guard = block->guard;
    if (guard & 1U) {
        report_bridge();
        return;
    }
    amp_barrier();
    AmpTiming t = block->sample;
    amp_barrier();
    if (guard != block->guard || t.version != AMP_TIMING_ABI ||
        t.session != amp_shared()->cpu[0].session) {
        report_bridge();
        return;
    }
    if (t.sm_fault_op) {
        if (!previous.sm_fault_op || previous.session != t.session) {
            xil_printf("[ECAT SM FAULT] op=%s ch=%u raw=0x%x us=%u polls=%u cycles=%u restart required\r\n",
                       t.sm_fault_op == CPU1_SM_ENABLE ? "enable" :
                       t.sm_fault_op == CPU1_SM_DISABLE ? "disable" : "SM_COUNT",
                       (unsigned)t.sm_fault_channel, (unsigned)t.sm_fault_readback,
                       (unsigned)t.sm_fault_us, (unsigned)t.sm_fault_polls, (unsigned)t.cycles);
            previous = t;
        }
        return;
    }
    if (previous.sm_fault_op) previous = (AmpTiming){0};
    report_fifo_once();

    uint32_t peak = g_bridge_fail_peak;
    static uint32_t last_cycles;
    static int stalled;
    int stopped = previous.version && last_cycles == t.cycles;
    last_cycles = t.cycles;
    int changed = t.overruns != previous.overruns ||
                  stopped != stalled || t.cycles < previous.cycles ||
                  t.profile.fifo_missing_ticks != previous.profile.fifo_missing_ticks ||
                  t.profile.fifo_gap_count != previous.profile.fifo_gap_count ||
                  t.recover_cycle != previous.recover_cycle ||
                  t.short_periods != previous.short_periods ||
                  t.long_periods != previous.long_periods ||
                  t.command_seen != previous.command_seen ||
                  t.command_stale != previous.command_stale ||
                  (peak >= 100U && peak != last_peak);
    stalled = stopped;
    if (previous.version && !changed && ++quiet < 6U) return;
    quiet = 0U;
    if (!CPU0_ECAT_VERBOSE) {
        xil_printf("[ECAT] cycles=%u pdo=%u period_us=%u..%u max_us=%u over=%u stale=%u fifo_out=%u gaps=%u missing=%u bridge_peak=%u%s\r\n",
                   (unsigned)t.cycles, (unsigned)t.pdo_maps,
                   (unsigned)(t.run_min_period_us == UINT32_MAX ? 0U : t.run_min_period_us),
                   (unsigned)t.run_max_period_us, (unsigned)t.run_max_us,
                   (unsigned)t.overruns, (unsigned)t.command_stale,
                   (unsigned)t.profile.fifo_outputs, (unsigned)t.profile.fifo_gap_count,
                   (unsigned)t.profile.fifo_missing_ticks, (unsigned)peak,
                   stopped ? " NO CYCLE PROGRESS" : "");
        previous = t;
        last_peak = peak;
        return;
    }
    if (!previous.version || t.command_seen != previous.command_seen ||
        t.cycles < previous.cycles) {
        xil_printf("[ECAT BOOT] n=%u first_us=%u exec_max_us=%u period_us=%u..%u\r\n",
                   (unsigned)AMP_BOOT_CYCLES, (unsigned)t.first_period_us,
                   (unsigned)t.boot_max_us, (unsigned)t.boot_min_period_us,
                   (unsigned)t.boot_max_period_us);
    }
    if (!previous.version || t.cycles < previous.cycles ||
        t.sm_enable_calls != previous.sm_enable_calls ||
        t.sm_disable_calls != previous.sm_disable_calls) {
        xil_printf("[ECAT SM] enable=%u max_us=%u ch=%u max_polls=%u disable=%u max_us=%u ch=%u max_polls=%u\r\n",
                   (unsigned)t.sm_enable_calls, (unsigned)t.sm_enable_us,
                   (unsigned)t.sm_enable_channel, (unsigned)t.sm_enable_polls,
                   (unsigned)t.sm_disable_calls, (unsigned)t.sm_disable_us,
                   (unsigned)t.sm_disable_channel, (unsigned)t.sm_disable_polls);
    }
    report_control_profile(&t);
    previous = t;
    last_peak = peak;
    report_bridge();
    xil_printf("[AMP CMD] first_seq=%u max_gap_us=%u gap_cycles=%u run_stale=%u run_gap_us=%u\r\n",
               (unsigned)t.first_cmd_seq, (unsigned)t.max_gap_us, (unsigned)t.gap_cycles,
               (unsigned)t.run_stale, (unsigned)t.run_gap_us);
    if (t.stale_cycle)
        xil_printf("[AMP STALE] cycle=%u phase=%u last_seq=%u recover_cycle=%u recover_seq=%u\r\n",
                   (unsigned)t.stale_cycle, (unsigned)t.stale_phase, (unsigned)t.stale_seq,
                   (unsigned)t.recover_cycle, (unsigned)t.recover_seq);
    xil_printf("[ECAT] cycles=%u exec_us=%u max=%u period_us=%u..%u over=%u fifo_us=%u pdo_maps=%u stale=%u bridge_fail=%u/%u peak=%u\r\n",
               (unsigned)t.cycles, (unsigned)t.last_us, (unsigned)t.max_us,
               (unsigned)t.period_min_us, (unsigned)t.period_max_us,
               (unsigned)t.overruns, (unsigned)t.fifo_dt_us, (unsigned)t.pdo_maps,
               (unsigned)t.command_stale, (unsigned)g_bridge_read_fail,
               (unsigned)g_bridge_reads, (unsigned)peak);
    if (t.run_min_period_us != UINT32_MAX)
        xil_printf("[ECAT RUN] exec_max_us=%u period_us=%u..%u over=%u short=%u long=%u streak_max=%u\r\n",
                   (unsigned)t.run_max_us, (unsigned)t.run_min_period_us,
                   (unsigned)t.run_max_period_us, (unsigned)t.run_overruns,
                   (unsigned)t.short_periods, (unsigned)t.long_periods,
                   (unsigned)t.period_streak_max);
    xil_printf("[ECAT CMD] seen=%u wait_cycles=%u startup_stale=%u post_stale=%u\r\n",
               (unsigned)t.command_seen, (unsigned)t.command_wait_cycles,
               (unsigned)t.startup_stale, (unsigned)t.post_command_stale);
}

static void cpu0_data_bridge_task(void *arg)
{
    (void)arg;
    /* Only this task publishes commands, after EEPROM and DMA are ready. */
    cpu0_publish_command();
    cpu0_bridge_diag.first_publish = cpu0_bridge_diag.last_publish = xTaskGetTickCount();
    for (;;) {
        cpu0_modbus_compat_update();
        cpu0_publish_command();
        bridge_published(&cpu0_bridge_diag, xTaskGetTickCount());
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
#endif

static void heartbeat_task(void *arg)
{
    (void)arg;
    volatile AmpShared *shared = amp_shared();
    TickType_t last = xTaskGetTickCount();
#if AMP_CPU_ID == 0
    shared->cpu[0].heartbeat = 0;
    shared->cpu[0].peer_seen = 0;
    shared->cpu[0].error = 0;
    if (Eeprom_Init() != XST_SUCCESS || cpu0_eeprom_load() != XST_SUCCESS) {
        xil_printf("[EEPROM] CPU0 startup stopped, error=4\r\n");
        g_amp_error = 4U;
        for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); }
    }
    cpu0_ch1_pipeline_init();
    if (cpu0_ch1_rt_dma_init() != 0 || cpu0_ch1_rt_dma_start() != 0) {
        g_amp_error = 5U;
        for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); }
    }
    TaskHandle_t bridge_task = NULL;
    if (!cpu0_start_save_task() ||
        xTaskCreate(cpu0_data_bridge_task, "data_bridge", 1024, NULL,
                    tskIDLE_PRIORITY + 2, &bridge_task) != pdPASS) {
        g_amp_error = 9U;
        vTaskDelete(NULL);
        return;
    }
    lwip_init_task(bridge_task);
    web_ip_cfg_init();
    amp_barrier();
    shared->cpu[0].magic = AMP_MAGIC; /* Scheduler/GIC/tick initialized. */
    if (cpu0_is_qspi_boot()) {
        cpu0_start_cpu1();
    }
#else
    while (shared->cpu[0].magic != AMP_MAGIC) vTaskDelay(pdMS_TO_TICKS(10));
    amp_barrier();
    shared->cpu[1].heartbeat = 0;
    shared->cpu[1].peer_seen = 0;
    shared->cpu[1].error = 0;
    amp_barrier();
    shared->cpu[1].magic = AMP_MAGIC;
    last = xTaskGetTickCount();
#endif
    for (;;) {
        g_local_heartbeat++;
        shared->cpu[AMP_CPU_ID].heartbeat = g_local_heartbeat;
        amp_barrier();
        if (shared->cpu[1-AMP_CPU_ID].magic == AMP_MAGIC) {
            amp_barrier();
            g_peer_heartbeat = shared->cpu[1-AMP_CPU_ID].heartbeat;
            shared->cpu[AMP_CPU_ID].peer_seen = g_peer_heartbeat;
        }
#if AMP_CPU_ID == 0
        cpu0_trace_drain();
        report_al_changes();
#if CPU0_MB_STARTUP_TRACE
        if (g_local_heartbeat % 10U == 0U) cpu0_mb_startup_report();
#endif
        if ((g_local_heartbeat % 100U) == 0U) {
            if (CPU0_ECAT_VERBOSE)
                xil_printf("[AMP CPU0] heartbeat=%u CPU1=%u\r\n", (unsigned)g_local_heartbeat, (unsigned)g_peer_heartbeat);
            cpu0_spectrum_report_fault();
            cpu0_rt_report_fault();
            report_timing();
            static uint32_t last_fifo_diag_seq;
            uint32_t sequence = shared->cpu[1].fifo_diag_seq;
            if (sequence == 0U) {
                last_fifo_diag_seq = 0U;
            } else if (shared->cpu[1].magic == AMP_MAGIC &&
                !(sequence & 1U) && sequence != last_fifo_diag_seq) {
                amp_barrier();
                uint32_t kind = shared->cpu[1].fifo_diag_kind;
                uint32_t pulses = shared->cpu[1].fifo_diag_pulses;
                uint32_t dt_us = shared->cpu[1].fifo_diag_dt_us;
                amp_barrier();
                if (sequence == shared->cpu[1].fifo_diag_seq) {
                    xil_printf("[FIFO] rejected=%u last=%s pulses=%d dt_us=%u\r\n",
                               (unsigned)(sequence / 2U),
                               kind == 1U ? "pulse-limit" : "distance-limit",
                               (int32_t)pulses, (unsigned)dt_us);
                    last_fifo_diag_seq = sequence;
                }
            }
        }
#endif
        vTaskDelayUntil(&last, pdMS_TO_TICKS(100));
    }
}
int main(void)
{
    amp_map_shared();
#if AMP_CPU_ID == 0
    /* Discard retained commands on both debugger and flash starts. */
    *cpu1_command_guard() = 1U;
    amp_barrier();
    volatile AmpSlot *local = &amp_shared()->cpu[0];
    uint32_t session = amp_next_publish_seq(local->session);
    if (session == amp_shared()->cpu[1].session) session = amp_next_publish_seq(session);
    local->net_phase = AMP_NET_BEFORE;
    local->exchange_ready = 0U;
    local->session = session;
    amp_barrier();
    if (cpu0_is_qspi_boot()) {
        /* CPU1 is still parked. Discard heartbeat state left by a prior boot. */
        volatile AmpShared *shared = amp_shared();
        shared->cpu[0].magic = 0U;
        shared->cpu[1].magic = 0U;
        amp_barrier();
    }
#endif
#if AMP_CPU_ID == 1
    (void)TIMER_Init();
#endif
#if AMP_CPU_ID == 0
    if (xTaskCreate(modbus_task, "modbus", 1024, NULL,
                    tskIDLE_PRIORITY + 2, NULL) != pdPASS) {
        g_amp_error = 8U;
        for (;;) { __asm__ volatile("nop"); }
    }
#endif
    if (xTaskCreate(heartbeat_task, "heartbeat", 512, NULL, tskIDLE_PRIORITY+1, NULL) != pdPASS) {
        g_amp_error = 1U;
        for (;;) { __asm__ volatile("nop"); }
    }
#if AMP_CPU_ID == 1
    if (xTaskCreate(cpu1_ecat_task, "ecat1ms", 768, NULL, tskIDLE_PRIORITY+2, NULL) != pdPASS) {
        g_amp_error = 3U;
        for (;;) { __asm__ volatile("nop"); }
    }
#endif
    vTaskStartScheduler();
    g_amp_error = 2U;
    for (;;) { __asm__ volatile("nop"); }
}





