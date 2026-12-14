#include "cpu0_ch1_rt_dma.h"
#include "cpu0_ch1_pipeline.h"
#include "cpu0_modbus_compat.h"
#include "FreeRTOS.h"
#include "task.h"
#include "xaxidma.h"
#include "xil_cache.h"
#include "xparameters.h"
#include "xstatus.h"
#include "xinterrupt_wrap.h"
#include "sleep.h"
#include "ad9248_sample.h"
#include "modbus/user_mb_app.h"

#define AD9248_SPECTRUM_BASE XPAR_AD9248_SPECTRUM_0_BASEADDR
#define AD9248_SPECTRUM_START 0x00U
#define AD9248_SPECTRUM_FRAME_LEN 0x04U
#define AD9248_SPECTRUM_SAMPLE_DIV 0x08U
#define AD9248_RT_FRAME_LEN 0x0CU
#define AD9248_SPECTRUM_ORIGIN 0x10U
#define SPEC_START_BIT 0x1U
#define SPEC_ABORT_BIT 0x4U

#define RT_DMA_BASE XPAR_AXI_DMA_2_BASEADDR
#define RT_DMA_INTR XPAR_FABRIC_XAXIDMA_2_INTR
#define SPEC_DMA_BASE XPAR_AXI_DMA_1_BASEADDR
#define SPEC_DMA_INTR XPAR_FABRIC_XAXIDMA_1_INTR
#define RT_SAMPLES CPU0_RT_SAMPLES
#define RT_BYTES (RT_SAMPLES * sizeof(int16_t))
#define SPEC_SAMPLES CPU0_SPECTRUM_CHANNELS
#define SPEC_BYTES (SPEC_SAMPLES * sizeof(uint32_t))
#define SPEC_KEY_START 15U
#define SPEC_KEY_END 46U
#define SPEC_SYNC_FRAMES 8U
#define SPEC_SPEED_MIN_RATIO 0.90f
#define SPEC_SPEED_MAX_RATIO 1.10f

static XAxiDma g_dma __attribute__((section(".cpu0_rt_state")));
static XAxiDma g_spec_dma;
/* Cache maintenance rounds to cache lines. Isolate both ping-pong slots. */
#define DMA_BUFFER_ALIGNMENT 64U
#define DMA_BUFFER_BYTES(bytes) (((bytes) + DMA_BUFFER_ALIGNMENT - 1U) & ~(DMA_BUFFER_ALIGNMENT - 1U))
static int16_t g_buf[2][DMA_BUFFER_BYTES(RT_BYTES) / sizeof(int16_t)]
    __attribute__((aligned(DMA_BUFFER_ALIGNMENT)));
static uint32_t g_spec_buf[2][DMA_BUFFER_BYTES(SPEC_BYTES) / sizeof(uint32_t)]
    __attribute__((aligned(DMA_BUFFER_ALIGNMENT)));
static volatile unsigned g_write_index;
static volatile unsigned g_spec_write_index;
static uint32_t g_rt_sequence;
static uint32_t g_spec_sequence;
static volatile unsigned g_spec_ready_index;
static volatile uint8_t g_spec_ready;
static volatile uint8_t g_spec_active;
static volatile uint8_t g_spec_prearmed;
static uint8_t g_spec_stable_count;
static uint8_t g_spec_stable;
static uint8_t g_spec_stability_divider;
static TickType_t g_spec_done_tick;
static TickType_t g_spec_started_at;
static TickType_t g_spec_report_after;
enum { SPEC_NORMAL, SPEC_RESETTING, SPEC_BACKOFF };
enum { SPEC_STOP, SPEC_ERROR, SPEC_TIMEOUT, SPEC_ARM_FAILED, SPEC_RESET_FAILED };
static volatile uint8_t spec_error;
static uint8_t spec_phase, spec_failures;
static TickType_t spec_phase_tick;
static volatile uint32_t spec_fault_count, spec_fault_reason, spec_fault_sr;
static void spectrum_watchdog(void);
static uint32_t g_spec_sync_sum[SPEC_SAMPLES];
static uint16_t g_spec_sync_hist[SPEC_SYNC_FRAMES][SPEC_SAMPLES];
static uint8_t g_spec_sync_index;
static uint8_t g_spec_sync_filled;
static const float g_spec_gain[SPEC_KEY_END - SPEC_KEY_START + 1U] = {
    1.5f, 2.0f, 2.5f, 2.5f, 3.0f, 3.5f, 5.0f, 5.0f,
    5.5f, 5.8f, 5.0f, 4.8f, 4.5f, 4.2f, 4.0f, 4.0f,
    4.0f, 4.0f, 4.0f, 4.0f, 3.0f, 2.0f, 2.0f, 1.8f,
    1.5f, 1.2f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f
};
static volatile uint32_t g_dma_ioc_count;
static volatile uint32_t g_dma_error_count;
static volatile uint32_t g_dma_restart_count;
static volatile uint8_t g_rt_recovery_pending;

static int cpu0_dma_reset(XAxiDma *dma)
{
    XAxiDma_Reset(dma);
    for (unsigned remaining = 100000U; remaining != 0U; --remaining) {
        if (XAxiDma_ResetIsDone(dma))
            return XST_SUCCESS;
    }
    return XST_FAILURE;
}

static void cpu0_ch1_rt_isr(void *callback);

extern volatile u32 g_spectrum_data[];
extern volatile int g_spectrum_ready;

static void cpu0_ch1_spectrum_isr(void *callback)
{
    XAxiDma *dma = (XAxiDma *)callback;
    u32 irq = XAxiDma_IntrGetIrq(dma, XAXIDMA_DEVICE_TO_DMA);
    /* An IOC accompanied by an error must never publish a partial frame. */
    if (irq & XAXIDMA_IRQ_ERROR_MASK) {
        XAxiDma_IntrDisable(dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
        XAxiDma_IntrAckIrq(dma, irq, XAXIDMA_DEVICE_TO_DMA);
        spec_error = 1U;
        return;
    }
    if (irq & XAXIDMA_IRQ_IOC_MASK) {
        unsigned completed = g_spec_write_index;
        XAxiDma_IntrAckIrq(dma, XAXIDMA_IRQ_IOC_MASK, XAXIDMA_DEVICE_TO_DMA);
        if (!g_spec_active) {
            g_spec_prearmed = 0U;
            return;
        }
        Xil_DCacheInvalidateRange((UINTPTR)g_spec_buf[completed], sizeof(g_spec_buf[0]));
        g_spec_ready_index = completed;
        g_spec_ready = 1U;
        g_spec_active = 0U;
    }
}

static void cpu0_spectrum_process_frame(const uint32_t *raw)
{
    uint32_t values[SPEC_SAMPLES];
    unsigned i;
    if (g_spec_sync_filled == SPEC_SYNC_FRAMES) {
        for (i = SPEC_KEY_START; i <= SPEC_KEY_END; ++i)
            g_spec_sync_sum[i] -= g_spec_sync_hist[g_spec_sync_index][i];
    }
    for (i = SPEC_KEY_START; i <= SPEC_KEY_END; ++i) {
        float gain = g_spec_gain[i - SPEC_KEY_START];
        uint32_t value = (uint32_t)((float)((raw[i] >> 8) & 0xFFFFU) * gain + 0.5f);
        if (value > 65535U) value = 65535U;
        g_spec_sync_hist[g_spec_sync_index][i] = (uint16_t)value;
        g_spec_sync_sum[i] += value;
    }
    g_spec_sync_index = (uint8_t)((g_spec_sync_index + 1U) % SPEC_SYNC_FRAMES);
    if (g_spec_sync_filled < SPEC_SYNC_FRAMES) ++g_spec_sync_filled;
    for (i = 0U; i < SPEC_SAMPLES; ++i) {
        uint8_t channel = (uint8_t)(raw[i] & 0xFFU);
        if (i >= SPEC_KEY_START && i <= SPEC_KEY_END)
            values[i] = g_spec_sync_sum[i] / g_spec_sync_filled;
        else
            values[i] = 0U;
        g_spectrum_data[i] = (values[i] << 8) | channel;
    }
    /* 单核谐波补偿，依次处理20..24→25..29、25..29→30..34、30..34→35..39。 */
    {
        const unsigned pairs[][2] = {{20U, 25U}, {25U, 30U}, {30U, 35U}};
        unsigned pair;
        for (pair = 0U; pair < 3U; ++pair) {
            for (i = 0U; i < 5U; ++i) {
                unsigned source = pairs[pair][0] + i;
                unsigned target = pairs[pair][1] + i;
                uint32_t source_value = g_spectrum_data[source] >> 8;
                uint32_t target_value = g_spectrum_data[target] >> 8;
                uint32_t transfer;
                if (target_value < (pair == 2U ? 2U : 10U) || source_value <= target_value * 2U)
                    continue;
                transfer = source_value - target_value * 2U;
                g_spectrum_data[source] = (target_value * 2U << 8) |
                    (g_spectrum_data[source] & 0xFFU);
                target_value += transfer;
                if (target_value > 65535U) target_value = 65535U;
                g_spectrum_data[target] = (target_value << 8) |
                    (g_spectrum_data[target] & 0xFFU);
            }
        }
    }
    /* 单核邻域平滑，保留超过邻域均值2.5倍的单点脉冲。 */
    for (i = SPEC_KEY_START; i <= SPEC_KEY_END; ++i) {
        uint32_t self = g_spectrum_data[i] >> 8;
        uint32_t left = i > SPEC_KEY_START ? g_spectrum_data[i - 1U] >> 8 : self;
        uint32_t right = i < SPEC_KEY_END ? g_spectrum_data[i + 1U] >> 8 : self;
        uint32_t neighbor = (left + right) / 2U;
        uint32_t smooth;
        if (neighbor != 0U && self * 2U > neighbor * 5U) continue;
        smooth = (self * 6U + left * 2U + right * 2U) / 10U;
        if (smooth > 65535U) smooth = 65535U;
        g_spectrum_data[i] = (smooth << 8) | (g_spectrum_data[i] & 0xFFU);
    }
}

static int cpu0_spectrum_start(uint32_t frame_len)
{
    u32 control;
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_FRAME_LEN, frame_len);
    if (!g_spec_prearmed) {
        Xil_DCacheFlushRange((UINTPTR)g_spec_buf[g_spec_write_index], sizeof(g_spec_buf[0]));
        if (g_spec_sequence != 0U) usleep(50U);
        if (XAxiDma_SimpleTransfer(&g_spec_dma, (UINTPTR)g_spec_buf[g_spec_write_index],
                                   SPEC_BYTES, XAXIDMA_DEVICE_TO_DMA) != XST_SUCCESS)
            return 0;
    }
    usleep(50U);
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_ORIGIN, 0U);
    control = AD9248_SAMPLE_mReadReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START);
    g_spec_started_at = xTaskGetTickCount();
    g_spec_report_after = pdMS_TO_TICKS(frame_len / 5U + 5000U);
    if (spec_error) return 0;
    g_spec_active = 1U;
    g_spec_prearmed = 0U;
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START,
                            (control & ~SPEC_ABORT_BIT) | SPEC_START_BIT);
    return 1;
}

static void spectrum_fault(unsigned reason, u32 sr)
{
    if (spec_failures < 3U) ++spec_failures;
    spec_fault_reason = reason;
    spec_fault_sr = sr;
    ++spec_fault_count;
}

/* Heartbeat task only. Keep slow UART output off the data bridge. */
void cpu0_spectrum_report_fault(void)
{
    static uint32_t reported;
    taskENTER_CRITICAL();
    uint32_t count = spec_fault_count, reason = spec_fault_reason, sr = spec_fault_sr;
    taskEXIT_CRITICAL();
    if (reported == count) return;
    reported = count;
    xil_printf("[Spectrum] faults=%u last=%s dma=0x%08x\r\n", (unsigned)count,
               reason == SPEC_ERROR ? "dma-error" : reason == SPEC_TIMEOUT ? "timeout" :
               reason == SPEC_ARM_FAILED ? "arm-failed" : "reset-failed", (unsigned)sr);
}

static void spectrum_enable_irq(void)
{
    XAxiDma_IntrEnable(&g_spec_dma, XAXIDMA_IRQ_IOC_MASK | XAXIDMA_IRQ_ERROR_MASK,
                       XAXIDMA_DEVICE_TO_DMA);
}

static void cpu0_spectrum_abort(unsigned reason)
{
    XAxiDma_IntrDisable(&g_spec_dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
    u32 sr = XAxiDma_ReadReg(SPEC_DMA_BASE, XAXIDMA_RX_OFFSET + XAXIDMA_SR_OFFSET);
    if (spec_error || (sr & (XAXIDMA_IRQ_ERROR_MASK | XAXIDMA_ERR_ALL_MASK)))
        reason = SPEC_ERROR;
    /* IOC can race the deadline or be pending without an interrupt delivery. */
    if (reason == SPEC_TIMEOUT && (!g_spec_active || (sr & XAXIDMA_IRQ_IOC_MASK))) {
        if (g_spec_active) cpu0_ch1_spectrum_isr(&g_spec_dma);
        if (!spec_error) {
            spectrum_enable_irq();
            return;
        }
        reason = SPEC_ERROR;
    }
    if (reason != SPEC_STOP) spectrum_fault(reason, sr);
    spec_error = 0U;
    u32 control = AD9248_SAMPLE_mReadReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START) &
        ~(SPEC_START_BIT | SPEC_ABORT_BIT);
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START,
                            control | SPEC_ABORT_BIT);
    usleep(50U);
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START, control);
    g_spec_ready = 0U;
    g_spec_active = 0U;
    g_spec_prearmed = 0U;
    XAxiDma_Reset(&g_spec_dma);
    spec_phase_tick = xTaskGetTickCount();
    spec_phase = SPEC_RESETTING;
}

/* One reset check per bridge pass, independent of CPU1 and CH1 freshness. */
static void spectrum_watchdog(void)
{
    TickType_t now = xTaskGetTickCount();
    if (spec_phase == SPEC_RESETTING) {
        if (XAxiDma_ResetIsDone(&g_spec_dma)) {
            XAxiDma_IntrAckIrq(&g_spec_dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
            spec_phase_tick = now;
            spec_phase = SPEC_BACKOFF;
        } else if (now - spec_phase_tick >= pdMS_TO_TICKS(100U)) {
            spectrum_fault(SPEC_RESET_FAILED,
                XAxiDma_ReadReg(SPEC_DMA_BASE, XAXIDMA_RX_OFFSET + XAXIDMA_SR_OFFSET));
            spec_phase_tick = now;
            spec_phase = SPEC_BACKOFF;
        }
        return;
    }
    if (spec_phase == SPEC_BACKOFF) {
        unsigned delay_ms = spec_failures == 0U ? 0U : spec_failures == 1U ? 1000U :
                            spec_failures == 2U ? 5000U : 30000U;
        if (now - spec_phase_tick < pdMS_TO_TICKS(delay_ms)) return;
        if (!XAxiDma_ResetIsDone(&g_spec_dma)) {
            XAxiDma_Reset(&g_spec_dma);
            spec_phase_tick = now;
            spec_phase = SPEC_RESETTING;
            return;
        }
        XAxiDma_IntrAckIrq(&g_spec_dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
        spectrum_enable_irq();
        spec_phase = SPEC_NORMAL;
        return;
    }
    if (spec_error) cpu0_spectrum_abort(SPEC_ERROR);
    else if (g_spec_active && now - g_spec_started_at >= g_spec_report_after)
        cpu0_spectrum_abort(SPEC_TIMEOUT);
}

void cpu0_ch1_spectrum_service(uint32_t primary_speed_milli, uint32_t status_sequence)
{
    if (spec_phase != SPEC_NORMAL || spec_error) return;
    const uint16_t fixed_gear = FrontTensFixedGear;
    const uint16_t change_gear = FrontTensChangeGearA;
    const float front_tension_ratio =
        fixed_gear > 0U && fixed_gear < UINT16_MAX &&
        change_gear > 0U && change_gear < UINT16_MAX
            ? (float)fixed_gear / (float)change_gear : 1.0f;
    float speed_m_per_min = ((float)primary_speed_milli / 1000.0f) * front_tension_ratio *
        40.0f * 3.1415926535f * 0.001f;
    float rated_speed = (float)RatedSpeed;
    uint32_t frame_len;
    if (g_spec_ready && rated_speed > 0.0f &&
        speed_m_per_min >= rated_speed * SPEC_SPEED_MIN_RATIO &&
        speed_m_per_min <= rated_speed * SPEC_SPEED_MAX_RATIO) {
        Cpu0SpectrumSnapshot snapshot = {0};
        unsigned i;
        g_spec_ready = 0U;
        cpu0_spectrum_process_frame(g_spec_buf[g_spec_ready_index]);
        if (g_spec_sequence == 0U) xil_printf("[Spectrum] first result published\r\n");
        if (++g_spec_sequence == 0U) g_spec_sequence = 1U;
        snapshot.sequence = g_spec_sequence;
        snapshot.valid = 1U;
        for (i = 0U; i < SPEC_SAMPLES; ++i)
            snapshot.data[i] = g_spectrum_data[i];
        cpu0_ch1_pipeline_publish_spectrum(&snapshot);
        g_spectrum_ready = 1;
        spec_failures = 0U;
        g_spec_done_tick = xTaskGetTickCount();
        RealTimeSpectrumDone = 1U;
        g_spec_write_index ^= 1U;
    }
    if (rated_speed <= 0.0f || speed_m_per_min < rated_speed * SPEC_SPEED_MIN_RATIO ||
        speed_m_per_min > rated_speed * SPEC_SPEED_MAX_RATIO) {
        g_spec_stable_count = 0U;
        g_spec_stable = 0U;
        g_spec_stability_divider = 0U;
        g_spec_ready = 0U;
        if (g_spec_active) {
            if (g_spec_sequence == 0U)
                xil_printf("[Spectrum] capture aborted: speed(x10)=%u rated=%u seq=%u rpm_milli=%u gear=%u/%u\r\n",
                           (unsigned)(speed_m_per_min * 10.0f), (unsigned)RatedSpeed,
                           (unsigned)status_sequence, (unsigned)primary_speed_milli,
                           (unsigned)fixed_gear, (unsigned)change_gear);
            cpu0_spectrum_abort(SPEC_STOP);
        }
        return;
    }
    if (++g_spec_stability_divider < 2U) return;
    g_spec_stability_divider = 0U;
    if (g_spec_stable_count < 50U) ++g_spec_stable_count;
    if (g_spec_stable_count >= 50U) g_spec_stable = 1U;
    if (g_spec_stable && !g_spec_active && !g_spec_ready && !spec_error) {
        float speed_mm_s = speed_m_per_min * 1000.0f / 60.0f;
        frame_len = (uint32_t)(5000.0f * (128000.0f / speed_mm_s));
        if (frame_len < 1000U) frame_len = 1000U;
        if (frame_len > 640000U) frame_len = 640000U;
        if (!cpu0_spectrum_start(frame_len)) {
            cpu0_spectrum_abort(SPEC_ARM_FAILED);
            return;
        }
        if (g_spec_sequence == 0U)
            xil_printf("[Spectrum] capture armed: samples=%u speed(x10)=%u rated=%u seq=%u rpm_milli=%u gear=%u/%u\r\n",
                       (unsigned)frame_len, (unsigned)(speed_m_per_min * 10.0f),
                       (unsigned)RatedSpeed, (unsigned)status_sequence,
                       (unsigned)primary_speed_milli, (unsigned)fixed_gear,
                       (unsigned)change_gear);
    }
}

enum { RT_LISTEN, RT_RESET, RT_RETRY };
static struct {
    TickType_t since;
    uint32_t seen, stalls, failures, last_sr;
    uint8_t phase, attempts;
} rt_watch __attribute__((section(".cpu0_rt_state")));

static void rt_enable_irq(void)
{
    XAxiDma_IntrEnable(&g_dma, XAXIDMA_IRQ_IOC_MASK | XAXIDMA_IRQ_ERROR_MASK,
                       XAXIDMA_DEVICE_TO_DMA);
}

/* Re-read the shared PL control word on each transition. Do not replay
   spectrum START/ABORT strobes or change the sample divider. */
static void rt_set_stream(int enabled)
{
    u32 control = AD9248_SAMPLE_mReadReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START);
    control &= ~(SPEC_START_BIT | SPEC_ABORT_BIT | 0x2U);
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START,
                            enabled ? control | 0x2U : control);
}

static void rt_begin_reset(TickType_t now)
{
    rt_set_stream(0);
    XAxiDma_Reset(&g_dma);
    rt_watch.phase = RT_RESET;
    rt_watch.since = now;
    if (rt_watch.attempts < 3U) ++rt_watch.attempts;
}

void cpu0_ch1_rt_dma_service(int moving)
{
    TickType_t now = xTaskGetTickCount();
    if (RealTimeSpectrumDone &&
        (TickType_t)(now - g_spec_done_tick) >= pdMS_TO_TICKS(2000U))
        RealTimeSpectrumDone = 0U;
    spectrum_watchdog();

    TickType_t age = now - rt_watch.since;
    TickType_t delay = pdMS_TO_TICKS(rt_watch.attempts < 2U ? 1000U :
                                     rt_watch.attempts == 2U ? 5000U : 30000U);
    if (rt_watch.phase == RT_RETRY) {
        if (age >= delay) rt_begin_reset(now);
        return;
    }
    if (rt_watch.phase == RT_RESET) {
        if (XAxiDma_ResetIsDone(&g_dma)) {
            XAxiDma_IntrAckIrq(&g_dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
            Xil_DCacheFlushRange((UINTPTR)g_buf[g_write_index], sizeof(g_buf[0]));
            if (XAxiDma_SimpleTransfer(&g_dma, (UINTPTR)g_buf[g_write_index], RT_BYTES,
                                      XAXIDMA_DEVICE_TO_DMA) == XST_SUCCESS) {
                ++g_dma_restart_count;
                rt_watch.phase = RT_LISTEN;
                rt_watch.since = now;
                rt_watch.seen = g_dma_ioc_count;
                g_rt_recovery_pending = 0U;
                rt_enable_irq();
                rt_set_stream(1);
                return;
            }
        } else if (age < pdMS_TO_TICKS(100U)) return;
        ++rt_watch.failures;
        rt_watch.phase = RT_RETRY;
        rt_watch.since = now;
        return;
    }

    if (!g_rt_recovery_pending) {
        uint32_t count = g_dma_ioc_count;
        if (count != rt_watch.seen || !moving) {
            if (count != rt_watch.seen) rt_watch.attempts = 0U;
            rt_watch.seen = count;
            rt_watch.since = now;
            return;
        }
        if (age < delay) return;
    }

    /* Quiesce DMA2 only. A frame can arrive between the last count check
       and masking the source. Consume pending IOC before declaring a stall. */
    XAxiDma_IntrDisable(&g_dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
    u32 sr = XAxiDma_ReadReg(RT_DMA_BASE, XAXIDMA_RX_OFFSET + XAXIDMA_SR_OFFSET);
    if (!g_rt_recovery_pending && !(sr & (XAXIDMA_IRQ_ERROR_MASK | XAXIDMA_ERR_ALL_MASK))) {
        if (sr & XAXIDMA_IRQ_IOC_MASK) cpu0_ch1_rt_isr(&g_dma);
        if (!g_rt_recovery_pending && rt_watch.seen != g_dma_ioc_count) {
            rt_enable_irq();
            return;
        }
        if (!g_rt_recovery_pending) ++rt_watch.stalls;
    } else if (!g_rt_recovery_pending) {
        ++g_dma_error_count;
    }
    rt_watch.last_sr = sr;
    if (rt_watch.attempts && age < delay) {
        rt_set_stream(0);
        rt_watch.phase = RT_RETRY;
        return;
    }
    rt_begin_reset(now);
}

void cpu0_rt_report_fault(void)
{
    static uint32_t last_errors, last_stalls, last_failures, last_restarts;
    taskENTER_CRITICAL();
    uint32_t errors = g_dma_error_count, stalls = rt_watch.stalls;
    uint32_t failures = rt_watch.failures, restarts = g_dma_restart_count;
    uint32_t sr = rt_watch.last_sr;
    taskEXIT_CRITICAL();
    if (errors == last_errors && stalls == last_stalls &&
        failures == last_failures && restarts == last_restarts) return;
    last_errors = errors;
    last_stalls = stalls;
    last_failures = failures;
    last_restarts = restarts;
    xil_printf("[CH1 RT] stalls=%u errors=%u retries=%u rearmed=%u dma=0x%08x\r\n",
               (unsigned)stalls, (unsigned)errors, (unsigned)failures,
               (unsigned)restarts, (unsigned)sr);
}

static void cpu0_ch1_rt_isr(void *callback)
{
    XAxiDma *dma = (XAxiDma *)callback;
    u32 irq = XAxiDma_IntrGetIrq(dma, XAXIDMA_DEVICE_TO_DMA);
    if (irq & XAXIDMA_IRQ_ERROR_MASK) {
        ++g_dma_error_count;
        XAxiDma_IntrDisable(dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
        XAxiDma_IntrAckIrq(dma, irq, XAXIDMA_DEVICE_TO_DMA);
        g_rt_recovery_pending = 1U;
        return;
    }
    if (irq & XAXIDMA_IRQ_IOC_MASK) {
        ++g_dma_ioc_count;
        Cpu0Ch1RealtimeSnapshot snapshot = {0};
        unsigned completed = g_write_index;
        XAxiDma_IntrAckIrq(dma, XAXIDMA_IRQ_IOC_MASK, XAXIDMA_DEVICE_TO_DMA);
        Xil_DCacheInvalidateRange((UINTPTR)g_buf[completed], sizeof(g_buf[0]));
        snapshot.sample_count = RT_SAMPLES;
        snapshot.valid = 1U;
        snapshot.sequence = ++g_rt_sequence;
        for (unsigned i = 0U; i < RT_SAMPLES; ++i)
            snapshot.samples[i] = g_buf[completed][i];
        snapshot.dma_ioc_count = g_dma_ioc_count;
        snapshot.dma_error_count = g_dma_error_count;
        snapshot.dma_restart_count = g_dma_restart_count;
        cpu0_ch1_pipeline_publish_rt(&snapshot);
        g_write_index ^= 1U;
        Xil_DCacheFlushRange((UINTPTR)g_buf[g_write_index], sizeof(g_buf[0]));
        if (XAxiDma_SimpleTransfer(dma, (UINTPTR)g_buf[g_write_index], RT_BYTES,
                                   XAXIDMA_DEVICE_TO_DMA) != XST_SUCCESS) {
            ++g_dma_error_count;
            XAxiDma_IntrDisable(dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
            g_rt_recovery_pending = 1U;
        }
    }
}

int cpu0_ch1_rt_dma_init(void)
{
    XAxiDma_Config *config = XAxiDma_LookupConfig(RT_DMA_BASE);
    XAxiDma_Config *spec_config = XAxiDma_LookupConfig(SPEC_DMA_BASE);
    if (!config || XAxiDma_CfgInitialize(&g_dma, config) != XST_SUCCESS) return XST_FAILURE;
    if (!spec_config || XAxiDma_CfgInitialize(&g_spec_dma, spec_config) != XST_SUCCESS) return XST_FAILURE;
    if (cpu0_dma_reset(&g_dma) != XST_SUCCESS) return XST_FAILURE;
    if (cpu0_dma_reset(&g_spec_dma) != XST_SUCCESS) return XST_FAILURE;
    if (XSetupInterruptSystem(&g_dma, cpu0_ch1_rt_isr, RT_DMA_INTR,
                              config->IntrParent, XINTERRUPT_DEFAULT_PRIORITY) != XST_SUCCESS)
        return XST_FAILURE;
    if (XSetupInterruptSystem(&g_spec_dma, cpu0_ch1_spectrum_isr, SPEC_DMA_INTR,
                              spec_config->IntrParent, XINTERRUPT_DEFAULT_PRIORITY) != XST_SUCCESS)
        return XST_FAILURE;
    XAxiDma_IntrDisable(&g_dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
    XAxiDma_IntrEnable(&g_dma, (XAXIDMA_IRQ_IOC_MASK | XAXIDMA_IRQ_ERROR_MASK),
                       XAXIDMA_DEVICE_TO_DMA);
    XAxiDma_IntrDisable(&g_spec_dma, XAXIDMA_IRQ_ALL_MASK, XAXIDMA_DEVICE_TO_DMA);
    XAxiDma_IntrEnable(&g_spec_dma, (XAXIDMA_IRQ_IOC_MASK | XAXIDMA_IRQ_ERROR_MASK),
                       XAXIDMA_DEVICE_TO_DMA);
    return XST_SUCCESS;
}

int cpu0_ch1_rt_dma_start(void)
{
    g_write_index = 0U;
    g_spec_write_index = 0U;
    g_rt_sequence = 0U;
    g_spec_sequence = 0U;
    g_dma_ioc_count = 0U;
    g_dma_error_count = 0U;
    g_dma_restart_count = 0U;
    rt_watch.since = xTaskGetTickCount();
    Xil_DCacheFlushRange((UINTPTR)g_buf[0], sizeof(g_buf[0]));
    if (XAxiDma_SimpleTransfer(&g_dma, (UINTPTR)g_buf[0], RT_BYTES,
                               XAXIDMA_DEVICE_TO_DMA) != XST_SUCCESS) return -1;
    /* Match the single-core startup: arm the first spectrum RX before enabling RT. */
    Xil_DCacheFlushRange((UINTPTR)g_spec_buf[0], sizeof(g_spec_buf[0]));
    g_spec_prearmed = 1U;
    if (XAxiDma_SimpleTransfer(&g_spec_dma, (UINTPTR)g_spec_buf[0], SPEC_BYTES,
                               XAXIDMA_DEVICE_TO_DMA) != XST_SUCCESS) {
        g_spec_prearmed = 0U;
        xil_printf("[Spectrum] boot RX pre-arm failed\r\n");
    } else {
        xil_printf("[Spectrum] DMA1 RX pre-armed before RT: bytes=%u\r\n",
                   (unsigned)SPEC_BYTES);
    }
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_RT_FRAME_LEN, RT_SAMPLES);
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_SAMPLE_DIV, 3999U);
    u32 control = AD9248_SAMPLE_mReadReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START);
    AD9248_SAMPLE_mWriteReg(AD9248_SPECTRUM_BASE, AD9248_SPECTRUM_START,
                            (control & ~0x1U) | 0x2U);
    return 0;
}
