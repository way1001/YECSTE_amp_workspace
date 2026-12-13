#include "FreeRTOS.h"
#include "task.h"
#include "xil_printf.h"
#include "xstatus.h"
#include "amp_shared.h"
#if AMP_CPU_ID == 0
#include "cpu0_eeprom_params.h"
#include "eeprom.h"
#include "cpu0_ch1_rt_dma.h"
#include "cpu0_ch1_pipeline.h"
#include "sys/lwip_tcp_task.h"
#include "mb.h"
#include "semphr.h"
#include "http/web_ip_cfg.h"
void cpu0_modbus_compat_init(void);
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
    xil_printf("[Modbus] eMBTCPInit status=%d\r\n", (int)status);
    if (status != MB_ENOERR) {
        g_amp_error = 7U;
        vTaskDelete(NULL);
        return;
    }
    status = eMBEnable();
    xil_printf("[Modbus] eMBEnable status=%d\r\n", (int)status);
    if (status != MB_ENOERR) {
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

static void cpu0_data_bridge_task(void *arg)
{
    (void)arg;
    for (;;) {
        cpu0_modbus_compat_update();
        cpu0_publish_command();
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
        g_amp_error = 4U;
        for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); }
    }
    cpu0_publish_command();
    cpu0_modbus_compat_init();
    cpu0_ch1_pipeline_init();
    if (cpu0_ch1_rt_dma_init() != 0 || cpu0_ch1_rt_dma_start() != 0) {
        g_amp_error = 5U;
        for (;;) { vTaskDelay(pdMS_TO_TICKS(1000)); }
    }
    lwip_init_task();
    web_ip_cfg_init();
    amp_barrier();
    shared->cpu[0].magic = AMP_MAGIC; /* Scheduler/GIC/tick initialized. */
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
        if ((g_local_heartbeat % 10U) == 0U)
            xil_printf("[AMP CPU0] heartbeat=%u CPU1=%u\r\n", (unsigned)g_local_heartbeat, (unsigned)g_peer_heartbeat);
#endif
        vTaskDelayUntil(&last, pdMS_TO_TICKS(100));
    }
}
int main(void)
{
    amp_map_shared();
#if AMP_CPU_ID == 1
    amp_shared()->cpu[1].fifo_diag_seq = 0U;
    (void)TIMER_Init();
#endif
#if AMP_CPU_ID == 0
    if (xTaskCreate(modbus_task, "modbus", 1024, NULL,
                    tskIDLE_PRIORITY + 2, NULL) != pdPASS) {
        g_amp_error = 8U;
        for (;;) { __asm__ volatile("nop"); }
    }
    if (xTaskCreate(cpu0_data_bridge_task, "data_bridge", 1024, NULL,
                    tskIDLE_PRIORITY + 2, NULL) != pdPASS) {
        g_amp_error = 9U;
        for (;;) { __asm__ volatile("nop"); }
    }
#endif
    if (xTaskCreate(heartbeat_task, "heartbeat", 512, NULL, tskIDLE_PRIORITY+1, NULL) != pdPASS) {
        g_amp_error = 1U;
        for (;;) { __asm__ volatile("nop"); }
    }
#if AMP_CPU_ID == 1
    /* EtherCAT MainLoop plus FIFO processing uses more stack after FIFO becomes active. */
    if (xTaskCreate(cpu1_ecat_task, "ecat1ms", 2048, NULL, tskIDLE_PRIORITY+2, NULL) != pdPASS) {
        g_amp_error = 3U;
        for (;;) { __asm__ volatile("nop"); }
    }
#endif
    vTaskStartScheduler();
    g_amp_error = 2U;
    for (;;) { __asm__ volatile("nop"); }
}





