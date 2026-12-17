#include "FreeRTOS.h"
#include "task.h"
#include "event_groups.h"

#include "lwip_tcp_task.h"
#include "amp_shared.h"
#include "cpu0_amp_diag.h"
volatile uint32_t cpu0_phy_start, cpu0_phy_end;
#include "lwip/init.h"
#include "lwip/tcp.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/ip_addr.h"
#include "lwip/apps/httpd.h"

#include "netif/xadapter.h"
#include "xil_printf.h"
#include "xparameters.h"
#include "lwip/dhcp.h"
#include <malloc.h>

#include "xemacps.h"

#include "eeprom.h"

#define USE_DHCP_FIRST_TIME     0  
/* 静态 IP 兜底值 */
// #define IP4(a,b,c,d) a,b,c,d
// #define STATIC_IP IP4(192,168,10,10)
// #define STATIC_MASK IP4(255,255,255,0) 
// #define STATIC_GW IP4(192,168,10,1)
#define STATIC_IP_A 192
#define STATIC_IP_B 168  
#define STATIC_IP_C 10
#define STATIC_IP_D 11

#define STATIC_NETMASK_A 255
#define STATIC_NETMASK_B 255
#define STATIC_NETMASK_C 255
#define STATIC_NETMASK_D 0

#define STATIC_GATEWAY_A 192
#define STATIC_GATEWAY_B 168
#define STATIC_GATEWAY_C 10
#define STATIC_GATEWAY_D 1

#define TCP_PORT        503    /* modbus默认端口*/
#define SEND_PERIOD_MS  200
#define THREAD_STACKSIZE 2048   /* 1024 自能用于静态指定IP  TODO */
#define DHCP_TIMEOUT_MS  10000

// 在 lwip_tcp_task.c 顶部添加
#if LWIP_DHCP == 1
extern volatile int dhcp_timoutcntr;
err_t dhcp_start(struct netif *netif);
// 若编译器报 dhcp_fine_tmr 未定义，需添加以下声明
// void dhcp_fine_tmr(void);
// void dhcp_coarse_tmr(void);
#endif
/* ---------- 外部变量 ---------- */
struct netif server_netif;   /* 由 network_thread 使用 */
struct {
    ip_addr_t ip;
    ip_addr_t netmask;
    ip_addr_t gw;
    u8_t      valid;        /* 1 = 已保存有效 IP */
} saved_addr = {0};

extern SemaphoreHandle_t xLWIP_Ready_Sem;
extern EventGroupHandle_t xLWIP_EventGroup;

/* ---------- 内部函数 ---------- */
static void tcp_server_thread(void *arg);
// static err_t tcp_accept_cb(void *arg, struct tcp_pcb *newpcb, err_t err);
// static err_t tcp_recv_cb(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err);
// static void  tcp_err_cb(void *arg, err_t err);
#if 0 /* 单核 ADC TCP 服务待按 CPU0 CH1 pipeline 重新实现。 */
static err_t vADCTcpAcceptCallback(void *arg, struct tcp_pcb *newpcb, err_t err);
static err_t vADCTcpRecvCallback(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err);
static void vSendADCDataToClient(struct tcp_pcb *client_pcb);
static void vADCTcpErrCallback(void *arg, err_t err);

 
/* 保存当前连接（简单单客户端） */
// static struct tcp_pcb *g_client_pcb = NULL;

/* ADC TCP 服务器任务 */
void vADCTcpServerTask(void *pvParameters)
{
    // struct tcp_pcb *pcb;
    // struct tcp_pcb *client_pcb = NULL;
    
    // (void)pvParameters;
    
    // xil_printf("ADC TCP Server Task Started on port 503\r\n");
    
    // /* 创建 TCP 监听 */
    // pcb = tcp_new();
    // if (!pcb) {
    //     xil_printf("ADC TCP: tcp_new failed\r\n");
    //     vTaskDelete(NULL);
    //     return;
    // }
    
    // if (tcp_bind(pcb, IP_ADDR_ANY, 503) != ERR_OK) {
    //     xil_printf("ADC TCP: tcp_bind failed\r\n");
    //     tcp_close(pcb);
    //     vTaskDelete(NULL);
    //     return;
    // }
    
    // pcb = tcp_listen(pcb);
    // if (!pcb) {
    //     xil_printf("ADC TCP: tcp_listen failed\r\n");
    //     vTaskDelete(NULL);
    //     return;
    // }
    
    // tcp_arg(pcb, &client_pcb);
    // tcp_accept(pcb, vADCTcpAcceptCallback);
    
    // xil_printf("ADC TCP Server ready on port 503\r\n");
    
    // /* 主循环 - 周期性发送 ADC 数据 */
    // TickType_t xLastWakeTime = xTaskGetTickCount();
    
    // while (1) {
    //     vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(SEND_PERIOD_MS));
        
    //     /* 发送 ADC 数据到连接的客户端 */
    //     vSendADCDataToClient(client_pcb);
    // }
    struct tcp_pcb *pcb;
    static struct tcp_pcb *client_pcb = NULL;  // 改为静态变量
    
    (void)pvParameters;
    
    xil_printf("ADC TCP Server Task Started on port 503\r\n");
    
    /* 等待网络初始化完成 */
    vTaskDelay(pdMS_TO_TICKS(2000));
    
    /* 创建 TCP 监听 */
    pcb = tcp_new();
    if (!pcb) {
        xil_printf("ADC TCP: tcp_new failed\r\n");
        vTaskDelete(NULL);
        return;
    }
    
    if (tcp_bind(pcb, IP_ADDR_ANY, 503) != ERR_OK) {
        xil_printf("ADC TCP: tcp_bind failed\r\n");
        tcp_close(pcb);
        vTaskDelete(NULL);
        return;
    }
    
    pcb = tcp_listen(pcb);
    if (!pcb) {
        xil_printf("ADC TCP: tcp_listen failed\r\n");
        vTaskDelete(NULL);
        return;
    }
    
    tcp_arg(pcb, &client_pcb);
    tcp_accept(pcb, vADCTcpAcceptCallback);
    
    xil_printf("ADC TCP Server ready on port 503\r\n");
    
    /* 主循环 - 周期性发送 ADC 数据 */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    // uint32_t error_count = 0;
    
    while (1) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(SEND_PERIOD_MS));
        
        /* 发送 ADC 数据到连接的客户端 */
        vSendADCDataToClient(client_pcb);
        
        /* 如果client_pcb为NULL，说明连接已断开 */
        if (client_pcb == NULL) {
            // 连接已断开，等待新连接
            continue;
        }
        
        /* 检查连接状态 */
        if (client_pcb->state != ESTABLISHED) {
            client_pcb = NULL;  // 连接已断开
        }
    }
}

/* ADC TCP 接受连接回调 */
static err_t vADCTcpAcceptCallback(void *arg, struct tcp_pcb *newpcb, err_t err)
{
    struct tcp_pcb **client_pcb = (struct tcp_pcb **)arg;
    
    (void)err;
    
    /* 只支持单客户端，关闭旧连接 */
    if (*client_pcb) {
        tcp_close(*client_pcb);
    }
    
    *client_pcb = newpcb;
    tcp_recv(newpcb, vADCTcpRecvCallback);
    tcp_err(newpcb, vADCTcpErrCallback);
    
    xil_printf("ADC TCP Client connected: %s:%d\r\n", 
               ip4addr_ntoa(&newpcb->remote_ip), newpcb->remote_port);
    
    return ERR_OK;
}

/* ADC TCP 接收回调 */
static err_t vADCTcpRecvCallback(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
    (void)arg;
    
    if (p == NULL) {
        /* 连接关闭 */
        xil_printf("ADC TCP Client disconnected\r\n");
        tcp_close(tpcb);
        return ERR_OK;
    }
    
    if (err != ERR_OK) {
        pbuf_free(p);
        return err;
    }
    
    /* 简单处理接收到的数据（可选） */
    // 可以在这里处理客户端发送的命令
    
    tcp_recved(tpcb, p->tot_len);
    pbuf_free(p);
    
    return ERR_OK;
}

/* ADC TCP 错误回调 */
static void vADCTcpErrCallback(void *arg, err_t err)
{
    struct tcp_pcb **client_pcb = (struct tcp_pcb **)arg;
    
    // (void)err;
    // xil_printf("ADC TCP Connection error, client disconnected\r\n");
    // *client_pcb = NULL;
    xil_printf("ADC TCP Connection error: %d - ", err);
    switch(err) {
        case ERR_ABRT: xil_printf("Aborted\r\n"); break;
        case ERR_RST: xil_printf("Reset\r\n"); break;
        case ERR_CLSD: xil_printf("Closed\r\n"); break;
        case ERR_CONN: xil_printf("Not connected\r\n"); break;
        default: xil_printf("Unknown\r\n"); break;
    }
    
    *client_pcb = NULL;
}
#endif

#if 0 /* 单核 ADC TCP 服务待按 CPU0 CH1 pipeline 重新实现。 */
/* 发送 ADC 数据到客户端 */
static void vSendADCDataToClient(struct tcp_pcb *client_pcb)
{
    if (client_pcb == NULL) {
        return;  /* 没有客户端连接 */
    }

    /* 检查TCP连接状态 */
    if (client_pcb->state != ESTABLISHED) {
        return;  /* 连接未建立 */
    }
    
    /* 检查发送缓冲区是否有足够空间 */
    if (tcp_sndbuf(client_pcb) < 64) {
        return;  /* 发送缓冲区满 */
    }
    
    /* 获取 ADC 数据 */
    if (xSemaphoreTake(xADCSemaphore, 0) != pdPASS) {
        return;  /* ADC 数据不可用 */
    }
    
    // short *ch0, *ch1;
    // xSemaphoreTake(xADCMutex, portMAX_DELAY);
    // ch0 = pADCCH0[!ucADCBufferIdx];
    // ch1 = pADCCH1[!ucADCBufferIdx];
    // xSemaphoreGive(xADCMutex);
    
    // Xil_DCacheInvalidateRange((UINTPTR)ch0, ADC_CAPTURELEN * ADC_BYTE);
    // Xil_DCacheInvalidateRange((UINTPTR)ch1, ADC_CAPTURELEN * ADC_BYTE);
    
    // /* 计算平均值 */
    // int64_t sum0 = 0, sum1 = 0;
    // for (int i = 0; i < ADC_CAPTURELEN; ++i) {
    //     sum0 += ch0[i]; 
    //     sum1 += ch1[i];
    // }
    // int avg0 = (int)(sum0 / ADC_CAPTURELEN);
    // int avg1 = (int)(sum1 / ADC_CAPTURELEN);
    
    // /* 格式化数据 */
    // char txbuf[64];
    // int len = snprintf(txbuf, sizeof(txbuf), "CH0_avg=%d  CH1_avg=%d\r\n", avg0, avg1);
    
    // /* 发送数据 */
    // err_t err = tcp_write(client_pcb, txbuf, len, TCP_WRITE_FLAG_COPY);
    // if (err == ERR_OK) {
    //     tcp_output(client_pcb);
    // } else {
    //     xil_printf("ADC TCP Send error: %d\r\n", err);
    // }
    
    // xSemaphoreGive(xADCSemaphore);
    short *ch0 = NULL, *ch1 = NULL;
    BaseType_t mutex_taken = pdFALSE;
    
    /* 安全地获取ADC数据 */
    if (xSemaphoreTake(xADCMutex, pdMS_TO_TICKS(10)) == pdPASS) {
        mutex_taken = pdTRUE;
        ch0 = pADCCH0[!ucADCBufferIdx];
        // ch1 = pADCCH1[!ucADCBufferIdx];
    }
    
    if (!mutex_taken || !ch0 || !ch1) {
        if (mutex_taken) {
            xSemaphoreGive(xADCMutex);
        }
        xSemaphoreGive(xADCSemaphore);
        return;
    }
    
    Xil_DCacheInvalidateRange((UINTPTR)ch0, ADC_CAPTURELEN * ADC_BYTE);
    Xil_DCacheInvalidateRange((UINTPTR)ch1, ADC_CAPTURELEN * ADC_BYTE);
    
    /* 计算平均值 */
    int64_t sum0 = 0, sum1 = 0;
    for (int i = 0; i < ADC_CAPTURELEN; ++i) {
        sum0 += ch0[i]; 
        sum1 += ch1[i];
    }
    int avg0 = (int)(sum0 / ADC_CAPTURELEN);
    int avg1 = (int)(sum1 / ADC_CAPTURELEN);
    
    xSemaphoreGive(xADCMutex);
    
    /* 格式化数据 */
    char txbuf[64];
    int len = snprintf(txbuf, sizeof(txbuf), "CH0_avg=%d  CH1_avg=%d\r\n", avg0, avg1);
    
    /* 发送数据 - 添加错误处理 */
    err_t err = tcp_write(client_pcb, txbuf, len, TCP_WRITE_FLAG_COPY);
    if (err == ERR_OK) {
        tcp_output(client_pcb);
    } else if (err != ERR_MEM) {
        /* 只打印非内存错误的错误，ERR_MEM是正常情况 */
        xil_printf("ADC TCP Send error: %d - ", err);
        switch(err) {
            case ERR_CONN: xil_printf("Connection reset\r\n"); break;
            case ERR_CLSD: xil_printf("Connection closed\r\n"); break;
            case ERR_ABRT: xil_printf("Connection aborted\r\n"); break;
            case ERR_RST: xil_printf("Connection reset\r\n"); break;
            default: xil_printf("Unknown error\r\n"); break;
        }
        
        /* 发生严重错误，关闭连接 */
        tcp_close(client_pcb);
        client_pcb = NULL;  // 需要在回调函数中设置
    }
    // ERR_MEM 不打印，这是正常情况
    
    xSemaphoreGive(xADCSemaphore);
}
#endif

/* ---------- 入口：被 main() 调用 ---------- */
#define LWIP_INIT_PRIORITY (tskIDLE_PRIORITY + 3U)
#define BRIDGE_PHY_PRIORITY (LWIP_INIT_PRIORITY + 1U)
_Static_assert(BRIDGE_PHY_PRIORITY < configMAX_PRIORITIES, "PHY bridge priority");

void lwip_init_task(TaskHandle_t bridge_task)
{
    if (xLWIP_Ready_Sem == NULL)
        xLWIP_Ready_Sem = xSemaphoreCreateBinary();
    if (xLWIP_EventGroup == NULL)
        xLWIP_EventGroup = xEventGroupCreate();
    // sys_thread_new("lwip_main", tcp_server_thread, NULL,
    //                DEFAULT_THREAD_STACKSIZE, DEFAULT_THREAD_PRIO);
    // printf("C-library heap free: %d bytes\n", mallinfo().fordblks);
    xTaskCreate(tcp_server_thread, "lwip_main", 2048, bridge_task,
                LWIP_INIT_PRIORITY, NULL);
}

/* lwIP 主线程：DHCP → TCP 服务器 */
static void tcp_server_thread(void *arg)
{
    TaskHandle_t bridge_task = (TaskHandle_t)arg;
    ip_addr_t  ipaddr, netmask, gw;
    u8_t mac[6] = {0x00, 0x0a, 0x35, 0x00, 0x01, 0x02};
    BaseType_t use_dhcp = pdFALSE;
    // int linked = 0;

    // /* 先设为 0 以便 DHCP */
    // ip_addr_set_zero(&ipaddr);
    // ip_addr_set_zero(&netmask);
    // ip_addr_set_zero(&gw);

    lwip_init();

    /* 等待 PHY 链接，设置超时 */
    // xil_printf("Waiting for PHY link ...");
    // TickType_t link_wait_start = xTaskGetTickCount();
    
    // do {
    //     linked = emac0_link_up_raw();
    //     if (linked) {
    //         xil_printf(" linked!\r\n");
    //         break;
    //     }
    //     vTaskDelay(pdMS_TO_TICKS(500));
    //     xil_printf(".");
        
    //     /* 超时处理 - 10秒后放弃 */
    //     if ((xTaskGetTickCount() - link_wait_start) > pdMS_TO_TICKS(10000)) {
    //         xil_printf(" timeout! No cable detected.\r\n");
    //         xil_printf("Network initialization failed. Please check Ethernet cable.\r\n");
            
    //         /* 释放信号量，让其他任务知道网络不可用 */
    //         // if (xLWIP_Ready_Sem != NULL) {
    //         //     xSemaphoreGive(xLWIP_Ready_Sem);
    //         // }
            
    //         vTaskDelete(NULL);
    //         return;
    //     }
    // } while (!linked);

    /* 步骤2：从 EEPROM 0x100 加载 IP 配置（首次启动也会执行此步骤） */
    uint8_t ip_buf[12] = {0};  // 存储读取的 12 字节 IP 配置
    memset(ip_buf, 0xFF, 12);  // 初始化缓冲区为全 FF，避免残留脏数据
    int ip_read_ok = EepromReadData(0x100, ip_buf, 12) == XST_SUCCESS;
    if (ip_read_ok) {
    // 解析 EEPROM 中的配置（网络字节序）
    memcpy(&saved_addr.ip.addr, ip_buf, 4);
    memcpy(&saved_addr.netmask.addr, ip_buf + 4, 4);
    memcpy(&saved_addr.gw.addr, ip_buf + 8, 4);
    
    // -------------- 优化：严格判断 IP/子网掩码有效性 --------------
    uint8_t ip_valid = 0;
    uint8_t mask_valid = 0;
    uint8_t gw_valid = 1;  // 网关默认有效（可以是 0.0.0.0 表示无网关）

    // 1. IP 有效性：非全 0（0.0.0.0）且非全 FF（255.255.255.255）
    if (saved_addr.ip.addr != 0x00000000 && saved_addr.ip.addr != 0xFFFFFFFF) {
        ip_valid = 1;
    }

    // 2. 子网掩码有效性：合法的子网掩码格式（参考 RFC 950）
    // 合法掩码特征：连续的 1 后面跟连续的 0（无间断），且非全 0/全 FF
    uint32_t mask = ntohl(saved_addr.netmask.addr);  // 转为主机字节序判断
if (mask != 0x00000000 && mask != 0xFFFFFFFF) {
    // 通用校验：从最高位开始找第一个0，之后所有位必须都是0（无间断的1）
    uint8_t found_zero = 0;  // 标记是否找到第一个0
    for (int i = 31; i >= 0; i--) {  // 从32位最高位（第31位）遍历到最低位（第0位）
        uint32_t bit = (mask >> i) & 0x01;  // 取当前位的值（0或1）
        
        if (bit == 0) {
            found_zero = 1;  // 找到第一个0，后续所有位必须都是0
        } else {
            if (found_zero == 1) {
                // 第一个0之后出现1 → 掩码无效（1和0间断）
                break;
            }
        }
        
        // 遍历到最后一位（第0位）仍未出现「0后有1」→ 掩码有效
        if (i == 0) {
            mask_valid = 1;
        }
    }
}

    // 3. 网关有效性：如果网关非 0，则不能是全 FF
    if (saved_addr.gw.addr != 0x00000000 && saved_addr.gw.addr == 0xFFFFFFFF) {
        gw_valid = 0;
    }

    // -------------- 综合判断：IP + 子网掩码必须有效，网关可选有效 --------------
    if (ip_valid && mask_valid && gw_valid) {
        saved_addr.valid = 1;
        xil_printf("[LWIP] Loaded valid IP from EEPROM 0x100:\n");
        // xil_printf("  IP: %s\n  Mask: %s\n  Gateway: %s\n",
        //            ip4addr_ntoa(&saved_addr.ip),
        //            ip4addr_ntoa(&saved_addr.netmask),
        //            ip4addr_ntoa(&saved_addr.gw));
    } else {
        saved_addr.valid = 0;
        xil_printf("[LWIP] EEPROM 0x100 has invalid IP configuration:\n");
        xil_printf("  IP valid: %s | Mask valid: %s | Gateway valid: %s\n",
                   ip_valid ? "YES" : "NO",
                   mask_valid ? "YES" : "NO",
                   gw_valid ? "YES" : "NO");
        xil_printf("  Raw data: IP(0x%08X) | Mask(0x%08X) | Gateway(0x%08X)\n",
                   ntohl(saved_addr.ip.addr),
                   ntohl(saved_addr.netmask.addr),
                   ntohl(saved_addr.gw.addr));
    }
} else {
    saved_addr.valid = 0;
    xil_printf("[LWIP] Failed to read EEPROM 0x100 (maybe uninitialized)\n");
}
    

    if (saved_addr.valid) {
        ipaddr    = saved_addr.ip;
        netmask   = saved_addr.netmask;
        gw        = saved_addr.gw;
        xil_printf("Using saved IP: %s\r\n", ip4addr_ntoa(&ipaddr));
    }
    /* 3. 第一次且允许 DHCP → 先空着等 DHCP 分配 */
    else if (USE_DHCP_FIRST_TIME) {
        xil_printf("First boot, attempting DHCP...\r\n");
        use_dhcp = pdTRUE;
    }
    /* 4. 第一次且禁止 DHCP → 标记“待会儿写静态”*/
    else {
        // xil_printf("Static IP disabled DHCP, will set 192.168.10.10 later\r\n");
        use_dhcp = pdFALSE;   /* 只标记，不提前写 */
    }

    xil_printf("[LWIP] Starting GEM/PHY setup at 100 Mbps\r\n");
    /* The KSZ9031 BSP polls the global timer in sleep(1). Let only the
       periodic bridge preempt it, without changing QSPI startup ordering. */
    UBaseType_t normal_priority = uxTaskPriorityGet(bridge_task);
    vTaskPrioritySet(bridge_task, BRIDGE_PHY_PRIORITY);
    cpu0_phy_start = xTaskGetTickCount();
    amp_shared()->cpu[0].net_phase = AMP_NET_PHY;
    struct netif *added = xemac_add(&server_netif, &ipaddr, &netmask, &gw,
                                    mac, XPAR_XEMACPS_0_BASEADDR);
    cpu0_phy_end = xTaskGetTickCount();
    amp_shared()->cpu[0].net_phase = added ? AMP_NET_DONE : AMP_NET_FAILED;
    vTaskPrioritySet(bridge_task, normal_priority);
    if (!added) {
        xil_printf("ERROR: xemac_add failed\r\n");
        vTaskDelete(NULL);
        return;
    }
    xil_printf("[LWIP] GEM/PHY setup complete\r\n");
    netif_set_default(&server_netif);
    netif_set_up(&server_netif);
    /* xadapter 已完成 GEM 初始化；明确通知 lwIP 当前链路可用。 */
    netif_set_link_up(&server_netif);

    /* 启动输入线程 */
    sys_thread_new("xemacif_input", (void(*)(void*))xemacif_input_thread,
                   &server_netif, THREAD_STACKSIZE, DEFAULT_THREAD_PRIO);

    // /* 启动 DHCP */
    // dhcp_start(&server_netif);

    // xil_printf("Waiting for DHCP ...");
    // TickType_t xStart = xTaskGetTickCount();
    // while (!netif_ip4_addr(&server_netif)->addr) {
    //     vTaskDelay(pdMS_TO_TICKS(100));
    //     xil_printf(".");
    //     if (xTaskGetTickCount() - xStart > pdMS_TO_TICKS(DHCP_TIMEOUT_MS)) {
    //         xil_printf(" timeout!\r\nFalling back to static IP\r\n");
    //         dhcp_stop(&server_netif);
    //         IP4_ADDR(&ipaddr,  192, 168, 100, 10);
    //         IP4_ADDR(&netmask, 255, 255, 255, 0);
    //         IP4_ADDR(&gw,      192, 168, 100, 1);
    //         netif_set_addr(&server_netif, &ipaddr, &netmask, &gw);
    //         break;
    //     }
    // }
    if (use_dhcp) {
        dhcp_start(&server_netif);
        xil_printf("Waiting for DHCP assignment");
        TickType_t xStart = xTaskGetTickCount();
        while (ip_addr_isany_val(*netif_ip4_addr(&server_netif))) {
            vTaskDelay(pdMS_TO_TICKS(500));
            xil_printf(".");
            if ((xTaskGetTickCount() - xStart) > pdMS_TO_TICKS(DHCP_TIMEOUT_MS)) {
                xil_printf(" timeout! Fall back to static IP\r\n");
                dhcp_stop(&server_netif);
                goto set_static;
            }
        }
        xil_printf("\r\nDHCP successful! ");
    } else {
        /* 8. 禁用 DHCP → 这里才真正写静态 IP */
    set_static:

      if (saved_addr.valid) {
        // 用 EEPROM 中保存的 IP（Web 修改过的）
        // ipaddr    = saved_addr.ip;
        // netmask   = saved_addr.netmask;
        // gw        = saved_addr.gw;
        
        // 关键补全：将 EEPROM 读取的 IP 应用到网络接口
        netif_set_addr(&server_netif, &ipaddr, &netmask, &gw);
        xil_printf("[LWIP] Applied saved IP from EEPROM: %s\n", ip4addr_ntoa(&ipaddr));
      } else {
        // EEPROM 无有效 IP，用宏定义的默认静态 IP
        IP4_ADDR(&ipaddr, STATIC_IP_A, STATIC_IP_B, STATIC_IP_C, STATIC_IP_D);
        IP4_ADDR(&netmask, STATIC_NETMASK_A, STATIC_NETMASK_B, STATIC_NETMASK_C, STATIC_NETMASK_D);
        IP4_ADDR(&gw, STATIC_GATEWAY_A, STATIC_GATEWAY_B, STATIC_GATEWAY_C, STATIC_GATEWAY_D);
        
        // 关键：将默认静态 IP 应用到网络接口
        netif_set_addr(&server_netif, &ipaddr, &netmask, &gw);
        xil_printf("[LWIP] Use default static IP from macro: %s\n", ip4addr_ntoa(&ipaddr));
        
        // 首次使用默认 IP，保存到 EEPROM 0x100（下次启动直接加载）
        saved_addr.ip      = ipaddr;
        saved_addr.netmask = netmask;
        saved_addr.gw      = gw;
        saved_addr.valid   = 1;
        
        uint16_t eeprom_target_addr = 0x100;  // 目标 EEPROM 地址（要写入的地址值）
        uint16_t eeprom_addr_be = htons(eeprom_target_addr);  // 转为大端序（高位在前）
        u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
        memcpy(WriteBuffer, &eeprom_addr_be, 2);
        memcpy(WriteBuffer + 2, &ipaddr.addr, 4);
        memcpy(WriteBuffer + 6, &netmask.addr, 4);
        memcpy(WriteBuffer + 10, &gw.addr, 4);
        if (!ip_read_ok)
            xil_printf("[LWIP] EEPROM read failed, using temporary IP only\n");
        else if (EepromWriteData(WriteBuffer, 14) == XST_SUCCESS)
            xil_printf("[LWIP] Default IP saved to EEPROM 0x100\n");
        else
            xil_printf("[LWIP] Default IP EEPROM write failed\n");
      }
    }

    char ip_text[IP4ADDR_STRLEN_MAX];
    char mask_text[IP4ADDR_STRLEN_MAX];
    char gw_text[IP4ADDR_STRLEN_MAX];
    ip4addr_ntoa_r(netif_ip4_addr(&server_netif), ip_text, sizeof(ip_text));
    ip4addr_ntoa_r(netif_ip4_netmask(&server_netif), mask_text, sizeof(mask_text));
    ip4addr_ntoa_r(netif_ip4_gw(&server_netif), gw_text, sizeof(gw_text));
    xil_printf("\r\nBoard IP: %s netmask: %s gw: %s flags=0x%02X state=%d\r\n",
               ip_text, mask_text, gw_text,
               server_netif.flags, server_netif.state);

    xSemaphoreGive(xLWIP_Ready_Sem);
    if (xLWIP_EventGroup != NULL)
        xEventGroupSetBits(xLWIP_EventGroup, 1U << 0);

    vTaskDelete(NULL);  // 网络初始化完成，删除此任务

    // /* 创建 TCP 监听 */
    // struct tcp_pcb *pcb = tcp_new();
    // if (!pcb) { xil_printf("tcp_new failed\r\n"); vTaskDelete(NULL); return; }
    // if (tcp_bind(pcb, IP_ADDR_ANY, TCP_PORT) != ERR_OK) {
    //     xil_printf("tcp_bind failed\r\n"); vTaskDelete(NULL); return;
    // }
    // pcb = tcp_listen(pcb);
    // if (!pcb) { xil_printf("tcp_listen failed\r\n"); vTaskDelete(NULL); return; }
    // tcp_arg(pcb, NULL);
    // tcp_accept(pcb, tcp_accept_cb);
    // xil_printf("TCP server ready on port %d\r\n", TCP_PORT);

    // /* 周期性发送 ADC 均值 */
    // TickType_t xLast = xTaskGetTickCount();
    // while (1) {
    //     vTaskDelayUntil(&xLast, pdMS_TO_TICKS(SEND_PERIOD_MS));

    //     if (xSemaphoreTake(xADCSemaphore, 0) != pdPASS)
    //         continue;

    //     short *ch0, *ch1;
    //     xSemaphoreTake(xADCMutex, portMAX_DELAY);
    //     ch0 = pADCCH0[!ucADCBufferIdx];
    //     ch1 = pADCCH1[!ucADCBufferIdx];
    //     xSemaphoreGive(xADCMutex);

    //     Xil_DCacheInvalidateRange((UINTPTR)ch0, ADC_CAPTURELEN * ADC_BYTE);
    //     Xil_DCacheInvalidateRange((UINTPTR)ch1, ADC_CAPTURELEN * ADC_BYTE);

    //     int64_t sum0 = 0, sum1 = 0;
    //     for (int i = 0; i < ADC_CAPTURELEN; ++i) {
    //         sum0 += ch0[i]; sum1 += ch1[i];
    //     }
    //     int avg0 = (int)(sum0 / ADC_CAPTURELEN);
    //     int avg1 = (int)(sum1 / ADC_CAPTURELEN);

    //     char txbuf[64];
    //     int len = snprintf(txbuf, sizeof(txbuf), "CH0_avg=%d  CH1_avg=%d\r\n", avg0, avg1);

    //     if (g_client_pcb && tcp_sndbuf(g_client_pcb) >= (u16_t)len) {
    //         tcp_write(g_client_pcb, txbuf, len, TCP_WRITE_FLAG_COPY);
    //         tcp_output(g_client_pcb);
    //     }
    //     xSemaphoreGive(xADCSemaphore);
    // }
}

// /* ---------- 接受连接回调 ---------- */
// static err_t tcp_accept_cb(void *arg, struct tcp_pcb *newpcb, err_t err)
// {
//     (void)arg; (void)err;
//     /* 只支持单客户端，直接覆盖旧连接 */
//     if (g_client_pcb) {
//         tcp_close(g_client_pcb);
//     }
//     g_client_pcb = newpcb;
//     tcp_recv(newpcb, tcp_recv_cb);
//     tcp_err(newpcb, tcp_err_cb);
//     xil_printf("TCP client connected\r\n");
//     return ERR_OK;
// }

// /* ---------- 接收回调（echo 功能） ---------- */
// static err_t tcp_recv_cb(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
// {
//     (void)arg; (void)err;
//     if (p) {
//         tcp_recved(tpcb, p->tot_len);
//         /* echo 回去 */
//         tcp_write(tpcb, p->payload, p->tot_len, TCP_WRITE_FLAG_COPY);
//         tcp_output(tpcb);
//         pbuf_free(p);
//     } else {
//         /* 对方关闭 */
//         tcp_close(tpcb);
//     }
//     return ERR_OK;
// }

// /* ---------- 错误回调 ---------- */
// static void tcp_err_cb(void *arg, err_t err)
// {
//     (void)arg;
//     xil_printf("TCP connection error %d\r\n", err);
//     g_client_pcb = NULL;
// }
