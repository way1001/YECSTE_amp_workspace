/* ----------------------- System includes ----------------------------------*/
#include "stdlib.h"
#include "string.h"
#include "stddef.h"
#include "stdint.h"
#include "xil_printf.h"

#ifndef MBTCP_VERBOSE_LOG
#define MBTCP_VERBOSE_LOG 0
#endif
#define MBTCP_TRACE(...) do { if (MBTCP_VERBOSE_LOG) xil_printf(__VA_ARGS__); } while (0)

/* ----------------------- Platform includes --------------------------------*/
#include "port.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cpu0_storage_trace.h"

/* ----------------------- lwIP includes ------------------------------------*/
#include "lwip/tcp.h"
#include "lwip/tcpip.h"
#include "lwip/ip_addr.h"
#include "lwip/err.h"
#include "lwip/pbuf.h"
#include "lwip/tcpbase.h"

/* ----------------------- Modbus includes ----------------------------------*/
#include "mb.h"
#include "mbport.h"
#include "mbtcp.h"
#include "user_mb_app.h"

/* ----------------------- 外部变量声明（根据实际项目调整） ------------------*/
// 示例外部变量，需确保实际项目中存在或删除
extern volatile USHORT g_usLastEEPROMIndex;
#define S_REG_HOLDING_EEPROM_NREGS 100  // 示例定义，需与实际项目一致
extern USHORT usSRegHoldEEPROMBuf[S_REG_HOLDING_EEPROM_NREGS];

/* ----------------------- Memory Pool Configuration (Critical) -------------*/
#define MB_POOL_BLOCK_NUM  16      // 缓冲区数量
#define MB_POOL_BLOCK_SIZE 260     // 缓冲区大小
typedef struct MB_POOL_NODE  // Memory pool node structure
{
    UCHAR ucBuffer[MB_POOL_BLOCK_SIZE];  // Buffer data area
    struct MB_POOL_NODE *pNext;          // Pointer to next node
    UCHAR inUse;
} MB_POOL_NODE;

/* Static memory pool (allocated at compile time, no dynamic heap operations) */
static MB_POOL_NODE xMemPool[MB_POOL_BLOCK_NUM];
static MB_POOL_NODE *pFreeList;  // Free node list header

/* ----------------------- Core Macros (Unified Definition) ------------------*/
#define MB_TCP_PORT                502
#define MB_TCP_MAX_CLIENTS         5
#define MB_TCP_RX_BUFFER_SIZE      MB_POOL_BLOCK_SIZE  // Reuse memory pool block size

#define MB_TCP_TID                 0
#define MB_TCP_PID                 2
#define MB_TCP_LEN                 4
#define MB_TCP_UID                 6
#define MB_TCP_FUNC                7

/* 关键：定义lwIP TCP状态枚举（适配你的版本，避免状态判断错误）*/
typedef enum {
    TCP_STATE_CLOSED = 0,
    TCP_STATE_LISTEN = 1,
    TCP_STATE_SYN_RCVD = 2,
    TCP_STATE_SYN_SENT = 3,
    TCP_STATE_ESTABLISHED = 4,  // 正常连接状态
    TCP_STATE_FIN_WAIT1 = 5,
    TCP_STATE_FIN_WAIT2 = 6,
    TCP_STATE_CLOSE_WAIT = 7,
    TCP_STATE_CLOSING = 8,
    TCP_STATE_LAST_ACK = 9,
    TCP_STATE_TIME_WAIT = 10
} TCP_STATE_ENUM;

// 发送重试配置（WiFi适配：优化重试策略）
#define MB_TCP_SEND_RETRY_CNT    10      // WiFi抖动时保留更长重试窗口
#define MB_TCP_SEND_RETRY_DELAY  100     // 重试间隔100ms
#define MB_TCP_SND_BUF_MIN       64      // 最小可用发送缓冲区阈值

// 超时配置（WiFi适配：缩短超时，快速释放槽位）
#define MB_TCP_CONN_TIMEOUT_MS   30000   // 连接空闲超时30秒
#define MB_TCP_RESPONSE_ACK_TIMEOUT_MS 10000  // WiFi响应ACK容忍10秒
#define MB_TCP_SNDBUF_FULL_TIMEOUT_MS 10000  // 发送缓冲区满容忍10秒

/* ----------------------- Client Structure (完善状态跟踪) --------*/
typedef struct
{
    struct tcp_pcb *tpcb;
    struct pbuf *rx;
    uint16_t rx_offset;
    uint16_t rx_used;
    uint32_t generation;
    USHORT usLength;          // Frame length
    UCHAR *pucMBTCPFrame;     // Pointer to memory pool buffer
    BOOL bConnected;
    BOOL bFrameReady;         // 新请求就绪标志
    BOOL bFrameProcessed;     // 请求已处理标志
    BOOL bResponsePending;    // 响应已发送未ACK标志
    uint32_t pendingAckBytes;     // 已复制到 lwIP 发送队列但尚未收到 ACK 的响应数
    USHORT usTransactionId;   // 事务ID（匹配请求-响应）
    ip_addr_t remote_ip;      // 客户端IP
    USHORT remote_port;       // 客户端端口
    TickType_t xLastActiveTime;  // 最后活动时间戳
    TickType_t xResponseSendTime; // 响应发送时间戳
} xMBTCPClient;

/* ----------------------- Static Variables ---------------------------------*/
static xMBTCPClient xClients[MB_TCP_MAX_CLIENTS];
static struct tcp_pcb *xMasterTpcb = NULL;
static UCHAR active_frame[MB_POOL_BLOCK_SIZE];
static int active_client = -1;
static uint32_t active_generation;
#if CPU0_MB_STARTUP_TRACE
/* Updates run under the lwIP core lock. The CPU0 heartbeat copies counters
 * with scheduling disabled, then prints without holding either lock. */
static struct MbStartup {
    TickType_t start;
    unsigned listening, accepts, closes, rx_bytes, refused, frames, taken;
    unsigned queued, tx_bytes, ack_bytes, output_errors, write_errors;
    unsigned first_accept, first_rx, first_tx, first_ack, tid, fc, port;
} mb_start;
static unsigned mb_next_report, mb_first_stage;

static unsigned mb_elapsed_ms(void)
{
    return (xTaskGetTickCount() - mb_start.start) * portTICK_PERIOD_MS;
}

void cpu0_mb_startup_report(void)
{
    taskENTER_CRITICAL();
    unsigned now = mb_elapsed_ms();
    if (!mb_start.listening || now < mb_next_report || mb_next_report > 120000U) {
        taskEXIT_CRITICAL();
        return;
    }
    mb_next_report = (now / 5000U + 1U) * 5000U;
    struct MbStartup s = mb_start;
    unsigned stage = s.ack_bytes ? 4 : s.queued ? 3 : s.rx_bytes ? 2 : s.accepts ? 1 : 0;
    int first_changed = stage != mb_first_stage;
    mb_first_stage = stage;
    taskEXIT_CRITICAL();
    xil_printf("[MB START] ms=%u open=%u close=%u port=%u rxB=%u busy=%u frames=%u taken=%u queued=%u txB=%u ackB=%u writeErr=%u outErr=%u tid=%u FC%02u\r\n",
               now, s.accepts, s.closes, s.port, s.rx_bytes, s.refused, s.frames,
               s.taken, s.queued, s.tx_bytes, s.ack_bytes, s.write_errors,
               s.output_errors, s.tid, s.fc);
    if (first_changed) {
        xil_printf("[MB FIRST] accept_ms=%u rx_ms=%u tx_ms=%u ack_ms=%u\r\n",
                   s.first_accept, s.first_rx, s.first_tx, s.first_ack);
    }
}
#endif
#if CPU0_MODBUS_TIMING
static TickType_t ready_tick[MB_TCP_MAX_CLIENTS], dispatch_tick;
static Cpu0Trace request_trace;
#endif

/* ----------------------- Functions Declaration ---------------------*/
// 全局函数（供其他文件调用）
void vMBTCPPortPrintStatus(void);
void vMBTCPPortHousekeeping(void);
BOOL xMBTCPPortGetRequest(UCHAR **ppucMBTCPFrame, USHORT *usTCPLength);
BOOL xMBTCPPortSendResponse(const UCHAR *pucMBTCPFrame, USHORT usTCPLength);
static BOOL xMBTCPPortInitLocked(USHORT ucTCPPort);
void vMBTCPPortDisable(void);

// 静态函数（仅当前文件使用）
static void vMBMemPoolInit(void);
static UCHAR *pMBMemPoolAlloc(void);
static void vMBMemPoolFree(UCHAR *pBuf);
static int vMBMemPoolGetFreeCount(void);
static err_t prvMBTCPClientAccept(void *arg, struct tcp_pcb *newpcb, err_t err);
static err_t prvMBTCPClientRecv(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err);
static void prvMBTCPClientErr(void *arg, err_t err);
static void prvMBTCPClientCleanup(int clientIndex);
static err_t prvMBTCPClientSent(void *arg, struct tcp_pcb *tpcb, uint16_t len);
BOOL xMBTCPPortHasPendingRequest(void);

/* ----------------------- Memory Pool Operations Implementation ------------*/
static void vMBMemPoolInit(void)
{
    int i;
    for (i = 0; i < MB_POOL_BLOCK_NUM - 1; i++)
    {
        xMemPool[i].pNext = &xMemPool[i + 1];
        xMemPool[i].inUse = 0;
    }
    xMemPool[MB_POOL_BLOCK_NUM - 1].pNext = NULL;
    xMemPool[MB_POOL_BLOCK_NUM - 1].inUse = 0;
    pFreeList = &xMemPool[0];

    MBTCP_TRACE("MBTCP: Static memory pool initialized - Blocks=%d, BlockSize=%d bytes\n",
              MB_POOL_BLOCK_NUM, MB_POOL_BLOCK_SIZE);
}

static int vMBMemPoolGetFreeCount(void)
{
    int count = 0;
    MB_POOL_NODE *pNode;
    taskENTER_CRITICAL();
    pNode = pFreeList;
    while (pNode != NULL)
    {
        count++;
        pNode = pNode->pNext;
    }
    taskEXIT_CRITICAL();
    return count;
}

static UCHAR *pMBMemPoolAlloc(void)
{
    UCHAR *pBuf = NULL;
    taskENTER_CRITICAL();

    if (pFreeList != NULL)
    {
        MB_POOL_NODE *pNode = pFreeList;
        pFreeList = pNode->pNext;
        pNode->pNext = NULL;
        pNode->inUse = 1;
        pBuf = pNode->ucBuffer;
    }

    taskEXIT_CRITICAL();
    return pBuf;
}

static void vMBMemPoolFree(UCHAR *pBuf)
{
    if (pBuf == NULL)
        return;

    uintptr_t base = (uintptr_t)&xMemPool[0];
    uintptr_t end = (uintptr_t)&xMemPool[MB_POOL_BLOCK_NUM];
    uintptr_t addr = (uintptr_t)pBuf;
    uintptr_t buffer_offset = offsetof(MB_POOL_NODE, ucBuffer);
    if (addr < base + buffer_offset || addr >= end ||
        ((addr - base - buffer_offset) % sizeof(MB_POOL_NODE)) != 0U)
    {
        xil_printf("MBTCP: Invalid free! Address 0x%p\r\n", pBuf);
        return;
    }

    taskENTER_CRITICAL();
    MB_POOL_NODE *pNode = (MB_POOL_NODE *)((ULONG)pBuf - offsetof(MB_POOL_NODE, ucBuffer));
    if (pNode->inUse == 0U)
    {
        taskEXIT_CRITICAL();
        xil_printf("MBTCP: Double free detected! Address 0x%p\r\n", pBuf);
        return;
    }
    pNode->inUse = 0U;
    pNode->pNext = pFreeList;
    pFreeList = pNode;
    taskEXIT_CRITICAL();
}

/* ----------------------- Core Port Functions Implementation ---------------*/
static BOOL xMBTCPPortInitLocked(USHORT ucTCPPort)
{
    err_t xErr;
    int i;

    vMBMemPoolInit();

    // 初始化所有客户端槽位
    for (i = 0; i < MB_TCP_MAX_CLIENTS; i++)
    {
        xClients[i].tpcb = NULL;
        xClients[i].usLength = 0;
        xClients[i].pucMBTCPFrame = NULL;
        xClients[i].bConnected = FALSE;
        xClients[i].bFrameReady = FALSE;
        xClients[i].bFrameProcessed = FALSE;
        xClients[i].bResponsePending = FALSE;
        xClients[i].pendingAckBytes = 0;
        xClients[i].usTransactionId = 0;
        ip_addr_set_any(0, &xClients[i].remote_ip);
        xClients[i].remote_port = 0;
        xClients[i].xLastActiveTime = xTaskGetTickCount();
        xClients[i].xResponseSendTime = 0;
    }

    // 创建TCP控制块
    xMasterTpcb = tcp_new();
    if (xMasterTpcb == NULL)
    {
        xil_printf("MBTCP: Failed to create TCP control block\n");
        return FALSE;
    }

    // 绑定端口
    xErr = tcp_bind(xMasterTpcb, IP_ADDR_ANY, ucTCPPort);
    if (xErr != ERR_OK)
    {
        xil_printf("MBTCP: Failed to bind to port %d, ErrorCode:%d\n", ucTCPPort, xErr);
        tcp_close(xMasterTpcb);
        xMasterTpcb = NULL;
        return FALSE;
    }

    // 开始监听
    xMasterTpcb = tcp_listen(xMasterTpcb);
    if (xMasterTpcb == NULL)
    {
        xil_printf("MBTCP: Failed to listen on port %d\n", ucTCPPort);
        return FALSE;
    }

    // 注册连接接受回调
    tcp_accept(xMasterTpcb, prvMBTCPClientAccept);
#if CPU0_MB_STARTUP_TRACE
    mb_start = (struct MbStartup){.start=xTaskGetTickCount(), .listening=1};
    mb_next_report = mb_first_stage = 0;
#endif
    xil_printf("MBTCP: Server started on port %d (WiFi adapter mode)\n", ucTCPPort);
    return TRUE;
}

BOOL xMBTCPPortInit(USHORT port)
{
    LOCK_TCPIP_CORE();
    BOOL started = xMBTCPPortInitLocked(port);
    UNLOCK_TCPIP_CORE();
    return started;
}

void vMBTCPPortDisable(void)
{
    int i;
    LOCK_TCPIP_CORE();
    xil_printf("MBTCP: Disabling server\n");

    // 清理所有客户端连接（强制清理）
    for (i = 0; i < MB_TCP_MAX_CLIENTS; i++)
    {
        prvMBTCPClientCleanup(i);
    }

    // 关闭监听套接字
    if (xMasterTpcb != NULL)
    {
        tcp_close(xMasterTpcb);
        xMasterTpcb = NULL;
    }
    UNLOCK_TCPIP_CORE();
}

/* ----------------------- TCP Callback Implementations ---------------------*/
// 连接接受回调（新客户端连接时触发）
static err_t prvMBTCPClientAccept(void *arg, struct tcp_pcb *newpcb, err_t err)
{
    int i;
    int xFreeIndex = -1;
    (void)arg;

    if (err != ERR_OK)
    {
        xil_printf("MBTCP: Failed to accept connection, ErrorCode:%d\n", err);
        if (newpcb != NULL)
            tcp_abort(newpcb);
        return ERR_ABRT;
    }

    // 查找空闲槽位（优先复用已超时的槽位）
    for (i = 0; i < MB_TCP_MAX_CLIENTS; i++)
    {
        taskENTER_CRITICAL();
        BOOL bAvailable = !xClients[i].bConnected || 
                          ((xTaskGetTickCount() - xClients[i].xLastActiveTime) > pdMS_TO_TICKS(MB_TCP_CONN_TIMEOUT_MS));
        taskEXIT_CRITICAL();

        if (bAvailable)
        {
            xFreeIndex = i;
            break;
        }
    }

    if (xFreeIndex == -1)
    {
        xil_printf("MBTCP: No free client slots, rejecting connection from %s:%d\n",
                  ip4addr_ntoa(&newpcb->remote_ip), newpcb->remote_port);
        if (newpcb != NULL)
            tcp_abort(newpcb);
        return ERR_ABRT;
    }

    // 强制清理槽位（无论是否有未完成响应）
    prvMBTCPClientCleanup(xFreeIndex);

    // 配置新客户端
    xClients[xFreeIndex].tpcb = newpcb;
    xClients[xFreeIndex].bConnected = TRUE;
    xClients[xFreeIndex].usLength = 0;
    ++xClients[xFreeIndex].generation;
    xClients[xFreeIndex].pucMBTCPFrame = NULL;
    xClients[xFreeIndex].xLastActiveTime = xTaskGetTickCount();

    taskENTER_CRITICAL();
    xClients[xFreeIndex].bFrameReady = FALSE;
    xClients[xFreeIndex].bFrameProcessed = FALSE;
    xClients[xFreeIndex].bResponsePending = FALSE;
    xClients[xFreeIndex].pendingAckBytes = 0;
    taskEXIT_CRITICAL();

    xClients[xFreeIndex].usTransactionId = 0;
    ip_addr_copy(xClients[xFreeIndex].remote_ip, newpcb->remote_ip);
    xClients[xFreeIndex].remote_port = newpcb->remote_port;
#if CPU0_MB_STARTUP_TRACE
    if (!mb_start.accepts++) mb_start.first_accept = mb_elapsed_ms();
    mb_start.port = newpcb->remote_port;
#endif

    // 注册TCP回调函数
    tcp_arg(newpcb, (void *)(uintptr_t)xFreeIndex);
    tcp_recv(newpcb, prvMBTCPClientRecv);
    tcp_err(newpcb, prvMBTCPClientErr);
    tcp_sent(newpcb, prvMBTCPClientSent);

    // WiFi适配：增强Keepalive（快速检测死连接）
    tcp_keepalive(newpcb, 1, 5, 3);  // 5秒探测间隔，3次重试

    MBTCP_TRACE("MBTCP: Client %d connected, Address:%s:%d (TCPState=ESTABLISHED)\n",
              xFreeIndex, ip4addr_ntoa(&newpcb->remote_ip), newpcb->remote_port);
    return ERR_OK;
}

// 数据接收回调（WiFi适配：允许同一客户端覆盖未ACK响应）
/* Called with the lwIP core lock held, including from receive callbacks. */
static void prvMBTCPAssembleRequest(int index)
{
    xMBTCPClient *client = &xClients[index];
    if (client->rx == NULL || client->bFrameReady)
        return;
    if (client->pucMBTCPFrame == NULL) {
        client->pucMBTCPFrame = pMBMemPoolAlloc();
        if (client->pucMBTCPFrame == NULL)
            return;
    }

    UCHAR *frame = client->pucMBTCPFrame;
    struct pbuf *rx = client->rx;
    while (client->rx_offset < rx->tot_len && !client->bFrameReady) {
        uint16_t length = 6U;
        if (client->rx_used >= 6U) {
            uint16_t payload = ((uint16_t)frame[MB_TCP_LEN] << 8) | frame[MB_TCP_LEN + 1];
            if (frame[2] != 0U || frame[3] != 0U ||
                payload < 2U || payload > MB_POOL_BLOCK_SIZE - 6U) {
                xil_printf("MBTCP: invalid MBAP header from client %d\r\n", index);
                prvMBTCPClientCleanup(index);
                return;
            }
            length += payload;
        }
        uint16_t count = LWIP_MIN(length - client->rx_used,
                                  rx->tot_len - client->rx_offset);
        if (count != 0U) {
            pbuf_copy_partial(rx, frame + client->rx_used, count, client->rx_offset);
            client->rx_used += count;
            client->rx_offset += count;
            tcp_recved(client->tpcb, count);
        }
        if (length > 6U && client->rx_used == length) {
            client->usLength = length;
            client->usTransactionId = ((USHORT)frame[0] << 8) | frame[1];
            client->rx_used = 0;
            client->bFrameProcessed = FALSE;
#if CPU0_MODBUS_TIMING
            ready_tick[index] = xTaskGetTickCount();
#endif
#if CPU0_MB_STARTUP_TRACE
            ++mb_start.frames;
            mb_start.tid = client->usTransactionId;
            mb_start.fc = frame[MB_TCP_FUNC];
#endif
            client->bFrameReady = TRUE;
        }
    }
    if (client->rx_offset == rx->tot_len) {
        pbuf_free(rx);
        client->rx = NULL;
        client->rx_offset = 0;
    }
}

static err_t prvMBTCPClientRecv(void *arg, struct tcp_pcb *tpcb, struct pbuf *p, err_t err)
{
    int index = (int)(uintptr_t)arg;
    xMBTCPClient *client = &xClients[index];
    if (p == NULL) {
        prvMBTCPClientCleanup(index);
        return ERR_ABRT;
    }
    if (err != ERR_OK || client->tpcb != tpcb || client->rx != NULL) {
#if CPU0_MB_STARTUP_TRACE
        ++mb_start.refused;
#endif
        return ERR_MEM;
    }

#if CPU0_MB_STARTUP_TRACE
    if (!mb_start.rx_bytes) mb_start.first_rx = mb_elapsed_ms();
    mb_start.rx_bytes += p->tot_len;
#endif
    client->rx = p;
    client->rx_offset = 0;
    client->xLastActiveTime = xTaskGetTickCount();
    prvMBTCPAssembleRequest(index);
    if (client->tpcb == NULL)
        return ERR_ABRT;
    return ERR_OK;
}

// 错误回调
static void prvMBTCPClientErr(void *arg, err_t err)
{
    int xClientIndex = (int)(uintptr_t)arg;
    if (err != ERR_OK && err != ERR_CLSD)
    {
        xil_printf("MBTCP: Client %d error (Err:%d), cleanup\n", xClientIndex, err);
    }

    /* lwIP frees the PCB before invoking the error callback. */
    xClients[xClientIndex].tpcb = NULL;
    prvMBTCPClientCleanup(xClientIndex);
}

// 发送完成回调
static err_t prvMBTCPClientSent(void *arg, struct tcp_pcb *tpcb, uint16_t len)
{
    int xClientIndex = (int)(uintptr_t)arg;
    taskENTER_CRITICAL();
    if (xClients[xClientIndex].bResponsePending)
    {
#if CPU0_MB_STARTUP_TRACE
        if (!mb_start.ack_bytes) mb_start.first_ack = mb_elapsed_ms();
        mb_start.ack_bytes += len;
#endif
        xClients[xClientIndex].pendingAckBytes =
            len < xClients[xClientIndex].pendingAckBytes
                ? xClients[xClientIndex].pendingAckBytes - len : 0U;
        xClients[xClientIndex].xResponseSendTime = xTaskGetTickCount();
        MBTCP_TRACE("MBTCP: Client %d response ACKed (len=%d, pending=%d)\r\n",
                   xClientIndex, len, xClients[xClientIndex].pendingAckBytes);
        xClients[xClientIndex].bResponsePending =
            xClients[xClientIndex].pendingAckBytes != 0U;
        if (!xClients[xClientIndex].bFrameReady && !xClients[xClientIndex].bResponsePending)
        {
            xClients[xClientIndex].bFrameProcessed = FALSE;
            xClients[xClientIndex].usTransactionId = 0;
            xClients[xClientIndex].usLength = 0;
        }
        xClients[xClientIndex].xLastActiveTime = xTaskGetTickCount();
    }
    taskEXIT_CRITICAL();
    return ERR_OK;
}

// 连接清理函数（新增bForce参数：强制清理，忽略未发送响应）
static void prvMBTCPClientCleanup(int clientIndex)
{
#if CPU0_MB_STARTUP_TRACE
    if (xClients[clientIndex].bConnected) ++mb_start.closes;
#endif
    struct tcp_pcb *tpcb = xClients[clientIndex].tpcb;
    xClients[clientIndex].tpcb = NULL;
    if (tpcb != NULL) {
        tcp_arg(tpcb, NULL);
        tcp_err(tpcb, NULL);
        tcp_abort(tpcb);
    }

    if (xClients[clientIndex].rx != NULL)
        pbuf_free(xClients[clientIndex].rx);
    xClients[clientIndex].rx = NULL;
    xClients[clientIndex].rx_offset = 0;
    xClients[clientIndex].rx_used = 0;

    vMBMemPoolFree(xClients[clientIndex].pucMBTCPFrame);
    taskENTER_CRITICAL();
    xClients[clientIndex].pucMBTCPFrame = NULL;
    xClients[clientIndex].bConnected = FALSE;
    xClients[clientIndex].bFrameReady = FALSE;
    xClients[clientIndex].bFrameProcessed = FALSE;
    xClients[clientIndex].bResponsePending = FALSE;
    xClients[clientIndex].pendingAckBytes = 0;
    xClients[clientIndex].usLength = 0;
    xClients[clientIndex].usTransactionId = 0;
    xClients[clientIndex].xResponseSendTime = 0;
    ip_addr_set_any(0, &xClients[clientIndex].remote_ip);
    xClients[clientIndex].remote_port = 0;
    xClients[clientIndex].xLastActiveTime = xTaskGetTickCount();
    taskEXIT_CRITICAL();
}

/* ----------------------- Modbus Request/Response Handling ------------------*/
// 获取待处理的Modbus请求
BOOL xMBTCPPortGetRequest(UCHAR **ppucMBTCPFrame, USHORT *usTCPLength)
{
    static unsigned next_client;
    LOCK_TCPIP_CORE();
    for (unsigned offset = 0; offset < MB_TCP_MAX_CLIENTS; ++offset) {
        unsigned i = (next_client + offset) % MB_TCP_MAX_CLIENTS;
        xMBTCPClient *client = &xClients[i];
        if (!client->bConnected || client->tpcb == NULL ||
            !client->bFrameReady || client->bFrameProcessed)
            continue;
        memcpy(active_frame, client->pucMBTCPFrame, client->usLength);
        *ppucMBTCPFrame = active_frame;
        *usTCPLength = client->usLength;
        next_client = (i + 1U) % MB_TCP_MAX_CLIENTS;
        active_client = (int)i;
        active_generation = client->generation;
#if CPU0_MODBUS_TIMING
        dispatch_tick = xTaskGetTickCount();
        request_trace = (Cpu0Trace){
            .wait_ms = (dispatch_tick - ready_tick[i]) * portTICK_PERIOD_MS,
            .seq = client->usTransactionId, .fc = active_frame[MB_TCP_FUNC]
        };
        if (client->usLength >= 12) {
            request_trace.index = ((unsigned)active_frame[8] << 8) | active_frame[9];
            request_trace.count = ((unsigned)active_frame[10] << 8) | active_frame[11];
        }
#endif
        client->bFrameProcessed = TRUE;
#if CPU0_MB_STARTUP_TRACE
        ++mb_start.taken;
#endif
        UNLOCK_TCPIP_CORE();
        return TRUE;
    }
    UNLOCK_TCPIP_CORE();
    return FALSE;
}

// 发送Modbus响应（优化发送逻辑，解决缓冲区堆积问题）
static BOOL send_response(const UCHAR *pucMBTCPFrame, USHORT usTCPLength)
{
    int index = active_client;
    active_client = -1;
    if (index < 0 || usTCPLength < MB_TCP_FUNC + 1)
        return FALSE;

    for (int attempt = 0; attempt < MB_TCP_SEND_RETRY_CNT; ++attempt) {
        LOCK_TCPIP_CORE();
        xMBTCPClient *client = &xClients[index];
        struct tcp_pcb *tpcb = client->tpcb;
        if (tpcb == NULL || client->generation != active_generation) {
            UNLOCK_TCPIP_CORE();
            return FALSE;
        }
        err_t result = tcp_write(tpcb, pucMBTCPFrame, usTCPLength, TCP_WRITE_FLAG_COPY);
        if (result == ERR_OK) {
            if (client->pendingAckBytes == 0U)
                client->xResponseSendTime = xTaskGetTickCount();
            client->pendingAckBytes += usTCPLength;
            client->bResponsePending = TRUE;
            client->bFrameReady = FALSE;
            client->bFrameProcessed = FALSE;
            client->xLastActiveTime = xTaskGetTickCount();
#if CPU0_MB_STARTUP_TRACE
            if (!mb_start.queued++) mb_start.first_tx = mb_elapsed_ms();
            mb_start.tx_bytes += usTCPLength;
            if (tcp_output(tpcb) != ERR_OK) ++mb_start.output_errors;
#else
            tcp_output(tpcb);
#endif
            prvMBTCPAssembleRequest(index);
            UNLOCK_TCPIP_CORE();
            return TRUE;
        }
#if CPU0_MB_STARTUP_TRACE
        ++mb_start.write_errors;
#endif
        UNLOCK_TCPIP_CORE();
        if (result != ERR_MEM)
            break;
        vTaskDelay(pdMS_TO_TICKS(MB_TCP_SEND_RETRY_DELAY));
    }

    LOCK_TCPIP_CORE();
    if (xClients[index].generation == active_generation && xClients[index].tpcb != NULL) {
        prvMBTCPClientCleanup(index);
    }
    UNLOCK_TCPIP_CORE();
    return FALSE;
}

BOOL xMBTCPPortSendResponse(const UCHAR *frame, USHORT length)
{
    BOOL sent = send_response(frame, length);
#if CPU0_MODBUS_TIMING
    /* One eMBPoll task dispatches and responds. Capture fields before the
       protocol handler overwrites the original request with its response. */
    request_trace.ms = (xTaskGetTickCount() - dispatch_tick) * portTICK_PERIOD_MS;
    int exception = length > MB_TCP_FUNC && (frame[MB_TCP_FUNC] & 0x80U);
    if (request_trace.fc && (!sent || exception ||
        (CPU0_STORAGE_VERBOSE && (request_trace.fc == 6 || request_trace.fc == 16)) ||
        request_trace.ms + request_trace.wait_ms >= CPU0_MB_SLOW_MS)) {
        request_trace.status = !sent ? "send_failed" : exception ? "exception" : "queued";
        cpu0_trace_push(&request_trace);
    }
#endif
    return sent;
}

/* ----------------------- Status Print & Housekeeping -----------------------*/
// 打印连接状态（增强打印信息）
void vMBTCPPortPrintStatus(void)
{
    int i;
    int connected_count = 0;

    xil_printf("MBTCP Connection Status:\n");
    for (i = 0; i < MB_TCP_MAX_CLIENTS; i++)
    {
        taskENTER_CRITICAL();
        BOOL bConnected = xClients[i].bConnected && xClients[i].tpcb != NULL &&
                          ((TCP_STATE_ENUM)xClients[i].tpcb->state) == TCP_STATE_ESTABLISHED;
        taskEXIT_CRITICAL();

        if (bConnected)
        {
            connected_count++;
            taskENTER_CRITICAL();
            // 打印未发送数据量（tcp_sndqueuelen）和详细状态
            xil_printf("  Client %d: %s:%d, TID=0x%04X, SndBuf=%d, SndQueue=%d, "
                      "frame_ready=%d, processed=%d, pending=%d (ESTABLISHED)\n",
                      i, ip4addr_ntoa(&xClients[i].remote_ip), xClients[i].remote_port,
                      xClients[i].usTransactionId,
                      tcp_sndbuf(xClients[i].tpcb),
                      tcp_sndqueuelen(xClients[i].tpcb), // 未发送数据长度
                      xClients[i].bFrameReady,
                      xClients[i].bFrameProcessed,
                      xClients[i].bResponsePending);
            taskEXIT_CRITICAL();
        }
        else
        {
            xil_printf("  Client %d: Disconnected\n", i);
        }
    }
    xil_printf("Connected Clients: %d/%d\n", connected_count, MB_TCP_MAX_CLIENTS);
}

// 检查是否有待处理请求
BOOL xMBTCPPortHasPendingRequest(void)
{
    BOOL pending = FALSE;
    LOCK_TCPIP_CORE();
    for (int i = 0; i < MB_TCP_MAX_CLIENTS; i++) {
        prvMBTCPAssembleRequest(i);
        if (xClients[i].bConnected && xClients[i].bFrameReady &&
            !xClients[i].bFrameProcessed) {
            pending = TRUE;
            break;
        }
    }
    UNLOCK_TCPIP_CORE();
    return pending;
}

// 定时清理（优化：增加lwIP内核冲刷和缓冲区监控）
void vMBTCPPortHousekeeping(void)
{
    int i;
    static TickType_t xLastCleanupTime = 0;
    TickType_t xCurrentTime = xTaskGetTickCount();
    const TickType_t xConnTimeout = pdMS_TO_TICKS(MB_TCP_CONN_TIMEOUT_MS);  // 10秒
    const TickType_t xResponseAckTimeout = pdMS_TO_TICKS(MB_TCP_RESPONSE_ACK_TIMEOUT_MS);  // 3秒
    const TickType_t xSndBufFullTimeout = pdMS_TO_TICKS(MB_TCP_SNDBUF_FULL_TIMEOUT_MS);  // 2秒

    if ((xCurrentTime - xLastCleanupTime) > pdMS_TO_TICKS(500))  // 每500ms清理一次
    {
        LOCK_TCPIP_CORE();
        xCurrentTime = xTaskGetTickCount();
        /* The lwIP TCP/IP thread already runs TCP timers for every PCB. */
        for (i = 0; i < MB_TCP_MAX_CLIENTS; i++)
        {
            BOOL bConnected = FALSE;
            BOOL bFrameReady = FALSE;
            BOOL bFrameProcessed = FALSE;
            BOOL bResponsePending = FALSE;
            TickType_t xLastActive = 0;
            TickType_t xResponseSendTime = 0;
            struct tcp_pcb *tpcb = NULL;
            TCP_STATE_ENUM ucTcpState = TCP_STATE_CLOSED;
            int sndbuf = 0;

            taskENTER_CRITICAL();
            bConnected = xClients[i].bConnected;
            tpcb = xClients[i].tpcb;
            xLastActive = xClients[i].xLastActiveTime;
            bFrameReady = xClients[i].bFrameReady;
            bFrameProcessed = xClients[i].bFrameProcessed;
            bResponsePending = xClients[i].bResponsePending;
            xResponseSendTime = xClients[i].xResponseSendTime;
            if (tpcb != NULL)
            {
                ucTcpState = (TCP_STATE_ENUM)tpcb->state;
                sndbuf = tcp_sndbuf(tpcb);
            }
            taskEXIT_CRITICAL();

            // 清理条件：满足任一则强制清理
            BOOL bTimeout = bConnected && ((xCurrentTime - xLastActive) > xConnTimeout);
            BOOL bTcpInvalid = bConnected && tpcb != NULL && 
                              (ucTcpState != TCP_STATE_ESTABLISHED && ucTcpState != TCP_STATE_LISTEN);
            BOOL bSndBufFull = bConnected && tpcb != NULL && ucTcpState == TCP_STATE_ESTABLISHED &&
                              sndbuf < MB_TCP_SND_BUF_MIN && ((xCurrentTime - xLastActive) > xSndBufFullTimeout);
            BOOL bResponseAckTimeout = bConnected && tpcb != NULL && ucTcpState == TCP_STATE_ESTABLISHED &&
                                      bResponsePending && ((xCurrentTime - xResponseSendTime) > xResponseAckTimeout);

            if (bTimeout || bTcpInvalid || bSndBufFull || bResponseAckTimeout)
            {
                const char *reason[] = {"Timeout", "TCPInvalid", "SndBufFull", "AckTimeout"};
                int reason_idx = 0;
                if (bTcpInvalid) reason_idx = 1;
                else if (bSndBufFull) reason_idx = 2;
                else if (bResponseAckTimeout) reason_idx = 3;

                xil_printf("MBTCP: Cleanup client %d - Reason:%s, TCPState:%d, SndBuf:%d, Ready:%d, Processed:%d, Pending:%d (Force)\n", 
                          i, reason[reason_idx], ucTcpState, sndbuf, bFrameReady, bFrameProcessed, bResponsePending);
                
                prvMBTCPClientCleanup(i);  // 强制清理，释放槽位
            }
            else if (!bConnected)
            {
                // 未连接：清理残留状态
                taskENTER_CRITICAL();
                if (xClients[i].pucMBTCPFrame != NULL)
                {
                    vMBMemPoolFree(xClients[i].pucMBTCPFrame);
                    xClients[i].pucMBTCPFrame = NULL;
                }
                xClients[i].bFrameReady = FALSE;
                xClients[i].bFrameProcessed = FALSE;
                xClients[i].bResponsePending = FALSE;
                xClients[i].pendingAckBytes = 0;
                xClients[i].usLength = 0;
                xClients[i].usTransactionId = 0;
                xClients[i].xResponseSendTime = 0;
                taskEXIT_CRITICAL();
            }
            else if (bConnected && tpcb != NULL && ucTcpState == TCP_STATE_ESTABLISHED)
            {
                // 新增：如果连接正常但发送缓冲区长期未满，主动触发一次发送
                static TickType_t xLastFlushTime[MB_TCP_MAX_CLIENTS] = {0};
                if (xCurrentTime - xLastFlushTime[i] > pdMS_TO_TICKS(1000)) // 每1秒冲刷一次
                {
                    tcp_output(tpcb);
                    xLastFlushTime[i] = xCurrentTime;
                }
            }
        }

        // 内存池监控
        int free_blocks = vMBMemPoolGetFreeCount();
        static BOOL pool_was_low = FALSE;
        BOOL pool_is_low = free_blocks < 3;
        if (pool_is_low && !pool_was_low)
            xil_printf("MBTCP: Memory pool low (%d/%d blocks free)\r\n",
                       free_blocks, MB_POOL_BLOCK_NUM);
        pool_was_low = pool_is_low;

        UNLOCK_TCPIP_CORE();
        xLastCleanupTime = xCurrentTime;
    }
}
