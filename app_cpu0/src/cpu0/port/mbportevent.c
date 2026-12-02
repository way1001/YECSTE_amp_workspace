#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "event_groups.h"
#include "mbport.h"

extern BOOL xMBTCPPortHasPendingRequest(void);

/* 事件组句柄 */
static EventGroupHandle_t xModbusEventGroup;
static QueueHandle_t xEventQueue;

/* Modbus 事件位定义 */
#define MB_EVENT_READY     (1 << 0)
#define MB_EVENT_FRAME_RECV (1 << 1)
#define MB_EVENT_EXECUTE   (1 << 2)
#define MB_EVENT_FINISHED  (1 << 3)

BOOL xMBPortEventInit(void)
{
    /* 创建事件组 */
    xModbusEventGroup = xEventGroupCreate();
    if (xModbusEventGroup == NULL) {
        return FALSE;
    }
    
    /* 创建事件队列 */
    xEventQueue = xQueueCreate(10, sizeof(eMBEventType));
    if (xEventQueue == NULL) {
        vEventGroupDelete(xModbusEventGroup);
        return FALSE;
    }
    
    return TRUE;
}

BOOL xMBPortEventPost(eMBEventType eEvent)
{
    BaseType_t xResult;
    eMBEventType eTempEvent = eEvent;
    
    /* 发送事件到队列 */
    xResult = xQueueSend(xEventQueue, &eTempEvent, 0);
    
    return (xResult == pdPASS) ? TRUE : FALSE;
}

BOOL xMBPortEventGet(eMBEventType *eEvent)
{
    BaseType_t xResult;
    
    /* 从队列接收事件 */
    xResult = xQueueReceive(xEventQueue, eEvent, 0);
    if (xResult != pdPASS && xMBTCPPortHasPendingRequest()) {
        *eEvent = EV_FRAME_RECEIVED;
        return TRUE;
    }
    
    return (xResult == pdPASS) ? TRUE : FALSE;
}