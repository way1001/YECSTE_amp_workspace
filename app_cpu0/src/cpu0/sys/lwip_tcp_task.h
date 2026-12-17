#ifndef __LWIP_TCP_TASK_H__
#define __LWIP_TCP_TASK_H__

#include "FreeRTOS.h"
#include "task.h"

void lwip_init_task(TaskHandle_t bridge_task);
void vTCPServerTask(void *pv);      /* TCP 任务入口 */
void vADCTcpServerTask(void *pvParameters);

#endif
