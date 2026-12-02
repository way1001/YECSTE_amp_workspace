#ifndef __LWIP_TCP_TASK_H__
#define __LWIP_TCP_TASK_H__

void lwip_init_task(void);          /* 在 main() 中调用一次 */
void vTCPServerTask(void *pv);      /* TCP 任务入口 */
void vADCTcpServerTask(void *pvParameters);

#endif