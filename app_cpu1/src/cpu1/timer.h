/*
 * timer.h
 *
 *  Created on: 2023/8/17
 *      Author: DENG1
 */

#ifndef SRC_TIMER_H_
#define SRC_TIMER_H_

#include "xplatform_info.h"

void TIMER_Test(void);
int TIMER_Init(void);

void TIMER_Start(void);
void TIMER_Stop(void);

void TIMER_EnableInterrupt(void);
void TIMER_DisableInterrupt(void);

uint16_t TIMER_GetCounter(void);
void TIMER_ClearCounter(void);

void TIMER_ClearInterruptFlag(void);

#endif /* SRC_TIMER_H_ */
