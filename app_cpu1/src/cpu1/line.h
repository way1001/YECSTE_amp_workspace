/*
 * gpio.h
 */

#ifndef SRC_LINE_H_
#define SRC_LINE_H_

int LINE_Init(void);
void LINE_Test(void);

void ESC_EnableInterrupt(void);
void ESC_DisableInterrupt(void);
void ESC_ClearInterruptFlag(void);
int ESC_CheckInterruptActive(void);

void SYNC0_EnableInterrupt(void);
void SYNC0_DisableInterrupt(void);
void SYNC0_ClearInterruptFlag(void);
int SYNC0_CheckInterruptActive(void);

void SYNC1_EnableInterrupt(void);
void SYNC1_DisableInterrupt(void);
void SYNC1_ClearInterruptFlag(void);
int SYNC1_CheckInterruptActive(void);


#endif /* SRC_LINE_H_ */
