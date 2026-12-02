#ifndef TIME_UTILS_H
#define TIME_UTILS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void init_us_timer(void);
uint32_t getSystemTime_us(void);
uint32_t getTimeDiff_us(uint32_t last_us);
uint64_t getSystemTimeUs64(void);
void delay_us(uint32_t us);

#ifdef __cplusplus
}
#endif

#endif