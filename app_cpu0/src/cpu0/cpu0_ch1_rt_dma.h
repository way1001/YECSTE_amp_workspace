#ifndef CPU0_CH1_RT_DMA_H
#define CPU0_CH1_RT_DMA_H
#include <stdint.h>
int cpu0_ch1_rt_dma_init(void);
int cpu0_ch1_rt_dma_start(void);
void cpu0_ch1_rt_dma_service(void);
void cpu0_ch1_spectrum_service(uint32_t primary_speed_milli, uint32_t status_sequence);
#endif
