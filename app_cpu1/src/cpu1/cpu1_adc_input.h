#ifndef CPU1_ADC_INPUT_H
#define CPU1_ADC_INPUT_H
#include "xparameters.h"
#include "cpu1_realtime_input.h"
#define CPU1_ADC_CH0_BASE XPAR_AD9248_SAMPLE_0_BASEADDR
#define CPU1_REG_THICK_AVG (CPU1_ADC_CH0_BASE + 0x18U)
#define CPU1_REG_THICK_MAX (CPU1_ADC_CH0_BASE + 0x1CU)
#define CPU1_REG_THICK_MIN (CPU1_ADC_CH0_BASE + 0x14U)
#endif
