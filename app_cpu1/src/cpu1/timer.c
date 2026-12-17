#include "timer.h"
#include "ecatappl.h"
#include "xil_printf.h"
#include "xinterrupt_wrap.h"
#include "xparameters.h"
#include "xttcps.h"
#include "cpu1_fpu_irq.h"
#include "cpu1_profile.h"
#define ECAT_TTC_DEVICE_BASE XPAR_XTTCPS_0_BASEADDR
static XTtcPs EcatTtc;
static void __attribute__((used, noinline)) ecat_ttc_isr(void *callback) {
  const uint32_t start = cpu1_profile_ticks();
  XTtcPs *timer = (XTtcPs *)callback;
  u32 status = XTtcPs_GetInterruptStatus(timer);
  if ((status & XTTCPS_IXR_INTERVAL_MASK) != 0U) {
    XTtcPs_ClearInterruptStatus(timer, XTTCPS_IXR_INTERVAL_MASK);
    ECAT_CheckTimer();
  }
  cpu1_profile_end(AMP_TTC, start);
}
CPU1_FPU_IRQ_ENTRY(cpu1_ttc_fpu_irq, ecat_ttc_isr)
int TIMER_Init(void) {
  XTtcPs_Config *config = XTtcPs_LookupConfig(ECAT_TTC_DEVICE_BASE);
  if (config == NULL)
    return XST_FAILURE;
  if (XTtcPs_CfgInitialize(&EcatTtc, config, config->BaseAddress) !=
      XST_SUCCESS)
    return XST_FAILURE;
  XTtcPs_SetOptions(&EcatTtc,
                    XTTCPS_OPTION_INTERVAL_MODE | XTTCPS_OPTION_WAVE_DISABLE);
  XInterval interval;
  u8 prescaler;
  XTtcPs_CalcIntervalFromFreq(&EcatTtc, 1000U, &interval, &prescaler);
  XTtcPs_SetPrescaler(&EcatTtc, prescaler);
  XTtcPs_SetInterval(&EcatTtc, interval);
  XTtcPs_EnableInterrupts(&EcatTtc, XTTCPS_IXR_INTERVAL_MASK);
  return XSetupInterruptSystem(&EcatTtc, cpu1_ttc_fpu_irq, XPAR_XTTCPS_0_INTERRUPTS,
                               XPAR_XTTCPS_0_INTERRUPT_PARENT,
                               XINTERRUPT_DEFAULT_PRIORITY);
}
void TIMER_Start(void) { XTtcPs_Start(&EcatTtc); }
void TIMER_Stop(void) { XTtcPs_Stop(&EcatTtc); }
void TIMER_EnableInterrupt(void) {
  XTtcPs_EnableInterrupts(&EcatTtc, XTTCPS_IXR_INTERVAL_MASK);
}
void TIMER_DisableInterrupt(void) {
  XTtcPs_DisableInterrupts(&EcatTtc, XTTCPS_IXR_INTERVAL_MASK);
}
uint16_t TIMER_GetCounter(void) {
  return (uint16_t)XTtcPs_GetCounterValue(&EcatTtc);
}
void TIMER_ClearCounter(void) { XTtcPs_ResetCounterValue(&EcatTtc); }
void TIMER_ClearInterruptFlag(void) {
  XTtcPs_ClearInterruptStatus(&EcatTtc, XTTCPS_IXR_INTERVAL_MASK);
}
