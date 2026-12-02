#include "cpu0_ch1_pipeline.h"
#include <string.h>
static volatile Cpu0Ch1RealtimeSnapshot g_rt;
static Cpu0SpectrumSnapshot g_spectrum;
int cpu0_ch1_pipeline_init(void) {
  g_rt = (Cpu0Ch1RealtimeSnapshot){0};
  memset(&g_spectrum, 0, sizeof(g_spectrum));
  return 0;
}
void cpu0_ch1_pipeline_publish_rt(const Cpu0Ch1RealtimeSnapshot *v) {
  if (v)
    g_rt = *v;
}
void cpu0_ch1_pipeline_publish_spectrum(const Cpu0SpectrumSnapshot *v) {
  if (v)
    g_spectrum = *v;
}
int cpu0_ch1_pipeline_read_rt(Cpu0Ch1RealtimeSnapshot *o) {
  if (!o)
    return 0;
  /* The ISR runs to completion before the CPU0 reader resumes. */
  uint32_t sequence = g_rt.sequence;
  *o = g_rt;
  return o->valid != 0U && sequence == g_rt.sequence;
}
int cpu0_ch1_pipeline_read_spectrum(Cpu0SpectrumSnapshot *o) {
  if (!o)
    return 0;
  *o = g_spectrum;
  return g_spectrum.valid != 0U;
}
