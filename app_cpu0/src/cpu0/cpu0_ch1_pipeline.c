#include "cpu0_ch1_pipeline.h"
#include "FreeRTOS.h"
#include "task.h"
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
  if (!v)
    return;
  /* CPU0 task context only. Protect just the finished frame copy. */
  taskENTER_CRITICAL();
  g_spectrum = *v;
  taskEXIT_CRITICAL();
}
int cpu0_ch1_pipeline_refresh_rt(Cpu0Ch1RealtimeSnapshot *cache) {
  if (!cache)
    return -1;
  uint32_t sequence = g_rt.sequence;
  if (cache->valid && cache->sequence == sequence)
    return 0;

  /* A DMA ISR may preempt this copy. Never replace the cache with a torn frame. */
  Cpu0Ch1RealtimeSnapshot frame = g_rt;
  if (sequence != g_rt.sequence || !frame.valid ||
      frame.sample_count == 0U || frame.sample_count > CPU0_RT_SAMPLES)
    return -1;

  int32_t sum = 0;
  frame.minimum = frame.maximum = frame.samples[0];
  for (unsigned i = 0; i < frame.sample_count; ++i) {
    int32_t sample = frame.samples[i];
    sum += sample;
    if (sample < frame.minimum) frame.minimum = sample;
    if (sample > frame.maximum) frame.maximum = sample;
  }
  frame.average = sum / (int32_t)frame.sample_count;
  *cache = frame;
  return 1;
}
int cpu0_ch1_pipeline_read_spectrum(Cpu0SpectrumSnapshot *o) {
  if (!o)
    return 0;
  taskENTER_CRITICAL();
  *o = g_spectrum;
  taskEXIT_CRITICAL();
  return o->valid != 0U;
}
