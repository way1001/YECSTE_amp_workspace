#ifndef CPU0_CH1_PIPELINE_H
#define CPU0_CH1_PIPELINE_H
#include <stdint.h>
#define CPU0_SPECTRUM_CHANNELS 55U
#define CPU0_RT_SAMPLES 100U
typedef struct {
  uint32_t sequence;
  uint32_t sample_count;
  int32_t average;
  int32_t minimum;
  int32_t maximum;
  uint32_t valid;
  uint32_t dma_ioc_count;
  uint32_t dma_error_count;
  uint32_t dma_restart_count;
  int16_t samples[CPU0_RT_SAMPLES];
} Cpu0Ch1RealtimeSnapshot;
typedef struct { uint32_t sequence; uint32_t valid; uint32_t data[CPU0_SPECTRUM_CHANNELS]; } Cpu0SpectrumSnapshot;
int cpu0_ch1_pipeline_init(void);
void cpu0_ch1_pipeline_publish_rt(const Cpu0Ch1RealtimeSnapshot *value);
void cpu0_ch1_pipeline_publish_spectrum(const Cpu0SpectrumSnapshot *value);
/* Caller owns a zero-initialized cache. Returns 1 for a new coherent frame,
   0 for unchanged, -1 for an invalid or interrupted read. */
int cpu0_ch1_pipeline_refresh_rt(Cpu0Ch1RealtimeSnapshot *cache);
int cpu0_ch1_pipeline_read_spectrum(Cpu0SpectrumSnapshot *out);
#endif
