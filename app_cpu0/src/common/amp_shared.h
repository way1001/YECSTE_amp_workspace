#ifndef AMP_SHARED_H
#define AMP_SHARED_H
#include "xil_mmu.h"
#include <stdint.h>
#define AMP_SHARED_BASE 0x3F000000U
#define AMP_MAGIC 0x59454331U
/* Each cache line has one writer; the whole 1 MiB section is noncacheable. */
typedef struct {
  volatile uint32_t magic, heartbeat, peer_seen, error;
  volatile uint32_t ecat_init, ecat_cycles, ecat_last_us, ecat_max_us,
      ecat_stage;
  volatile uint32_t fifo_diag_seq, fifo_diag_kind, fifo_diag_pulses, fifo_diag_dt_us;
  uint32_t reserved[3];
} AmpSlot;
typedef struct {
  AmpSlot cpu[2];
} AmpShared;
_Static_assert(sizeof(AmpSlot) == 64, "slot ABI");
static inline void amp_barrier(void) {
  __asm__ volatile("dmb sy" ::: "memory");
}
static inline volatile AmpShared *amp_shared(void) {
  return (volatile AmpShared *)(uintptr_t)AMP_SHARED_BASE;
}
static inline void amp_map_shared(void) {
  Xil_SetTlbAttributes(AMP_SHARED_BASE, NORM_NONCACHE);
  amp_barrier();
}
#endif
