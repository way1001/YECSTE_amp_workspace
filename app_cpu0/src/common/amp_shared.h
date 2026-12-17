#ifndef AMP_SHARED_H
#define AMP_SHARED_H
#include "xil_mmu.h"
#include <stdint.h>
#define AMP_SHARED_BASE 0x3F000000U
#define AMP_MAGIC 0x59454331U

/* Published IDs are even; zero means no publication since initialization.
   Do not use for counters whose unsigned differences measure elapsed work. */
static inline uint32_t amp_next_publish_seq(uint32_t current)
{
    uint32_t next = (current & ~1U) + 2U;
    return next != 0U ? next : 2U;
}
/* Independent diagnostics, outside the v9 command/status ranges. */
#define AMP_TIMING_ABI 0x544D0006U
#define AMP_SM_FAULT 0x534D4641U
enum { CPU1_SM_ENABLE = 1, CPU1_SM_DISABLE, CPU1_SM_BAD_COUNT };
enum { AMP_NET_BEFORE, AMP_NET_PHY, AMP_NET_DONE, AMP_NET_FAILED };
#define AMP_BOOT_CYCLES 100U
#define AMP_PERIOD_LOW_US 900U
#define AMP_PERIOD_HIGH_US 1100U
enum { AMP_PDI, AMP_SYNC0, AMP_SYNC1, AMP_TTC, AMP_APPL, AMP_FIFO, AMP_PROFILE_COUNT };
typedef struct {
    uint32_t calls, max_ticks;
} AmpProfileEvent;
typedef struct {
    AmpProfileEvent event[AMP_PROFILE_COUNT];
    uint32_t tick_hz, same_tick, no_fifo, fifo_outputs;
    uint32_t fifo_min_us, fifo_max_us, fifo_gap_count, fifo_missing_ticks;
} AmpControlProfile;
typedef struct {
    uint32_t version, cycles, last_us, max_us;
    uint32_t period_min_us, period_max_us, overruns, fifo_dt_us;
    uint32_t command_stale, pdo_maps;
    uint32_t first_period_us, boot_max_us, boot_min_period_us, boot_max_period_us;
    uint32_t run_max_us, run_min_period_us, run_max_period_us, run_overruns;
    uint32_t short_periods, long_periods, period_streak_max;
    uint32_t command_seen, command_wait_cycles, startup_stale, post_command_stale;
    uint32_t session, first_cmd_seq, max_gap_us, gap_cycles;
    uint32_t stale_cycle, stale_phase, stale_seq, recover_cycle, recover_seq;
    uint32_t run_stale, run_gap_us;
    uint32_t sm_enable_calls, sm_enable_us, sm_enable_channel, sm_enable_polls;
    uint32_t sm_disable_calls, sm_disable_us, sm_disable_channel, sm_disable_polls;
    uint32_t sm_fault_op, sm_fault_channel, sm_fault_readback, sm_fault_us, sm_fault_polls;
    AmpControlProfile profile;
    uint32_t jitter_bins[5]; /* Absolute deviation in us: <=1, <=5, <=10, <=20, >20. */
    uint32_t jitter_first_cycle, jitter_first_us, jitter_next_us;
} AmpTiming;
typedef struct {
    uint32_t guard;
    AmpTiming sample;
} AmpTimingBlock;
_Static_assert(sizeof(AmpTimingBlock) == 312U, "timing ABI");
static inline volatile AmpTimingBlock *amp_timing(void)
{
    return (volatile AmpTimingBlock *)(uintptr_t)(AMP_SHARED_BASE + 0x300U);
}
/* Each cache line has one writer; the whole 1 MiB section is noncacheable. */
typedef struct {
  volatile uint32_t magic, heartbeat, peer_seen, error;
  volatile uint32_t ecat_init, ecat_cycles, ecat_last_us, ecat_max_us,
      ecat_stage;
  volatile uint32_t fifo_diag_seq, fifo_diag_kind, fifo_diag_pulses, fifo_diag_dt_us;
  /* CPU0 session challenge and CPU1 echo. CPU0 accepts only matching status. */
  volatile uint32_t session, net_phase, exchange_ready;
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
