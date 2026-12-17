#ifndef CPU1_PROFILE_H
#define CPU1_PROFILE_H

#include "amp_shared.h"

/* Local CPU1 counters. Interrupts never access shared RAM for profiling.
 * The task samples only between MainLoop calls. A preempting IRQ completes
 * before the task resumes, so one changed epoch invalidates the copy. */
extern volatile AmpControlProfile cpu1_profile;
extern volatile uint32_t cpu1_profile_epoch;
uint32_t cpu1_profile_ticks(void);

static inline void cpu1_profile_end(unsigned id, uint32_t start)
{
    uint32_t ticks = cpu1_profile_ticks() - start;
    volatile AmpProfileEvent *e = &cpu1_profile.event[id];
    ++e->calls;
    if (ticks > e->max_ticks) e->max_ticks = ticks;
    if (id <= AMP_TTC) ++cpu1_profile_epoch;
}

/* A tick without processing is observable, but does not prove a lost PDO.
 * The initial sample has no predecessor. Keep all counters modulo 2^32. */
static inline void cpu1_fifo_interval(uint32_t us, uint32_t tick_delta)
{
    if (us < cpu1_profile.fifo_min_us) cpu1_profile.fifo_min_us = us;
    if (us > cpu1_profile.fifo_max_us) cpu1_profile.fifo_max_us = us;
    if (tick_delta > 1U) {
        ++cpu1_profile.fifo_gap_count;
        cpu1_profile.fifo_missing_ticks += tick_delta - 1U;
    }
}
#endif
