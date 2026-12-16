#ifndef CPU1_TIMING_H
#define CPU1_TIMING_H
#include "amp_shared.h"

typedef struct {
    uint32_t boot_cycles, streak;
} Cpu1TimingState;

/* Attribute a period to the iteration that just started. Saturating the boot
   counter prevents a second startup window when the total cycle count wraps. */
static inline void cpu1_timing_record(AmpTiming *t, Cpu1TimingState *s,
                                      uint32_t period, uint32_t elapsed,
                                      int applied, uint32_t stale)
{
    if (!t->command_seen) {
        if (applied) t->command_seen = 1U;
        else if (t->command_wait_cycles != UINT32_MAX) ++t->command_wait_cycles;
        t->startup_stale = stale;
    }
    t->post_command_stale = stale - t->startup_stale;

    if (s->boot_cycles < AMP_BOOT_CYCLES) {
        ++s->boot_cycles;
        if (elapsed > t->boot_max_us) t->boot_max_us = elapsed;
        if (s->boot_cycles == 1U) return; /* No preceding timestamp. */
        if (s->boot_cycles == 2U) {
            t->first_period_us = period;
            t->boot_min_period_us = period;
        }
        if (period < t->boot_min_period_us) t->boot_min_period_us = period;
        if (period > t->boot_max_period_us) t->boot_max_period_us = period;
        return;
    }
    if (elapsed > t->run_max_us) t->run_max_us = elapsed;
    if (elapsed > 1000U) ++t->run_overruns;
    if (period < t->run_min_period_us) t->run_min_period_us = period;
    if (period > t->run_max_period_us) t->run_max_period_us = period;
    if (period < AMP_PERIOD_LOW_US) ++t->short_periods;
    else if (period > AMP_PERIOD_HIGH_US) ++t->long_periods;
    else {
        s->streak = 0U;
        return;
    }
    if (s->streak != UINT32_MAX) ++s->streak;
    if (s->streak > t->period_streak_max) t->period_streak_max = s->streak;
}
#endif
