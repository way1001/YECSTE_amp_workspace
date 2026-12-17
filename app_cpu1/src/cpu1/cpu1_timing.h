#ifndef CPU1_TIMING_H
#define CPU1_TIMING_H
#include "amp_shared.h"

typedef struct {
    uint32_t boot_cycles, streak;
    uint32_t run_cycles, capture_next;
    uint32_t last_cmd_us, last_cmd_seq, last_stale, run_started;
} Cpu1TimingState;

/* Use cycle start timestamps, not CPU0 ticks. The first command observed
   after both directions and GEM are ready starts a separate gap baseline. */
static inline void cpu1_command_timing(AmpTiming *t, Cpu1TimingState *s,
    uint32_t now, uint32_t cycle, uint32_t seq, uint32_t stale,
    uint32_t phase, int ready)
{
    if (stale != s->last_stale) {
        s->last_stale = stale;
        if (!t->stale_cycle) {
            t->stale_cycle = cycle;
            t->stale_phase = phase;
            t->stale_seq = s->last_cmd_seq;
        }
        if (s->run_started) ++t->run_stale;
    }
    if (s->last_cmd_seq) {
        uint32_t gap = now - s->last_cmd_us;
        if (gap > t->max_gap_us) t->max_gap_us = gap;
        if (s->run_started && gap > t->run_gap_us) t->run_gap_us = gap;
    }
    if (!seq) {
        if (t->gap_cycles != UINT32_MAX) ++t->gap_cycles;
        return;
    }
    if (!t->first_cmd_seq) t->first_cmd_seq = seq;
    if (t->stale_cycle && !t->recover_cycle) {
        t->recover_cycle = cycle;
        t->recover_seq = seq;
    }
    if (ready && phase == AMP_NET_DONE) s->run_started = 1U;
    s->last_cmd_seq = seq;
    s->last_cmd_us = now;
    t->gap_cycles = 0U;
}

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
    ++s->run_cycles;
    uint32_t delta = period > 1000U ? period - 1000U : 1000U - period;
    unsigned bin = delta <= 1U ? 0U : delta <= 5U ? 1U :
                   delta <= 10U ? 2U : delta <= 20U ? 3U : 4U;
    ++t->jitter_bins[bin];
    if (s->capture_next) {
        t->jitter_next_us = period;
        s->capture_next = 0U;
    } else if (delta > 10U && !t->jitter_first_cycle) {
        t->jitter_first_cycle = AMP_BOOT_CYCLES + s->run_cycles;
        t->jitter_first_us = period;
        s->capture_next = 1U;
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
