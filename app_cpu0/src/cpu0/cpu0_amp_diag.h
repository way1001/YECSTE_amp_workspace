#ifndef CPU0_AMP_DIAG_H
#define CPU0_AMP_DIAG_H
#include <stdint.h>

/* Bridge task is the sole writer. All times are CPU0 scheduler ticks. */
typedef struct {
    uint32_t first_publish, last_publish, max_publish_gap, gap_start;
    uint32_t first_status, first_seq, pre_ok, pre_seq, pre_fail;
    uint32_t reads, failures, streak, peak;
} Cpu0BridgeDiag;

extern volatile Cpu0BridgeDiag cpu0_bridge_diag;
extern volatile uint32_t cpu0_phy_start, cpu0_phy_end;

static inline void bridge_published(volatile Cpu0BridgeDiag *d, uint32_t now)
{
    uint32_t gap = now - d->last_publish;
    if (gap > d->max_publish_gap) {
        d->gap_start = d->last_publish;
        d->max_publish_gap = gap;
    }
    d->last_publish = now;
}

static inline void bridge_observe(volatile Cpu0BridgeDiag *d, uint32_t now,
                                  int ok, uint32_t seq, int matched)
{
    if (!d->first_seq) {
        if (!ok) { ++d->pre_fail; return; }
        if (!matched) {
            if (!d->pre_ok) d->pre_seq = seq;
            ++d->pre_ok;
            return;
        }
        d->first_status = now;
        d->first_seq = seq;
    }
    ++d->reads;
    if (ok && matched) d->streak = 0U;
    else {
        ++d->failures;
        if (++d->streak > d->peak) d->peak = d->streak;
    }
}
#endif
