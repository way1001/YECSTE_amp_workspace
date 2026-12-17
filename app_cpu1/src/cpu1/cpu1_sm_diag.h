#ifndef CPU1_SM_DIAG_H
#define CPU1_SM_DIAG_H

#include "time_utils.h"

typedef struct {
    uint32_t calls, max_us, channel, max_polls;
} Cpu1SmDiag;

extern Cpu1SmDiag cpu1_sm_enable, cpu1_sm_disable;

/* Engineering limits for AX58100. Only a mismatching read needs a retry. */
#define CPU1_SM_TIMEOUT_US 100U
#define CPU1_SM_MAX_POLLS 100U
#include "amp_shared.h"
typedef struct {
    uint32_t operation, channel, readback, elapsed_us, polls;
} Cpu1SmFault;
extern Cpu1SmFault cpu1_sm_fault;

/* Completed operations only. Channel belongs to max_us. The independent
   poll maximum includes the first read, even when no retry was needed. */
static inline void cpu1_sm_record(Cpu1SmDiag *d, uint32_t channel,
                                   uint32_t polls, uint32_t elapsed)
{
    if (!d->calls || elapsed > d->max_us) {
        d->max_us = elapsed;
        d->channel = channel;
    }
    if (polls > d->max_polls) d->max_polls = polls;
    if (d->calls < UINT32_MAX) ++d->calls;
}
#endif
