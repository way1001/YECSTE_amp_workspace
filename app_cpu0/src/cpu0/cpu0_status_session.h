#ifndef CPU0_STATUS_SESSION_H
#define CPU0_STATUS_SESSION_H
#include "cpu1_ecat_snapshot.h"

static inline int cpu0_session_matches(uint32_t echo)
{
    return echo != 0U && echo == amp_shared()->cpu[0].session;
}

/* Internal capture only. CPU1 publishes the echo inside the status guard.
   A busy writer is never waited on. Do not publish this copy before matching. */
static inline int cpu0_status_capture(Cpu1ControlStatus *sample, uint32_t *echo)
{
    uint32_t before = *cpu1_status_guard();
    if (before & 1U) return 0;
    amp_barrier();
    *sample = *cpu1_status_snapshot();
    *echo = amp_shared()->cpu[1].session;
    amp_barrier();
    return cpu1_snapshot_guard_valid(before, *cpu1_status_guard()) &&
           sample->version == CPU1_SNAPSHOT_VERSION && sample->sequence != 0U &&
           !(sample->sequence & 1U) && before == (sample->sequence << 1U);
}

static inline int cpu0_current_status_read(Cpu1ControlStatus *out)
{
    Cpu1ControlStatus sample;
    uint32_t echo;
    if (!cpu0_status_capture(&sample, &echo) || !cpu0_session_matches(echo)) return 0;
    *out = sample;
    return 1;
}
#endif
