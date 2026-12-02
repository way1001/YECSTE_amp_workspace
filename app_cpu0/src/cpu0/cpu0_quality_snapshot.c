#include "cpu0_quality_snapshot.h"

static volatile Cpu0QualitySnapshot g_quality_snapshot;
static volatile uint32_t g_quality_guard;

void cpu0_quality_snapshot_publish(const Cpu0QualitySnapshot *value)
{
    if (value == 0) return;
    g_quality_guard++;
    g_quality_snapshot = *value;
    g_quality_guard++;
}

int cpu0_quality_snapshot_read(Cpu0QualitySnapshot *out)
{
    if (out == 0) return 0;
    uint32_t before = g_quality_guard;
    if (before & 1U) return 0;
    *out = g_quality_snapshot;
    if (before != g_quality_guard) return 0;
    return out->valid != 0U;
}
