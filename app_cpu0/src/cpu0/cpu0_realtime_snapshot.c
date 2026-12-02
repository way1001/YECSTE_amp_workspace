#include "cpu0_realtime_snapshot.h"
#include "cpu1_ecat_snapshot.h"
#include "amp_shared.h"

int cpu0_realtime_snapshot_read(Cpu0RealtimeSnapshot *out)
{
    volatile Cpu1ControlStatus *status = cpu1_status_snapshot();
    volatile uint32_t *guard = cpu1_status_guard();
    uint32_t sequence_before;
    uint32_t sequence_after;
    uint32_t guard_before;
    uint32_t guard_after;
    if (out == 0) return 0;
    guard_before = *guard;
    if ((guard_before & 1U) != 0U) return 0;
    sequence_before = status->sequence;
    amp_barrier();
    out->primary_speed_milli = status->primary_speed_milli;
    out->secondary_speed_milli = status->secondary_speed_milli;
    out->thickness_raw = status->thickness_raw;
    out->position_mm = status->position_mm;
    out->sample_sequence = status->sample_sequence;
    out->pdo_valid = status->pdo_valid;
    out->alarm_bits = status->alarm_bits;
    out->output_thickness_um = status->output_thickness_um;
    out->stop_request = status->alarm_bits & 1U ? 1U : 0U;
    out->d_alarm_value = status->d_alarm_value;
    amp_barrier();
    sequence_after = status->sequence;
    guard_after = *guard;
    return sequence_before == sequence_after &&
           (sequence_after & 1U) == 0U &&
           cpu1_snapshot_guard_valid(guard_before, guard_after);
}
