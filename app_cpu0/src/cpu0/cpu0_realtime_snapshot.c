#include "cpu0_realtime_snapshot.h"
#include "cpu1_ecat_snapshot.h"
#include "amp_shared.h"
#include "FreeRTOS.h"
#include "task.h"

int cpu0_realtime_snapshot_read(Cpu0RealtimeSnapshot *out)
{
    volatile Cpu1ControlStatus *status = cpu1_status_snapshot();
    volatile uint32_t *guard = cpu1_status_guard();
    uint32_t sequence_before;
    uint32_t sequence_after;
    uint32_t version;
    uint32_t guard_before;
    uint32_t guard_after;
    if (out == 0) return 0;
    guard_before = *guard;
    if ((guard_before & 1U) != 0U) return 0;
    sequence_before = status->sequence;
    amp_barrier();
    version = status->version;
    out->status_sequence = sequence_before;
    out->session = amp_shared()->cpu[1].session;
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
    out->realtime_d_value = status->realtime_d_value;
    out->realtime_draft_ratio = status->realtime_draft_ratio;
    out->tg_measured_um = status->tg_measured_um;
    out->ecat_compensated_thickness_um = status->ecat_compensated_thickness_um;
    amp_barrier();
    sequence_after = status->sequence;
    guard_after = *guard;
    if (version != CPU1_SNAPSHOT_VERSION || sequence_before == 0U ||
        sequence_before != sequence_after || (sequence_after & 1U) != 0U ||
        !cpu1_snapshot_guard_valid(guard_before, guard_after)) return 0;

    static uint32_t last_sequence;
    static TickType_t last_update;
    taskENTER_CRITICAL();
    TickType_t now = xTaskGetTickCount();
    if (last_sequence != sequence_before) {
        last_sequence = sequence_before;
        last_update = now;
    }
    int fresh = now - last_update < pdMS_TO_TICKS(100U);
    taskEXIT_CRITICAL();
    return fresh;
}
