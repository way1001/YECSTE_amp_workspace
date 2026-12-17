#include "cpu0_realtime_snapshot.h"
#include "cpu1_ecat_snapshot.h"
#include "amp_shared.h"
#include "FreeRTOS.h"
#include "task.h"

#include "cpu0_status_session.h"

/* A retained sequence may be readable for 100 ms. Keep its age separate
   from the live session, even if CPU1 restarts with the same sequence. */
typedef struct {
    uint32_t session, sequence;
    TickType_t changed;
} SnapshotAge;

int cpu0_bridge_snapshot_read(Cpu0RealtimeSnapshot *out, uint32_t *observed_seq)
{
    static SnapshotAge live, rejected;
    Cpu1ControlStatus sample;
    uint32_t echo;
    if (observed_seq) *observed_seq = 0U;
    if (!out || !cpu0_status_capture(&sample, &echo)) return 0;

    int matched = cpu0_session_matches(echo);
    SnapshotAge *age = matched ? &live : &rejected;
    taskENTER_CRITICAL();
    TickType_t now = xTaskGetTickCount();
    if (age->sequence != sample.sequence || age->session != echo) {
        age->session = echo;
        age->sequence = sample.sequence;
        age->changed = now;
    }
    int fresh = now - age->changed < pdMS_TO_TICKS(100U);
    taskEXIT_CRITICAL();
    if (!fresh) return 0;
    if (observed_seq) *observed_seq = sample.sequence;
    if (!matched) return 0;

    const Cpu1ControlStatus *status = &sample;
    out->status_sequence = sample.sequence;
    out->session = echo;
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
    return 1;
}

int cpu0_realtime_snapshot_read(Cpu0RealtimeSnapshot *out)
{
    return cpu0_bridge_snapshot_read(out, NULL);
}
