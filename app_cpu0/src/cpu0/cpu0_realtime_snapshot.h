#ifndef CPU0_REALTIME_SNAPSHOT_H
#define CPU0_REALTIME_SNAPSHOT_H
#include <stdint.h>

typedef struct {
    uint32_t primary_speed_milli;
    uint32_t secondary_speed_milli;
    uint32_t thickness_raw;
    uint32_t position_mm;
    uint32_t sample_sequence;
    uint32_t pdo_valid;
    uint32_t alarm_bits;
    uint32_t output_thickness_um;
    uint32_t stop_request;
    int32_t d_alarm_value;
    int32_t realtime_d_value;
    uint32_t realtime_draft_ratio;
    uint32_t tg_measured_um;
    float ecat_compensated_thickness_um;
    uint32_t status_sequence;
    uint32_t session;
} Cpu0RealtimeSnapshot;

/* Only the bridge needs the diagnostic sequence of a rejected snapshot.
   Neither API updates the business output on failure. */
int cpu0_bridge_snapshot_read(Cpu0RealtimeSnapshot *out, uint32_t *observed_seq);
int cpu0_realtime_snapshot_read(Cpu0RealtimeSnapshot *out);
#endif
