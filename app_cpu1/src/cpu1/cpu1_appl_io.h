#ifndef CPU1_APPL_IO_H
#define CPU1_APPL_IO_H
#include <stdint.h>

typedef struct {
    float primary_speed_rpm;
    float secondary_speed_rpm;
    int16_t thickness_raw;
    uint32_t position_mm;
    uint32_t sample_sequence;
    uint32_t valid;
} Cpu1ApplInputs;

typedef struct {
    float output_thickness_um;
    float servo_output;
    uint32_t alarm_bits;
    uint32_t stop_request;
    uint32_t sequence;
} Cpu1ApplOutputs;

typedef struct {
    uint32_t d_alarm;
    uint32_t tg_alarm;
    uint32_t as_alarm;
    uint32_t cv_alarm;
    uint32_t tp2_alarm;
    uint32_t encoder_alarm;
    uint32_t enc_alarm;
} Cpu1AlarmState;

void cpu1_appl_inputs_read(Cpu1ApplInputs *out);
void cpu1_appl_outputs_publish(const Cpu1ApplOutputs *value);
void cpu1_appl_alarm_publish(const Cpu1AlarmState *value);
#endif

