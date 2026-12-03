#include "cpu1_appl_io.h"
#include "cpu1_ecat_snapshot.h"
#include "amp_shared.h"
#include "cpu1_adc_input.h"
#include "xil_io.h"
#include <string.h>

static Cpu1ApplOutputs g_last_output;
static Cpu1AlarmState g_last_alarm;
extern volatile float g_cpu1_primary_velocity_p __attribute__((weak));
extern volatile float g_cpu1_primary_velocity_s __attribute__((weak));
extern uint32_t g_cpu1_quality_alarm_bits;

void cpu1_appl_inputs_read(Cpu1ApplInputs *out)
{
    static uint32_t sample_sequence;
    uint32_t encoder_valid;
    if (!out) return;
    {
        out->primary_speed_rpm = &g_cpu1_primary_velocity_p
            ? g_cpu1_primary_velocity_p : 0.0f;
        out->secondary_speed_rpm = &g_cpu1_primary_velocity_s
            ? g_cpu1_primary_velocity_s : 0.0f;
        out->thickness_raw = (int16_t)Xil_In32(CPU1_REG_THICK_AVG);
        out->position_mm = Xil_In32(CPU1_ENCODER_POSITION);
        encoder_valid = Xil_In32(CPU1_ENCODER_VALID);
        out->sample_sequence = ++sample_sequence;
        out->valid = encoder_valid != 0U;
    }
}

void cpu1_appl_outputs_publish(const Cpu1ApplOutputs *value)
{
    volatile Cpu1ControlStatus *status = cpu1_status_snapshot();
    if (!value) return;
    g_last_output = *value;
    status->output_thickness_um = value->output_thickness_um > 0.0f
        ? (uint32_t)value->output_thickness_um : 0U;
    status->alarm_bits = value->alarm_bits;
    amp_barrier();
}

void cpu1_appl_alarm_publish(const Cpu1AlarmState *value)
{
    volatile Cpu1ControlStatus *status = cpu1_status_snapshot();
    if (!value) return;
    g_last_alarm = *value;
    status->alarm_bits = g_cpu1_quality_alarm_bits |
                         (value->d_alarm ? 2U : 0U) |
                         (value->tg_alarm ? 4U : 0U) |
                         (value->as_alarm ? 8U : 0U) |
                         (value->cv_alarm ? 16U : 0U) |
                         (value->tp2_alarm ? 32U : 0U) |
                         ((value->encoder_alarm || value->enc_alarm) ? 64U : 0U);
    amp_barrier();
}
