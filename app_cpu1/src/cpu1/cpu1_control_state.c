#include "xil_types.h"
#include "xiltimer.h"
#include "xil_io.h"
#include "xparameters.h"
#include "time_utils.h"
#include "position_fifo.h"
#include "cpu1_appl_io.h"
#include "cpu1_control_runtime.h"
#include "cpu1_profile.h"
#include <stdint.h>

#define CPU1_STATE_DEFAULT 0U
#define DEF_U16(name) u16 name = CPU1_STATE_DEFAULT
DEF_U16(RearDraft); DEF_U16(TotalDraftMultiple); DEF_U16(DeadZoneLength); DEF_U16(MagnificationRatio);
DEF_U16(TRollersTratio); DEF_U16(TRollersDiameter); DEF_U16(MainRollersDiameter);
DEF_U16(ConvexRollerCalibrationZero); DEF_U16(ConvexRollerCalibrationCeiling); DEF_U16(ConvexRollerCalibrationFloor);
DEF_U16(TGCalibrationZero); DEF_U16(TGCalibrationCeiling); DEF_U16(TGCalibrationFloor);
DEF_U16(RatedSpeedCalibration); DEF_U16(CreepSpeedCalibration); DEF_U16(InchingSpeedCalibration);
DEF_U16(T1Diameter); DEF_U16(T2Diameter); DEF_U16(StartCompCoeff); DEF_U16(StopCompCoeff); DEF_U16(FirstStageStartCompCoeff);
DEF_U16(InchingCompCoeff); DEF_U16(WeightAdjustmentCoefficient); DEF_U16(CreepCompCoeff); DEF_U16(TGMinSpeed); DEF_U16(DValue); DEF_U16(StateQuantity); DEF_U16(CalibrationLength);
DEF_U16(RatedSpeed); DEF_U16(CreepSpeed); DEF_U16(InchingSpeed);
float upper_slope = 1.0f, upper_intercept = 0.0f, lower_slope = 1.0f, lower_intercept = 0.0f;
float g_front_tension_ratio = 1.0f;
Cpu1AlarmState g_alarm_status = {0};
volatile Cpu1CalibrationStatus g_cpu1_calibration_status = CPU1_CALIB_IDLE;
volatile Cpu1CalibrationType g_cpu1_calibration_type = CPU1_CALIB_TYPE_RATED;
volatile int32_t g_cpu1_calibration_sum = 0, g_cpu1_calibration_speed_sum = 0;
volatile int32_t g_cpu1_calibration_count = 0, g_cpu1_calibration_result = 0;
volatile int32_t g_cpu1_calibration_voltage = 0, g_cpu1_calibration_speed = 0;
volatile uint32_t g_cpu1_speed_cal_request, g_cpu1_speed_cal_target_mm;
volatile int32_t g_cpu1_speed_cal_current_len = 0, g_cpu1_speed_cal_progress = 0;
volatile int32_t g_d_alarm_value = 0;
volatile PositionFIFO *g_pPositionFIFO = 0;
volatile int g_adc_ch1_avg = 0;
volatile int g_adc_ch0_avg = 0;
volatile float g_cpu1_primary_velocity_p = 0.0f;
volatile float g_cpu1_primary_velocity_s = 0.0f;

volatile uint32_t g_fifo_actual_dt_us, g_pdo_rx_sequence;
volatile AmpControlProfile cpu1_profile = {
    .tick_hz = (COUNTS_PER_SECOND), .fifo_min_us = UINT32_MAX
};
volatile uint32_t cpu1_profile_epoch;

uint32_t cpu1_profile_ticks(void)
{
    /* Same Cortex-A9 global timer as XTime_GetTime. Short durations need
       only the low word; unsigned subtraction handles a counter wrap. */
    return Xil_In32(XPAR_GLOBAL_TIMER_BASEADDR);
}
uint32_t g_command_stale_count;

uint32_t getSystemTime_us(void)
{
    XTime ticks;
    const uint32_t hz = (COUNTS_PER_SECOND);
    XTime_GetTime(&ticks);
    /* Split first: ticks * 1e6 would overflow after ~15 hours.
       Unsigned deltas remain valid across the 32-bit microsecond wrap. */
    return (uint32_t)(ticks / hz) * 1000000U +
           (uint32_t)(((ticks % hz) * 1000000ULL) / hz);
}



