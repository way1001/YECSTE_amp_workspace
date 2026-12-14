#include "xil_types.h"
#include "cpu1_control_runtime.h"
#include "cpu1_appl_io.h"
#include "cpu1_ecat_snapshot.h"
#include "xil_printf.h"

extern u16 T1Diameter, T2Diameter;
extern float g_front_tension_ratio;
extern u16 RearDraft, TotalDraftMultiple, DeadZoneLength, MagnificationRatio,
    StateQuantity, TRollersTratio, TRollersDiameter, MainRollersDiameter;
extern u16 ConvexRollerCalibrationZero, ConvexRollerCalibrationCeiling, ConvexRollerCalibrationFloor;
extern u16 TGCalibrationZero, TGCalibrationCeiling, TGCalibrationFloor, WeightAdjustmentCoefficient;
extern u16 RatedSpeedCalibration, CreepSpeedCalibration, InchingSpeedCalibration, RatedSpeed, CreepSpeed, InchingSpeed;
extern float upper_slope, upper_intercept, lower_slope, lower_intercept;

u16 BackRollerRatedSpeed = 120U;
u16 BackRollerCreepSpeed = 24U;
u16 BackRollerInchingSpeed = 12U;
u16 BackRollerRatedSpeedCal = 1000U;
u16 BackRollerCreepSpeedCal = 1000U;
u16 BackRollerInchingSpeedCal = 1000U;
uint32_t g_cpu1_trial_deadzone_mm;
uint32_t g_cpu1_quality_alarm_bits;
extern u16 StartCompCoeff, StopCompCoeff, FirstStageStartCompCoeff, InchingCompCoeff, CreepCompCoeff, TGMinSpeed, DValue;

void cpu1_params_sync(void)
{
    static uint8_t logged;
    static uint32_t last_sequence;
    Cpu1ControlCommand command;
    static uint32_t stale_cycles;
    if (!cpu1_command_snapshot_read(&command) || command.sequence == last_sequence) {
        if (stale_cycles < 100U && ++stale_cycles == 100U) {
            ++g_command_stale_count; /* Once per continuous stale episode. */
            g_cpu1_quality_alarm_bits = 0U;
            g_cpu1_trial_deadzone_mm = 0U;
        }
        return;
    }
    stale_cycles = 0U;
    last_sequence = command.sequence;
    StartCompCoeff = (u16)command.start_comp_coeff;
    StopCompCoeff = (u16)command.stop_comp_coeff;
    FirstStageStartCompCoeff = (u16)command.first_stage_start_comp_coeff;
    InchingCompCoeff = (u16)command.inching_comp_coeff;
    CreepCompCoeff = (u16)command.creep_comp_coeff;
    TGMinSpeed = (u16)command.tg_min_speed;
    DValue = (u16)command.d_value;
    g_cpu1_quality_alarm_bits = command.quality_alarm_bits & 0x3DU;
    BackRollerRatedSpeed = (u16)command.back_roller_rated_speed;
    BackRollerCreepSpeed = (u16)command.back_roller_creep_speed;
    BackRollerInchingSpeed = (u16)command.back_roller_inching_speed;
    BackRollerRatedSpeedCal = (u16)command.back_roller_rated_speed_cal;
    BackRollerCreepSpeedCal = (u16)command.back_roller_creep_speed_cal;
    BackRollerInchingSpeedCal = (u16)command.back_roller_inching_speed_cal;
    RearDraft = (u16)command.rear_draft;
    T1Diameter = (u16)command.t1_diameter;
    T2Diameter = (u16)command.t2_diameter;
    TotalDraftMultiple = (u16)command.total_draft_multiple;
    DeadZoneLength = (u16)command.deadzone_mm;
    g_cpu1_trial_deadzone_mm = command.trial_deadzone_mm <= CPU1_AUTO_DZ_MAX_MM ?
        command.trial_deadzone_mm : 0U;
    MagnificationRatio = (u16)command.magnification_permille;
    StateQuantity = (u16)command.state_quantity;
    if (command.rollers_tratio) TRollersTratio = (u16)command.rollers_tratio;
    if (command.rollers_diameter) TRollersDiameter = (u16)command.rollers_diameter;
    int tg_curve_changed =
        ConvexRollerCalibrationZero != command.convex_calibration_zero ||
        ConvexRollerCalibrationCeiling != command.convex_calibration_ceiling ||
        ConvexRollerCalibrationFloor != command.convex_calibration_floor ||
        TGCalibrationZero != command.tg_calibration_zero ||
        TGCalibrationCeiling != command.tg_calibration_ceiling ||
        TGCalibrationFloor != command.tg_calibration_floor;
    ConvexRollerCalibrationZero = (u16)command.convex_calibration_zero;
    ConvexRollerCalibrationCeiling = (u16)command.convex_calibration_ceiling;
    ConvexRollerCalibrationFloor = (u16)command.convex_calibration_floor;
    TGCalibrationZero = (u16)command.tg_calibration_zero;
    TGCalibrationCeiling = (u16)command.tg_calibration_ceiling;
    TGCalibrationFloor = (u16)command.tg_calibration_floor;
    if (tg_curve_changed) {
        /* Match the single-core piecewise fit, including coincident voltage points. */
        int upper_delta = (int)TGCalibrationCeiling - (int)TGCalibrationZero;
        int lower_delta = (int)TGCalibrationFloor - (int)TGCalibrationZero;
        upper_slope = upper_delta == 0 ? 1.0f :
            (float)((int)ConvexRollerCalibrationCeiling - (int)ConvexRollerCalibrationZero) /
            (float)upper_delta;
        lower_slope = lower_delta == 0 ? 1.0f :
            (float)((int)ConvexRollerCalibrationFloor - (int)ConvexRollerCalibrationZero) /
            (float)lower_delta;
        upper_intercept = (float)ConvexRollerCalibrationZero - upper_slope * TGCalibrationZero;
        lower_intercept = (float)ConvexRollerCalibrationZero - lower_slope * TGCalibrationZero;
    }
    WeightAdjustmentCoefficient = (u16)command.weight_adjustment_coefficient;
    RatedSpeedCalibration = (u16)command.rated_speed_calibration;
    CreepSpeedCalibration = (u16)command.creep_speed_calibration;
    InchingSpeedCalibration = (u16)command.inching_speed_calibration;
    RatedSpeed = (u16)command.rated_speed;
    CreepSpeed = (u16)command.creep_speed;
    uint32_t fixed_gear = command.front_tens_fixed_gear;
    uint32_t change_gear = command.front_tens_change_gear_a;
    g_front_tension_ratio =
        fixed_gear > 0U && fixed_gear < UINT16_MAX &&
        change_gear > 0U && change_gear < UINT16_MAX
            ? (float)fixed_gear / (float)change_gear : 1.0f;
    InchingSpeed = (u16)command.inching_speed;
    if (command.speed_cal_request != g_cpu1_speed_cal_request) {
        g_cpu1_calibration_status = CPU1_CALIB_IDLE;
        g_cpu1_calibration_sum = 0;
        g_cpu1_calibration_speed_sum = 0;
        g_cpu1_calibration_count = 0;
        g_cpu1_calibration_result = 0;
        g_cpu1_calibration_speed = 0;
        g_cpu1_calibration_voltage = 0;
        g_cpu1_speed_cal_current_len = 0;
        g_cpu1_speed_cal_progress = 0;
        g_cpu1_calibration_type = (Cpu1CalibrationType)(command.speed_cal_options >> 16);
        uint32_t length_m = command.speed_cal_options & 0xffffU;
        switch (g_cpu1_calibration_type) {
        case CPU1_CALIB_TYPE_HIGH:
        case CPU1_CALIB_TYPE_CREEP: length_m /= 2U; break;
        case CPU1_CALIB_TYPE_MEDIUM: length_m /= 3U; break;
        case CPU1_CALIB_TYPE_INCHING: length_m /= 4U; break;
        default: break;
        }
        g_cpu1_speed_cal_target_mm = (length_m < 10U ? 10U : length_m) * 1000U;
        g_cpu1_speed_cal_request = command.speed_cal_request;
        if ((command.speed_cal_options & 0xffffU) != 0U)
            g_cpu1_calibration_status = CPU1_CALIB_RUNNING;
    }
    if (!logged) {
        xil_printf("[CPU1 PARAM] version=%u seq=%u deadzone=%u interval=1\r\n",
                   (unsigned)command.version, (unsigned)command.sequence,
                   (unsigned)DeadZoneLength);
        logged = 1U;
    }
}


