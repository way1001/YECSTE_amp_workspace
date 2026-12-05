#include "xil_types.h"
#include "FreeRTOS.h"
#include "task.h"
#include "xstatus.h"
#include "eeprom.h"
#include "cpu0_eeprom_params.h"
#include "amp_shared.h"
#include "cpu1_ecat_snapshot.h"
#include "modbus/user_mb_app.h"
#include "cpu0_modbus_compat.h"

extern USHORT usSRegHoldEEPROMBuf[S_REG_HOLDING_EEPROM_NREGS];
extern u16 *targetVariables[];

u16 cpu0_rear_draft, cpu0_total_draft_multiple, cpu0_deadzone_length;
u16 cpu0_magnification_ratio, cpu0_state_quantity;
u16 cpu0_rated_speed, cpu0_creep_speed, cpu0_inching_speed;
u16 cpu0_rated_speed_calibration, cpu0_creep_speed_calibration, cpu0_inching_speed_calibration;
u16 cpu0_rollers_tratio = CPU0_FIXED_ROLLERS_TRATIO;
u16 cpu0_rollers_diameter = CPU0_FIXED_ROLLERS_DIAMETER;
u16 cpu0_tg_calibration_zero, cpu0_tg_calibration_ceiling, cpu0_tg_calibration_floor;
u16 cpu0_convex_calibration_zero = CPU0_FIXED_CONVEX_CALIBRATION_ZERO;
u16 cpu0_convex_calibration_ceiling = CPU0_FIXED_CONVEX_CALIBRATION_CEILING;
u16 cpu0_convex_calibration_floor = CPU0_FIXED_CONVEX_CALIBRATION_FLOOR;
u16 cpu0_weight_adjustment_coefficient;
u16 cpu0_back_roller_rated_speed, cpu0_back_roller_creep_speed, cpu0_back_roller_inching_speed;
u16 cpu0_back_roller_rated_speed_cal, cpu0_back_roller_creep_speed_cal, cpu0_back_roller_inching_speed_cal;

static int cpu0_read_page(u16 address, u16 *values)
{
    u8 buffer[PAGE_SIZE];
    if (EepromReadData(address, buffer, PAGE_SIZE) != XST_SUCCESS) return XST_FAILURE;
    for (unsigned i = 0U; i < PAGE_SIZE / 2U; ++i)
        values[i] = (u16)buffer[2U * i] | ((u16)buffer[2U * i + 1U] << 8U);
    return XST_SUCCESS;
}

int cpu0_eeprom_load(void)
{
    u16 values[PAGE_SIZE / 2U];
    const u16 page_addresses[] = {0x1000U, 0x1020U, 0x1040U, 0x1060U, 0x1080U};
    for (unsigned page = 0U; page < 5U; ++page) {
        if (cpu0_read_page(page_addresses[page], values) != XST_SUCCESS) return XST_FAILURE;
        for (unsigned i = 0U; i < PAGE_SIZE / 2U; ++i)
            usSRegHoldEEPROMBuf[page * (PAGE_SIZE / 2U) + i] = values[i];
    }
    /* 单核工程的完整 Modbus 参数索引表就是 EEPROM 变量映射表。 */
    for (unsigned i = 0U; i < CPU0_MODBUS_PARAM_COUNT; ++i) {
        if (targetVariables[i] != 0)
            *targetVariables[i] = usSRegHoldEEPROMBuf[i];
    }
    cpu0_state_quantity = StateQuantity;
    cpu0_rear_draft = RearDraft;
    cpu0_total_draft_multiple = TotalDraftMultiple;
    cpu0_deadzone_length = DeadZoneLength;
    cpu0_magnification_ratio = MagnificationRatio;
    cpu0_rated_speed = RatedSpeed;
    cpu0_creep_speed = CreepSpeed;
    cpu0_inching_speed = InchingSpeed;
    cpu0_rated_speed_calibration = RatedSpeedCalibration;
    cpu0_tg_calibration_zero = TGCalibrationZero;
    cpu0_tg_calibration_ceiling = TGCalibrationCeiling;
    cpu0_tg_calibration_floor = TGCalibrationFloor;
    cpu0_weight_adjustment_coefficient = WeightAdjustmentCoefficient;
    cpu0_back_roller_rated_speed = BackRollerRatedSpeed;
    cpu0_back_roller_creep_speed = BackRollerCreepSpeed;
    cpu0_back_roller_inching_speed = BackRollerInchingSpeed;
    cpu0_back_roller_rated_speed_cal = BackRollerRatedSpeedCal;
    cpu0_back_roller_creep_speed_cal = BackRollerCreepSpeedCal;
    cpu0_back_roller_inching_speed_cal = BackRollerInchingSpeedCal;
    return XST_SUCCESS;
}

void cpu0_publish_command(void)
{
    volatile Cpu1ControlCommand *command = cpu1_command_snapshot();
    static uint32_t publish_sequence;
    uint32_t sequence = publish_sequence + 2U;
    publish_sequence = sequence;
    cpu1_snapshot_write_begin(cpu1_command_guard(), sequence);
    command->version = CPU1_SNAPSHOT_VERSION;
    command->sequence = sequence | 1U;
    taskENTER_CRITICAL();
    command->speed_cal_request = g_speed_cal_request;
    command->speed_cal_options = g_speed_cal_options;
    command->state_quantity = StateQuantity;
    taskEXIT_CRITICAL();
    command->rear_draft = RearDraft;
    command->t1_diameter = T1Diameter;
    command->t2_diameter = T2Diameter;
    command->total_draft_multiple = TotalDraftMultiple;
    command->deadzone_mm = DeadZoneLength;
    command->trial_deadzone_mm = g_auto_dz_trial_mm;
    command->start_comp_coeff = StartCompCoeff;
    command->stop_comp_coeff = StopCompCoeff;
    command->first_stage_start_comp_coeff = FirstStageStartCompCoeff;
    command->inching_comp_coeff = InchingCompCoeff;
    command->creep_comp_coeff = CreepCompCoeff;
    command->tg_min_speed = TGMinSpeed;
    command->d_value = DValue;
    command->quality_alarm_bits = g_cpu0_quality_alarm_bits;
    command->magnification_permille = MagnificationRatio;
    command->rollers_tratio = cpu0_rollers_tratio;
    command->rollers_diameter = cpu0_rollers_diameter;
    command->rated_speed = RatedSpeed;
    command->creep_speed = CreepSpeed;
    command->front_tens_fixed_gear = FrontTensFixedGear;
    command->front_tens_change_gear_a = FrontTensChangeGearA;
    command->inching_speed = InchingSpeed;
    command->rated_speed_calibration = RatedSpeedCalibration;
    command->creep_speed_calibration = CreepSpeedCalibration;
    command->inching_speed_calibration = InchingSpeedCalibration;
    command->convex_calibration_zero = cpu0_convex_calibration_zero;
    command->convex_calibration_ceiling = cpu0_convex_calibration_ceiling;
    command->convex_calibration_floor = cpu0_convex_calibration_floor;
    command->tg_calibration_zero = TGCalibrationZero;
    command->tg_calibration_ceiling = TGCalibrationCeiling;
    command->tg_calibration_floor = TGCalibrationFloor;
    command->weight_adjustment_coefficient = WeightAdjustmentCoefficient;
    command->back_roller_rated_speed = BackRollerRatedSpeed;
    command->back_roller_creep_speed = BackRollerCreepSpeed;
    command->back_roller_inching_speed = BackRollerInchingSpeed;
    command->back_roller_rated_speed_cal = BackRollerRatedSpeedCal;
    command->back_roller_creep_speed_cal = BackRollerCreepSpeedCal;
    command->back_roller_inching_speed_cal = BackRollerInchingSpeedCal;
    amp_barrier();
    command->sequence = sequence;
    cpu1_snapshot_write_end(cpu1_command_guard(), sequence);
}
