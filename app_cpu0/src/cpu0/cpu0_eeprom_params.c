#include "xil_types.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "xstatus.h"
#include "eeprom.h"
#include "cpu0_eeprom_params.h"
#include "amp_shared.h"
#include "cpu1_ecat_snapshot.h"
#include "modbus/user_mb_app.h"
#include "cpu0_modbus_compat.h"
#include "xil_printf.h"
#include "cpu0_eeprom_boot.h"

extern USHORT usSRegHoldEEPROMBuf[S_REG_HOLDING_EEPROM_NREGS];
extern u16 *targetVariables[];

_Static_assert(CPU0_MODBUS_PARAM_COUNT * 2U == BOOT_BYTES &&
               S_REG_HOLDING_EEPROM_NREGS >= CPU0_MODBUS_PARAM_COUNT,
               "Parameter mirror layout mismatch");

/* Serialize parameter writers through verification and mirror publication.
   The periodic bridge never takes this mutex. */
static SemaphoreHandle_t param_mutex;
static int write_page(unsigned first, const u16 *values, unsigned count)
{
    if (!values || !count || first >= CPU0_MODBUS_PARAM_COUNT ||
        count > CPU0_MODBUS_PARAM_COUNT - first)
        return XST_FAILURE;
    unsigned address = 0x1000U + 2U * first;
    if (address % PAGE_SIZE + 2U * count > PAGE_SIZE) return XST_FAILURE;
    u8 buffer[2U + PAGE_SIZE] = {(u8)(address >> 8), (u8)address};
    for (unsigned i = 0; i < count; ++i) {
        if (!targetVariables[first + i]) return XST_FAILURE;
        buffer[2U + 2U * i] = (u8)values[i];
        buffer[3U + 2U * i] = (u8)(values[i] >> 8);
    }
    return EepromWriteData(buffer, 2U + 2U * count);
}

static void publish_word(unsigned index, u16 value)
{
    usSRegHoldEEPROMBuf[index] = value;
    *targetVariables[index] = value;
}

static int switch_busy(unsigned first, unsigned count)
{
    return (first == 0U && g_calibration_status == CALIB_RUNNING) ||
           (first <= 52U && count > 52U - first && g_weight_cal_status == WEIGHT_CAL_RUNNING);
}

int cpu0_write_params(unsigned first, const u16 *values, unsigned count)
{
    if (switch_busy(first, count) || !param_mutex ||
        xSemaphoreTake(param_mutex, pdMS_TO_TICKS(40U)) != pdTRUE)
        return XST_FAILURE;
    /* Do not queue a stale switch value behind a calibration commit. */
    if (switch_busy(first, count)) {
        xSemaphoreGive(param_mutex);
        return XST_FAILURE;
    }
    int result = write_page(first, values, count);
    if (result == XST_SUCCESS) {
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < count; ++i)
            publish_word(first + i, values[i]);
        /* Calibration may have started during I2C. Keep its runtime override. */
        if (g_calibration_status == CALIB_RUNNING) StateQuantity &= (u16)~1U;
        if (g_weight_cal_status == WEIGHT_CAL_RUNNING) TotalMonitorSwitch = 0U;
        taskEXIT_CRITICAL();
    }
    xSemaphoreGive(param_mutex);
    return result;
}

/* The enable word is always written last. This is an atomic RAM update,
   not a power-loss transaction across EEPROM pages. */
int cpu0_commit_calibration(Cpu0ParamWrite *fields, unsigned count)
{
    if (!fields || !count || count > 8U || !param_mutex) return XST_FAILURE;
    for (unsigned i = 0; i < count; ++i)
        if (fields[i].index >= CPU0_MODBUS_PARAM_COUNT || !fields[i].value ||
            !targetVariables[fields[i].index]) return XST_FAILURE;
    if (xSemaphoreTake(param_mutex, pdMS_TO_TICKS(250U)) != pdTRUE)
        return XST_FAILURE;
    if (fields[count - 1U].index == 0U)
        fields[count - 1U].value = StateQuantity | 1U;
    int result = XST_SUCCESS;
    for (unsigned i = 0; i < count; ++i) {
        result = write_page(fields[i].index, &fields[i].value, 1U);
        if (result != XST_SUCCESS) break;
    }
    if (result == XST_SUCCESS) {
        taskENTER_CRITICAL();
        for (unsigned i = 0; i < count; ++i)
            publish_word(fields[i].index, fields[i].value);
        taskEXIT_CRITICAL();
    }
    xSemaphoreGive(param_mutex);
    return result;
}

int cpu0_eeprom_load(void)
{
    uint8_t image[BOOT_BYTES];
    if (!param_mutex) param_mutex = xSemaphoreCreateMutex();
    if (!param_mutex) return XST_FAILURE;
    for (unsigned i = 0; i < CPU0_MODBUS_PARAM_COUNT; ++i)
        if (!targetVariables[i]) return XST_FAILURE;
    const char *error = boot_load_image(image);
    if (error) {
        xil_printf("[EEPROM] %s\r\n", error);
        return XST_FAILURE;
    }

    taskENTER_CRITICAL();
    for (unsigned i = 0; i < CPU0_MODBUS_PARAM_COUNT; ++i) {
        u16 value = image[2*i] | ((u16)image[2*i+1] << 8);
        if (i == 69U && (!value || value == 0xffffU))
            value = cpu0_factory_defaults[i];
        publish_word(i, value);
    }
    taskEXIT_CRITICAL();
    return XST_SUCCESS;
}

void cpu0_publish_command(void)
{
    Cpu1ControlCommand local = {0};
    Cpu1ControlCommand *command = &local;
    static uint32_t publish_sequence;
    uint32_t sequence = amp_next_publish_seq(publish_sequence);
    publish_sequence = sequence;
    command->version = CPU1_SNAPSHOT_VERSION;
    command->sequence = sequence;
    taskENTER_CRITICAL();
    command->speed_cal_request = g_speed_cal_request;
    command->speed_cal_options = g_speed_cal_options;
    command->state_quantity = StateQuantity;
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
    command->rollers_tratio = CPU0_FIXED_ROLLERS_TRATIO;
    command->rollers_diameter = CPU0_FIXED_ROLLERS_DIAMETER;
    command->rated_speed = RatedSpeed;
    command->creep_speed = CreepSpeed;
    command->front_tens_fixed_gear = FrontTensFixedGear;
    command->front_tens_change_gear_a = FrontTensChangeGearA;
    command->inching_speed = InchingSpeed;
    command->rated_speed_calibration = RatedSpeedCalibration;
    command->creep_speed_calibration = CreepSpeedCalibration;
    command->inching_speed_calibration = InchingSpeedCalibration;
    command->convex_calibration_zero = CPU0_FIXED_CONVEX_CALIBRATION_ZERO;
    command->convex_calibration_ceiling = CPU0_FIXED_CONVEX_CALIBRATION_CEILING;
    command->convex_calibration_floor = CPU0_FIXED_CONVEX_CALIBRATION_FLOOR;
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
    taskEXIT_CRITICAL();
    cpu1_snapshot_write_begin(cpu1_command_guard(), sequence);
    *cpu1_command_snapshot() = local;
    cpu1_snapshot_write_end(cpu1_command_guard(), sequence);
}
