#ifndef CPU0_MODBUS_COMPAT_H
#define CPU0_MODBUS_COMPAT_H
#include <stdint.h>
#include "xil_types.h"
#include "eeprom.h"
#define HISTORY_SIZE 100
#define CPU0_MODBUS_PARAM_COUNT 72U

typedef enum { CALIB_IDLE = 0, CALIB_RUNNING, CALIB_SUCCESS, CALIB_FAIL_ZERO, CALIB_FAIL_TIMEOUT, CALIB_FAIL_SAVE } CalibrationStatus_t;
typedef enum { CALIB_TYPE_RATED = 0, CALIB_TYPE_HIGH, CALIB_TYPE_MEDIUM, CALIB_TYPE_CREEP, CALIB_TYPE_INCHING } CalibrationType_t;
typedef enum { WEIGHT_CAL_IDLE = 0, WEIGHT_CAL_RUNNING, WEIGHT_CAL_SUCCESS, WEIGHT_CAL_FAIL_ZERO, WEIGHT_CAL_FAIL_TIMEOUT, WEIGHT_CAL_FAIL_SAVE } WeightCalStatus_t;

extern volatile int g_adc_ch1_avg;
int cpu0_front_zero_sample(u16 *value);
extern volatile u32 g_spectrum_data[];
extern volatile uint16_t g_spec_smooth_export[];
extern volatile int g_spectrum_ready;
extern volatile CalibrationStatus_t g_calibration_status;
extern volatile int32_t g_speed_cal_progress, g_speed_cal_current_len, g_calibration_result;
extern volatile uint32_t g_speed_cal_request, g_speed_cal_options;
extern volatile CalibrationType_t g_calibration_type;
extern volatile int32_t g_calibration_speed, g_calibration_voltage;
int cpu0_save_calibration_value(uint16_t address, uint16_t *target, int32_t result);
extern volatile uint32_t g_weight_cal_distance_mm;
extern volatile WeightCalStatus_t g_weight_cal_status;
extern volatile int32_t g_weight_cal_result, g_weight_cal_progress;
extern volatile int32_t g_raw_cv_full, g_cv_1m, g_cv_5m, g_cv_10m, g_cv_full, g_cv_100m_sliding;
extern volatile int32_t g_a_1m, g_a_5m, g_a_10m, g_a_full, g_a_100m_sliding;
extern volatile uint16_t g_cv_history[HISTORY_SIZE], g_cv_history_1m[HISTORY_SIZE], g_cv_history_5m[HISTORY_SIZE], g_cv_history_10m[HISTORY_SIZE];
extern volatile int16_t g_a_history[HISTORY_SIZE], g_a_history_5m[HISTORY_SIZE];
extern volatile uint8_t g_history_idx, g_history_idx_1m, g_history_idx_5m, g_history_idx_10m, g_history_idx_a5m;
extern volatile u8 g_auto_deadzone_start, g_auto_dz_ref_valid;
extern uint16_t g_auto_dz_trial_mm;
extern uint32_t g_cpu0_quality_alarm_bits;
void AutoDeadzoneDiscardRef(void);
typedef struct {
    uint16_t state;
    uint16_t candidate_mm;
    uint16_t progress_percent;
    uint16_t reason;
} AutoDeadzoneTelemetry;
AutoDeadzoneTelemetry AutoDeadzoneReadTelemetry(void);
int AutoDeadzoneApply(void);

#ifdef CPU0_MODBUS_COMPAT_DEFINE
#define CPU0_MODBUS_DECL u16
#else
#define CPU0_MODBUS_DECL extern u16
#endif
#define CPU0_MODBUS_U16_LIST \
CPU0_MODBUS_DECL StateQuantity, Reserve, RearDraft, TotalDraftMultiple, DeadZoneLength, MagnificationRatio, DValue, SpeedRefType, ServoSpeedRatio, WorkingMode, CalibrationLength, SampleLength, TGCalibrationZero, TGCalibrationCeiling, TGCalibrationFloor, ZeroVoltage, T1Gear, T1ReductionRatio, T1Diameter, T2Gear, T2ReductionRatio, T2Diameter, T3Gear, T3ReductionRatio, T3Diameter, MainServoReductionRatio, MainServoDiameter, EvennessServoReductionRatio, EvennessServoDiameter, PresetWeight, WeightAdjustmentCoefficient, FrontCalibration, RatedSpeedCalibration, CreepSpeedCalibration, InchingSpeedCalibration, RatedSpeed, CreepSpeed, InchingSpeed, BackRollerRatedSpeed, BackRollerHighSpeed, BackRollerMediumSpeed, BackRollerCreepSpeed, BackRollerInchingSpeed, BackRollerRatedSpeedCal, BackRollerHighSpeedCal, BackRollerMediumSpeedCal, BackRollerCreepSpeedCal, BackRollerInchingSpeedCal, StartCompCoeff, StopCompCoeff, FirstStageStartCompCoeff, TGMonitorSwitch, TGMinDistance, TGMaxDistance, TGMinSpeed, TotalMonitorSwitch, ASMonitorSwitch, ASStopLimit, ASStopLength, CVMonitorSwitch, CVStopLimit, CVStopLength, TP1CountLimit, TP2MonitorSwitch, TP2StopLimit, CVDisplayAdjustmentFactor, CVCalibrationReferenceValue, AutoDeadzoneBase, AutoDeadzoneStep, AutoDeadzoneRange, InchingCompCoeff, CreepCompCoeff, FrontTensFixedGear, FrontTensChangeGearA
CPU0_MODBUS_U16_LIST;

void cpu0_modbus_compat_init(void);
void cpu0_modbus_compat_update(void);
void start_speed_calibration(CalibrationType_t type);
CalibrationStatus_t get_speed_calibration_status(void);
int32_t get_speed_calibration_result(void);
int reset_speed_calibration(void);
/* Zero means busy or unavailable. A rejected zero-speed request reports FAIL_ZERO. */
int start_weight_calibration(u16 sample_length);
typedef struct {
    WeightCalStatus_t status;
    uint32_t distance_mm;
    u16 sample_length, voltage, progress;
} WeightCalView;
WeightCalView cpu0_weight_cal_view(void);
WeightCalStatus_t get_weight_calibration_status(void);
int32_t get_weight_calibration_result(void);
int reset_weight_calibration(void);
void update_defect_threshold(void);
#endif
