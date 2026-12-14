#ifndef CPU1_CONTROL_RUNTIME_H
#define CPU1_CONTROL_RUNTIME_H
#include <stdint.h>
extern volatile uint32_t g_fifo_actual_dt_us, g_pdo_rx_sequence;
extern uint32_t g_command_stale_count;
#include "cpu1_appl_io.h"
typedef enum { CPU1_CALIB_IDLE=0, CPU1_CALIB_RUNNING, CPU1_CALIB_SUCCESS, CPU1_CALIB_FAIL_SPEED, CPU1_CALIB_FAIL_ZERO, CPU1_CALIB_FAIL_TIMEOUT } Cpu1CalibrationStatus;
typedef enum { CPU1_CALIB_TYPE_RATED=0, CPU1_CALIB_TYPE_HIGH, CPU1_CALIB_TYPE_MEDIUM, CPU1_CALIB_TYPE_CREEP, CPU1_CALIB_TYPE_INCHING, CPU1_CALIB_TYPE_FRONT_DETECT } Cpu1CalibrationType;
extern volatile Cpu1CalibrationStatus g_cpu1_calibration_status;
extern volatile Cpu1CalibrationType g_cpu1_calibration_type;
extern volatile int32_t g_cpu1_calibration_sum, g_cpu1_calibration_speed_sum, g_cpu1_calibration_count, g_cpu1_calibration_result, g_cpu1_calibration_voltage, g_cpu1_calibration_speed;
extern volatile uint32_t g_cpu1_speed_cal_request, g_cpu1_speed_cal_target_mm;
extern volatile int32_t g_cpu1_speed_cal_current_len, g_cpu1_speed_cal_progress;
#endif
