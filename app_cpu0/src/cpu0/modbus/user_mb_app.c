/*
 * FreeModbus Libary: user callback functions and buffer define in slave mode
 * Copyright (C) 2013 Armink <armink.ztl@gmail.com>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
 *
 * File: $Id: user_mb_app.c,v 1.60 2013/11/23 11:49:05 Armink $
 */
#include "user_mb_app.h"
#include "cpu0_modbus_compat.h"
#include "xstatus.h"
#include "xil_printf.h"
#include <string.h>
#include "xil_io.h"
#include "ad9248_sample.h"
#define REG_THICK_AVG (XPAR_AD9248_SPECTRUM_0_BASEADDR + 0x18U)
#include "eeprom.h"
#include <xil_types.h>

/*------------------------Slave mode use these variables----------------------*/
// Slave mode:DiscreteInputs variables
USHORT usSDiscInStart = S_DISCRETE_INPUT_START;
#if S_DISCRETE_INPUT_NDISCRETES % 8
UCHAR ucSDiscInBuf[S_DISCRETE_INPUT_NDISCRETES / 8 + 1];
#else
UCHAR ucSDiscInBuf[S_DISCRETE_INPUT_NDISCRETES / 8];
#endif
// Slave mode:Coils variables
USHORT usSCoilStart = S_COIL_START;
#if S_COIL_NCOILS % 8
UCHAR ucSCoilBuf[S_COIL_NCOILS / 8 + 1];
#else
UCHAR ucSCoilBuf[S_COIL_NCOILS / 8] = {0x00, 0x00};
#endif
// Slave mode:InputRegister
USHORT usSRegInStart = S_REG_INPUT_START;
USHORT usSRegInBuf[S_REG_INPUT_NREGS];
// Slave mode:HoldingRegister variables
USHORT usSRegHoldStart = S_REG_HOLDING_START;
USHORT usSRegHoldBuf[S_REG_HOLDING_NREGS];
// Slave mode:HoldingEEPROMRegister variables
USHORT usSRegHoldEEPROMStart = S_REG_HOLDING_EEPROM_START;
USHORT usSRegHoldEEPROMBuf[S_REG_HOLDING_EEPROM_NREGS];

extern u16 RearDraft, TotalDraftMultiple, DeadZoneLength, MagnificationRatio,
    SpeedRefType, ServoSpeedRatio, WorkingMode, CalibrationLength, SampleLength,
    TGCalibrationZero, TGCalibrationCeiling, TGCalibrationFloor, ZeroVoltage;
extern u16 T1Gear, T1ReductionRatio, T1Diameter, T2Gear, T2ReductionRatio,
    T2Diameter, T3Gear, T3ReductionRatio, T3Diameter, MainServoReductionRatio,
    MainServoDiameter, EvennessServoReductionRatio, EvennessServoDiameter;
extern u16 StateQuantity, Reserve, DValue, PresetWeight,
    WeightAdjustmentCoefficient, FrontCalibration;
extern u16 RatedSpeedCalibration, CreepSpeedCalibration,
    InchingSpeedCalibration, RatedSpeed, CreepSpeed, InchingSpeed;

extern u16 BackRollerRatedSpeed, BackRollerHighSpeed, BackRollerMediumSpeed,
    BackRollerCreepSpeed, BackRollerInchingSpeed, BackRollerRatedSpeedCal,
    BackRollerHighSpeedCal, BackRollerMediumSpeedCal, BackRollerCreepSpeedCal,
    BackRollerInchingSpeedCal;

extern u16 StartCompCoeff, StopCompCoeff, FirstStageStartCompCoeff;

extern u16 TGMonitorSwitch, TGMinDistance, TGMaxDistance, TGMinSpeed,
    TotalMonitorSwitch, ASMonitorSwitch, ASStopLimit, ASStopLength,
    CVMonitorSwitch, CVStopLimit, CVStopLength, TP1CountLimit, TP2MonitorSwitch,
    TP2StopLimit;

extern u16 CVDisplayAdjustmentFactor, CVCalibrationReferenceValue;

extern u16 AutoDeadzoneBase;
extern u16 AutoDeadzoneStep;
extern u16 AutoDeadzoneRange;

extern u16 InchingCompCoeff, CreepCompCoeff;
extern u16 FrontTensFixedGear, FrontTensChangeGearA;

extern volatile u32 g_spectrum_data[];
extern volatile int32_t g_cv_5m, g_cv_100m_sliding, g_a_5m, g_a_100m_sliding;
extern volatile uint16_t g_spec_smooth_export[];
extern volatile int g_spectrum_ready;

u16 *targetVariables[] = {/* 0x1000 */
                          &StateQuantity,
                          &Reserve,
                          &RearDraft,
                          &TotalDraftMultiple,
                          &DeadZoneLength,
                          &MagnificationRatio,
                          &DValue,
                          &SpeedRefType,
                          &ServoSpeedRatio,
                          &WorkingMode,
                          &CalibrationLength,
                          &SampleLength,
                          &RatedSpeed,
                          &CreepSpeed,
                          &InchingSpeed,
                          &ZeroVoltage,
                          &T1Gear,
                          &T1ReductionRatio,
                          &T1Diameter,
                          &T2Gear,
                          &T2ReductionRatio,
                          &T2Diameter,
                          &T3Gear,
                          &T3ReductionRatio,
                          &T3Diameter,
                          &MainServoReductionRatio,
                          &MainServoDiameter,
                          &EvennessServoReductionRatio,
                          &EvennessServoDiameter, /* 0x1020: 16..31 */
                          &RatedSpeedCalibration,
                          &StartCompCoeff,
                          &StopCompCoeff,
                          &TGCalibrationZero,
                          &TGCalibrationCeiling,
                          &TGCalibrationFloor,
                          &PresetWeight,
                          &WeightAdjustmentCoefficient,
                          &FrontCalibration,
                          &BackRollerRatedSpeed,
                          &BackRollerHighSpeed,
                          &BackRollerMediumSpeed,
                          &BackRollerCreepSpeed,
                          &BackRollerInchingSpeed,
                          &BackRollerRatedSpeedCal,
                          &BackRollerHighSpeedCal,
                          &BackRollerMediumSpeedCal,
                          &BackRollerCreepSpeedCal,
                          &BackRollerInchingSpeedCal, /* 0x1040: 32..47 */
                          &TGMonitorSwitch,
                          &TGMinDistance,
                          &TGMaxDistance,
                          &TGMinSpeed,
                          &TotalMonitorSwitch,
                          &ASMonitorSwitch,
                          &ASStopLimit,
                          &ASStopLength,
                          &CVMonitorSwitch,
                          &CVStopLimit,
                          &CVStopLength,
                          &TP1CountLimit,
                          &TP2MonitorSwitch,
                          &TP2StopLimit,
                          &CVDisplayAdjustmentFactor,
                          &CVCalibrationReferenceValue, /* 0x1060: 48..63 */
                          &FirstStageStartCompCoeff,
                          &AutoDeadzoneBase,  /* 0x1082 index 65 */
                          &AutoDeadzoneStep,  /* 0x1084 index 66 */
                          &AutoDeadzoneRange, /* 0x1086 index 67 */
                          &InchingCompCoeff,  /* 0x1088 index 68 */
                          &CreepCompCoeff,    /* 0x108A index 69 */
                          &FrontTensFixedGear,
                          &FrontTensChangeGearA /* 0x1080: 64..71 */};

// &CreepSpeedCalibration,
// &InchingSpeedCalibration,

volatile USHORT g_usLastEEPROMIndex =
    0; // 全局记录最后访问的下标（volatile避免优化）

// u16 RealTimeDraftRatio = 0;
// u16 RealTimeTG = 0;
// u16 RealTimeFWD = 0;

// static u16 *holdingVarMap[] = {
//     &RealTimeDraftRatio,   // 索引 0
//     &RealTimeTG,   // 索引 1
//     &RealTimeFWD,   // 索引 2
//     // ... 可继续添加，最大不超过 S_REG_HOLDING_NREGS - 1（注意避开只读区域）
// };

extern volatile CalibrationStatus_t g_calibration_status;
extern volatile int32_t g_speed_cal_progress;
extern volatile int32_t g_speed_cal_current_len;
extern volatile int32_t g_calibration_result;
extern volatile CalibrationType_t g_calibration_type;

/* 函数声明 */
extern void start_speed_calibration(CalibrationType_t type);
extern CalibrationStatus_t get_speed_calibration_status(void);
extern int32_t get_speed_calibration_result(void);
extern void reset_speed_calibration(void);

volatile uint8_t g_cal_current_stage = 0; // 0~4，全部完成时保持为4
volatile uint8_t g_cal_global_status =
    0; // 0空闲，1运行中，2全部完成，3零速错误，4超时错误

extern volatile u8 g_auto_deadzone_start;
extern void AutoDeadzoneStop(void);
extern uint8_t AutoDeadzoneGetState(void);
extern void AutoDeadzoneDiscardRef(void);
extern volatile uint8_t g_auto_dz_ref_valid;

extern void initialize_calibration();

/**
 * @brief 底层 EEPROM 写入辅助函数（私有）
 * @param eeprom_addr EEPROM 地址
 * @param modbus_idx  usSRegHoldEEPROMBuf 索引
 * @param value       要写入的值
 * @param target_var  需要同步的全局变量指针（可为 NULL）
 */
static void save_single_to_eeprom(u16 eeprom_addr, int modbus_idx, u16 value,
                                  u16 *target_var) {
  u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
  WriteBuffer[0] = (u8)(eeprom_addr >> 8);
  WriteBuffer[1] = (u8)(eeprom_addr);
  WriteBuffer[2] = (u8)(value & 0xFF);
  WriteBuffer[3] = (u8)(value >> 8);

  if (EepromWriteData(WriteBuffer, 4) == XST_SUCCESS) {
    usSRegHoldEEPROMBuf[modbus_idx] = value;
    if (target_var) {
      *target_var = value;
    }
    xil_printf("[Modbus] EEPROM 0x%04X 写入成功: %d\n", eeprom_addr, value);
  } else {
    xil_printf("[Modbus] EEPROM 0x%04X 写入失败\n", eeprom_addr);
  }
}

// 写入 usSRegHoldBuf 数组指定位置元素的函数
void writeSRegHoldBuf(int index, USHORT value) {
  if (index < 0 || index >= S_REG_HOLDING_NREGS) {
    //        printf("Error: Index out of bounds.\n");
    return;
  }
  usSRegHoldBuf[index] = value;
}

u16 readSRegHoldBuf(int index) {
  if (index < 0 || index >= S_REG_HOLDING_NREGS) {
    // 这里可以根据实际情况返回一个错误值，这里简单返回0
    return 0;
  }
  return usSRegHoldBuf[index];
}

// 设置特定线圈的状态
void setCoilStatus(UCHAR coilIndex, uint8_t status) {
  UCHAR byteIndex = coilIndex / 8;
  UCHAR bitIndex = coilIndex % 8;

  if (status) {
    ucSCoilBuf[byteIndex] |= (1 << bitIndex);
  } else {
    ucSCoilBuf[byteIndex] &= ~(1 << bitIndex);
  }
}

// 读取特定线圈的状态
UCHAR getCoilStatus(UCHAR coilIndex) {
  UCHAR byteIndex = coilIndex / 8;
  UCHAR bitIndex = coilIndex % 8;

  return (ucSCoilBuf[byteIndex] >> bitIndex) & 1;
}

// 优化后的函数，根据 writeAddress 赋值
void assignValue(u16 writeAddress, u16 iRegIndex) {
  // 检查 writeAddress 是否在有效范围内
  if (writeAddress >= 0x1000 && writeAddress <= 0x108E &&
      (writeAddress - 0x1000) % 2 == 0) {
    int index = (writeAddress - 0x1000) / 2;
    *targetVariables[index] = usSRegHoldEEPROMBuf[iRegIndex];
  }
}

void assignValueAll(u16 writeAddress, u16 iRegIndex, u16 value) {
  // 检查 writeAddress 是否在有效范围内
  if (writeAddress >= 0x1000 && writeAddress <= 0x108E &&
      (writeAddress - 0x1000) % 2 == 0) {
    int index = (writeAddress - 0x1000) / 2;
    usSRegHoldEEPROMBuf[iRegIndex] = value;
    *targetVariables[index] = usSRegHoldEEPROMBuf[iRegIndex];
  }
}
/**
 * Modbus slave input register callback function.
 *
 * @param pucRegBuffer input register buffer
 * @param usAddress input register address
 * @param usNRegs input register number
 *
 * @return result
 */
eMBErrorCode eMBRegInputCB(UCHAR *pucRegBuffer, USHORT usAddress,
                           USHORT usNRegs) {
  eMBErrorCode eStatus = MB_ENOERR;
  USHORT iRegIndex;
  USHORT *pusRegInputBuf;
  USHORT REG_INPUT_START;
  USHORT REG_INPUT_NREGS;
  USHORT usRegInStart;

  pusRegInputBuf = usSRegInBuf;
  REG_INPUT_START = S_REG_INPUT_START;
  REG_INPUT_NREGS = S_REG_INPUT_NREGS;
  usRegInStart = usSRegInStart;

  /* it already plus one in modbus function method. */
  usAddress--;

  if ((usAddress >= REG_INPUT_START) &&
      (usAddress + usNRegs <= REG_INPUT_START + REG_INPUT_NREGS)) {
    iRegIndex = usAddress - usRegInStart;
    while (usNRegs > 0) {
      *pucRegBuffer++ = (UCHAR)(pusRegInputBuf[iRegIndex] >> 8);
      *pucRegBuffer++ = (UCHAR)(pusRegInputBuf[iRegIndex] & 0xFF);
      iRegIndex++;
      usNRegs--;
    }
  } else {
    eStatus = MB_ENOREG;
  }

  return eStatus;
}

/**
 * Modbus slave holding register callback function.
 *
 * @param pucRegBuffer holding register buffer
 * @param usAddress holding register address
 * @param usNRegs holding register number
 * @param eMode read or write
 *
 * @return result
 */
eMBErrorCode eMBRegHoldingCB(UCHAR *pucRegBuffer, USHORT usAddress,
                             USHORT usNRegs, eMBRegisterMode eMode) {
  eMBErrorCode eStatus = MB_ENOERR;
  USHORT iRegIndex;
  USHORT *pusRegHoldingBuf;
  USHORT REG_HOLDING_START;
  USHORT REG_HOLDING_NREGS;
  USHORT usRegHoldStart;
  USHORT *pusRegHoldingEEPROMBuf;
  USHORT REG_HOLDING_EEPROM_START;
  USHORT REG_HOLDING_EEPROM_NREGS;
  USHORT usRegHoldEEPROMStart;

  pusRegHoldingBuf = usSRegHoldBuf;
  REG_HOLDING_START = S_REG_HOLDING_START;
  REG_HOLDING_NREGS = S_REG_HOLDING_NREGS;
  usRegHoldStart = usSRegHoldStart;

  pusRegHoldingEEPROMBuf = usSRegHoldEEPROMBuf;
  REG_HOLDING_EEPROM_START = S_REG_HOLDING_EEPROM_START;
  REG_HOLDING_EEPROM_NREGS = S_REG_HOLDING_EEPROM_NREGS;
  usRegHoldEEPROMStart = usSRegHoldEEPROMStart;

  /* it already plus one in modbus function method. */
  usAddress--;
  if ((usAddress >= S_REG_SPEED_CAL_START) &&
      (usAddress + usNRegs <= S_REG_SPEED_CAL_START + S_REG_SPEED_CAL_NREGS)) {

    /* 计算相对索引: 0-8 */
    iRegIndex = usAddress - S_REG_SPEED_CAL_START;

    if (eMode == MB_REG_WRITE && usAddress <= MB_REG_AUTO_DZ_REASON &&
        usAddress + usNRegs > MB_REG_AUTO_DZ_STATE)
      return MB_ENOREG;

    if (eMode == MB_REG_READ) {
      AutoDeadzoneTelemetry dz = AutoDeadzoneReadTelemetry();
      /* ----- 批量读取 ----- */
      while (usNRegs > 0) {
        USHORT usRegValue = 0;
        USHORT currentAddr = S_REG_SPEED_CAL_START + iRegIndex;

        switch (currentAddr) {
        case MB_REG_RATED_SPEED_CAL_START:
          usRegValue = 0;
          break;

          // case MB_REG_RATED_SPEED_CAL_ENABLE:
          //   usRegValue = (g_calibration_type == CALIB_TYPE_RATED &&
          //                 g_calibration_status == CALIB_RUNNING)
          //                    ? 1
          //                    : 0;
          //   break;

        case MB_REG_RATED_SPEED_CAL_STATUS: {
          UCHAR status = MB_CALIB_STATUS_IDLE;
          if (g_calibration_type == CALIB_TYPE_RATED) {
            switch (g_calibration_status) {
            case CALIB_IDLE:
              status = MB_CALIB_STATUS_IDLE;
              break;
            case CALIB_RUNNING:
              status = MB_CALIB_STATUS_RUNNING;
              break;
            case CALIB_SUCCESS:
              status = MB_CALIB_STATUS_SUCCESS;
              break;
            case CALIB_FAIL_ZERO:
              status = MB_CALIB_STATUS_FAIL_ZERO;
              break;
            case CALIB_FAIL_TIMEOUT:
            case CALIB_FAIL_SAVE:
              status = MB_CALIB_STATUS_FAIL_TIMEOUT;
              break;
            default:
              status = MB_CALIB_STATUS_IDLE;
              break;
            }
          }
          // ================================================
          // usRegValue = ((USHORT)status << 8) | progress;
          usRegValue = (USHORT)status; // 只返回状态码（低字节），高字节为0
          break;
        }
        case MB_REG_RATED_SPEED_CAL_PROGRESS: {
          UCHAR progress = 0;
          if (g_calibration_type == CALIB_TYPE_RATED &&
              g_calibration_status == CALIB_RUNNING) {
            progress = (UCHAR)g_speed_cal_progress;
          } else if (g_calibration_type == CALIB_TYPE_RATED &&
                     g_calibration_status == CALIB_SUCCESS) {
            progress = 100;
          }
          usRegValue = (USHORT)progress;
          break;
        }

        case MB_REG_HIGH_SPEED_CAL_START:
          usRegValue = 0;
          break;
        case MB_REG_HIGH_SPEED_CAL_STATUS: {
          UCHAR status = MB_CALIB_STATUS_IDLE;
          if (g_calibration_type == CALIB_TYPE_HIGH) {
            switch (g_calibration_status) {
            case CALIB_IDLE:
              status = MB_CALIB_STATUS_IDLE;
              break;
            case CALIB_RUNNING:
              status = MB_CALIB_STATUS_RUNNING;
              break;
            case CALIB_SUCCESS:
              status = MB_CALIB_STATUS_SUCCESS;
              break;
            case CALIB_FAIL_ZERO:
              status = MB_CALIB_STATUS_FAIL_ZERO;
              break;
            case CALIB_FAIL_TIMEOUT:
            case CALIB_FAIL_SAVE:
              status = MB_CALIB_STATUS_FAIL_TIMEOUT;
              break;
            default:
              status = MB_CALIB_STATUS_IDLE;
              break;
            }
          }
          // 自动保存 HIGH 标定结果
          usRegValue = (USHORT)status;
          break;
        }
        case MB_REG_HIGH_SPEED_CAL_PROGRESS: {
          UCHAR progress = 0;
          if (g_calibration_type == CALIB_TYPE_HIGH) {
            if (g_calibration_status == CALIB_RUNNING) {
              progress = (UCHAR)g_speed_cal_progress;
            } else if (g_calibration_status == CALIB_SUCCESS) {
              progress = 100;
            }
          }
          usRegValue = (USHORT)progress;
          break;
        }

        case MB_REG_MEDIUM_SPEED_CAL_START:
          usRegValue = 0;
          break;
        case MB_REG_MEDIUM_SPEED_CAL_STATUS: {
          UCHAR status = MB_CALIB_STATUS_IDLE;
          if (g_calibration_type == CALIB_TYPE_MEDIUM) {
            switch (g_calibration_status) {
            case CALIB_IDLE:
              status = MB_CALIB_STATUS_IDLE;
              break;
            case CALIB_RUNNING:
              status = MB_CALIB_STATUS_RUNNING;
              break;
            case CALIB_SUCCESS:
              status = MB_CALIB_STATUS_SUCCESS;
              break;
            case CALIB_FAIL_ZERO:
              status = MB_CALIB_STATUS_FAIL_ZERO;
              break;
            case CALIB_FAIL_TIMEOUT:
            case CALIB_FAIL_SAVE:
              status = MB_CALIB_STATUS_FAIL_TIMEOUT;
              break;
            default:
              status = MB_CALIB_STATUS_IDLE;
              break;
            }
          }
          // 自动保存 MEDIUM 标定结果
          usRegValue = (USHORT)status;
          break;
        }
        case MB_REG_MEDIUM_SPEED_CAL_PROGRESS: {
          UCHAR progress = 0;
          if (g_calibration_type == CALIB_TYPE_MEDIUM) {
            if (g_calibration_status == CALIB_RUNNING) {
              progress = (UCHAR)g_speed_cal_progress;
            } else if (g_calibration_status == CALIB_SUCCESS) {
              progress = 100;
            }
          }
          usRegValue = (USHORT)progress;
          break;
        }

        case MB_REG_CREEP_SPEED_CAL_START:
          usRegValue = 0;
          break;
        case MB_REG_CREEP_SPEED_CAL_STATUS: {
          UCHAR status = MB_CALIB_STATUS_IDLE;
          if (g_calibration_type == CALIB_TYPE_CREEP) {
            switch (g_calibration_status) {
            case CALIB_IDLE:
              status = MB_CALIB_STATUS_IDLE;
              break;
            case CALIB_RUNNING:
              status = MB_CALIB_STATUS_RUNNING;
              break;
            case CALIB_SUCCESS:
              status = MB_CALIB_STATUS_SUCCESS;
              break;
            case CALIB_FAIL_ZERO:
              status = MB_CALIB_STATUS_FAIL_ZERO;
              break;
            case CALIB_FAIL_TIMEOUT:
            case CALIB_FAIL_SAVE:
              status = MB_CALIB_STATUS_FAIL_TIMEOUT;
              break;
            default:
              status = MB_CALIB_STATUS_IDLE;
              break;
            }
          }
          // ===============================================
          usRegValue = (USHORT)status;
          break;
        }
        case MB_REG_CREEP_SPEED_CAL_PROGRESS: {
          UCHAR progress = 0;
          if (g_calibration_type == CALIB_TYPE_CREEP) {
            if (g_calibration_status == CALIB_RUNNING) {
              progress = (UCHAR)g_speed_cal_progress;
            } else if (g_calibration_status == CALIB_SUCCESS) {
              progress = 100;
            }
          }
          usRegValue = (USHORT)progress;
          break;
        }

        case MB_REG_INCHING_SPEED_CAL_START:
          usRegValue = 0;
          break;

        case MB_REG_INCHING_SPEED_CAL_STATUS: {
          UCHAR status = MB_CALIB_STATUS_IDLE;
          if (g_calibration_type == CALIB_TYPE_INCHING) {
            switch (g_calibration_status) {
            case CALIB_IDLE:
              status = MB_CALIB_STATUS_IDLE;
              break;
            case CALIB_RUNNING:
              status = MB_CALIB_STATUS_RUNNING;
              break;
            case CALIB_SUCCESS:
              status = MB_CALIB_STATUS_SUCCESS;
              break;
            case CALIB_FAIL_ZERO:
              status = MB_CALIB_STATUS_FAIL_ZERO;
              break;
            case CALIB_FAIL_TIMEOUT:
            case CALIB_FAIL_SAVE:
              status = MB_CALIB_STATUS_FAIL_TIMEOUT;
              break;
            default:
              status = MB_CALIB_STATUS_IDLE;
              break;
            }
          }
          // ===============================================
          usRegValue = (USHORT)status;
          break;
        }
        case MB_REG_INCHING_SPEED_CAL_PROGRESS: {
          UCHAR progress = 0;
          if (g_calibration_type == CALIB_TYPE_INCHING) {
            if (g_calibration_status == CALIB_RUNNING) {
              progress = (UCHAR)g_speed_cal_progress;
            } else if (g_calibration_status == CALIB_SUCCESS) {
              progress = 100;
            }
          }
          usRegValue = (USHORT)progress;
          break;
        }

        case MB_REG_WEIGHT_CAL_START:
          usRegValue = 0; // 启动寄存器只写，读返回0
          break;

        case MB_REG_WEIGHT_CAL_STATUS: // 528 （原 ENABLE 位置）
        {
          UCHAR status = MB_CALIB_STATUS_IDLE;
          switch (g_weight_cal_status) {
          case WEIGHT_CAL_IDLE:
            status = MB_CALIB_STATUS_IDLE;
            break;
          case WEIGHT_CAL_RUNNING:
            status = MB_CALIB_STATUS_RUNNING;
            break;
          case WEIGHT_CAL_SUCCESS:
            status = MB_CALIB_STATUS_SUCCESS;
            break;
          case WEIGHT_CAL_FAIL_ZERO:
            status = MB_CALIB_STATUS_FAIL_ZERO;
            break;
          case WEIGHT_CAL_FAIL_TIMEOUT:
          case WEIGHT_CAL_FAIL_SAVE:
            status = MB_CALIB_STATUS_FAIL_TIMEOUT;
            break;
          default:
            status = MB_CALIB_STATUS_IDLE;
            break;
          }
          usRegValue = (USHORT)status; // 仅返回状态码，高字节为0
          break;
        }
        case MB_REG_WEIGHT_CAL_PROGRESS: // 529 （原 STATUS 位置）
        {
          UCHAR progress = 0;
          if (g_weight_cal_status == WEIGHT_CAL_RUNNING) {
            progress = (UCHAR)g_weight_cal_progress;
          } else if (g_weight_cal_status == WEIGHT_CAL_SUCCESS) {
            progress = 100;
          }
          usRegValue = (USHORT)progress;
          break;
        }

        case MB_REG_TG_CAL_ZERO_START:
        case MB_REG_TG_CAL_CEILING_START:
        case MB_REG_TG_CAL_FLOOR_START:
          usRegValue = 0;
          break;
        case MB_REG_CAL_CURRENT_STAGE:
          // 返回当前标定段 (0=RATED, 1=HIGH, 2=MEDIUM, 3=CREEP, 4=INCHING)
          // 三段速 (2=RATED, 2=CREEP, 0=INCHING)
          // 若没有进行中，返回 0xFFFF
          usRegValue = (USHORT)g_cal_current_stage;
          break;

        case MB_REG_CAL_GLOBAL_STATUS:
          // 返回全局标定流程状态
          if (g_cal_global_status == 1) {
            // 根据当前标定状态更新全局状态
            if (g_calibration_status == CALIB_SUCCESS) {
              // 标定成功
              g_cal_current_stage++;
              if (g_cal_current_stage >= 3) { // 五段全部完成（索引0~4）
                g_cal_current_stage = 2;      // 保持为4
                g_cal_global_status = 2;      // 全部完成
              } else {
                g_cal_global_status = 0; // 空闲，等待下一段触发
              }
            } else if (g_calibration_status == CALIB_FAIL_ZERO) {
              g_cal_global_status = 3;
            } else if (g_calibration_status == CALIB_FAIL_TIMEOUT) {
              g_cal_global_status = 4;
            } else if (g_calibration_status == CALIB_IDLE) {
              // 意外空闲，重置为0
              g_cal_global_status = 0;
            }
            // 其他状态（如CALIB_RUNNING）保持不变（仍为1）
          }
          usRegValue = (USHORT)g_cal_global_status;
          break;
        case MB_REG_CAL_TOTAL_PROGRESS: {
          USHORT total = 0;
          if (g_cal_global_status == 2) { // 全部完成
            total = 100;
          } else if (g_cal_global_status == 1) { // 运行中
            int stage = g_cal_current_stage;     // 已完成阶段数（0~4）
            int progress = g_speed_cal_progress; // 当前阶段进度（0~100）
            total = (USHORT)(stage * 33 + (progress / 3));
            if (total > 100)
              total = 100;
          }
          usRegValue = total;
          break;
        }
        case MB_REG_AUTO_DZ_START:
          /* 0 = 空闲/已完成，1 = 正在搜索 */
          usRegValue = (AutoDeadzoneGetState() != 0) ? 1 : 0;
          break;
        case MB_REG_AUTO_DZ_APPLY:
          /* 0 = 无参考值，1 = 有参考值可应用 */
          usRegValue = g_auto_dz_ref_valid ? 1 : 0;
          break;
        case MB_REG_AUTO_DZ_STATE:
          usRegValue = dz.state;
          break;
        case MB_REG_AUTO_DZ_CANDIDATE:
          usRegValue = dz.candidate_mm;
          break;
        case MB_REG_AUTO_DZ_PROGRESS:
          usRegValue = dz.progress_percent;
          break;
        case MB_REG_AUTO_DZ_REASON:
          usRegValue = dz.reason;
          break;
        default:
          usRegValue = 0;
          break;
        }

        /* 写入响应缓冲区 (大端序) */
        *pucRegBuffer++ = (UCHAR)(usRegValue >> 8);
        *pucRegBuffer++ = (UCHAR)(usRegValue & 0xFF);

        iRegIndex++;
        usNRegs--;
      }
    } else {
      /* ----- 批量写入 ----- */
      while (usNRegs > 0) {
        USHORT usRegValue;
        USHORT currentAddr = S_REG_SPEED_CAL_START + iRegIndex;

        /* 解析写入值 (大端序) */
        usRegValue = *pucRegBuffer++ << 8;
        usRegValue |= *pucRegBuffer++;

        switch (currentAddr) {
        case MB_REG_RATED_SPEED_CAL_START:
          if (usRegValue == 1) {
            if (g_calibration_status != CALIB_RUNNING) {
              start_speed_calibration(CALIB_TYPE_RATED);
              g_cal_global_status = 1;
              xil_printf("[Modbus] 额定速度标定启动\r\n");
            }
          } else if (usRegValue == 0) {
            reset_speed_calibration();
            g_cal_global_status = 0;
          }
          break;
        case MB_REG_HIGH_SPEED_CAL_START:
          if (usRegValue == 1) {
            if (g_calibration_status != CALIB_RUNNING) {
              start_speed_calibration(CALIB_TYPE_HIGH);
              g_cal_global_status = 1;
              xil_printf("[Modbus] 高速标定启动\r\n");
            }
          } else if (usRegValue == 0) {
            reset_speed_calibration();
            g_cal_global_status = 0;
          }
          break;
        case MB_REG_MEDIUM_SPEED_CAL_START:
          if (usRegValue == 1) {
            if (g_calibration_status != CALIB_RUNNING) {
              start_speed_calibration(CALIB_TYPE_MEDIUM);
              g_cal_global_status = 1;
              xil_printf("[Modbus] 中速标定启动\r\n");
            }
          } else if (usRegValue == 0) {
            reset_speed_calibration();
            g_cal_global_status = 0;
          }
          break;
        case MB_REG_CREEP_SPEED_CAL_START:
          if (usRegValue == 1) {
            if (g_calibration_status != CALIB_RUNNING) {
              start_speed_calibration(CALIB_TYPE_CREEP);
              g_cal_global_status = 1;
              xil_printf("[Modbus] 蠕行速度标定启动\r\n");
            }
          } else if (usRegValue == 0) {
            reset_speed_calibration();
            g_cal_global_status = 0;
          }
          break;

        case MB_REG_INCHING_SPEED_CAL_START:
          if (usRegValue == 1) {
            if (g_calibration_status != CALIB_RUNNING) {
              start_speed_calibration(CALIB_TYPE_INCHING);
              g_cal_global_status = 1;
              xil_printf("[Modbus] 寸行速度标定启动\r\n");
            }
          } else if (usRegValue == 0) {
            reset_speed_calibration();
            g_cal_global_status = 0;
          }
          break;
        case MB_REG_WEIGHT_CAL_START:
          if (usRegValue == 1) {
            if (g_weight_cal_status != WEIGHT_CAL_RUNNING) {
              // 启动重量校准，采样长度从 weight_config.sample_length 获取
              start_weight_calibration(SampleLength);
              if (g_weight_cal_status == WEIGHT_CAL_RUNNING)
                xil_printf("[Modbus] 重量校准启动\n");
            }
          } else if (usRegValue == 0) {
            reset_weight_calibration();
            xil_printf("[Modbus] 重量校准重置\n");
          }
          break;
        case MB_REG_TG_CAL_ZERO_START:
          if (usRegValue == 1) {
            // 读取当前TG传感器值（与Web端一致）
            uint16_t tg_value = (uint16_t)Xil_In32(REG_THICK_AVG);
            // 更新全局变量
            TGCalibrationZero = tg_value;
            // 保存到EEPROM（地址0x1040，Modbus索引32）
            save_single_to_eeprom(0x1040, 32, tg_value, &TGCalibrationZero);
            // 可选：更新 current_config（但非必须，Web端会重新加载）
            // current_config.tg_zero = (int16_t)tg_value;
            xil_printf("[Modbus] TG零点标定触发，值=%d\n", tg_value);
            initialize_calibration();
          }
          break;

        case MB_REG_TG_CAL_CEILING_START:
          if (usRegValue == 1) {
            uint16_t tg_value = (uint16_t)Xil_In32(REG_THICK_AVG);
            TGCalibrationCeiling = tg_value;
            save_single_to_eeprom(0x1042, 33, tg_value, &TGCalibrationCeiling);
            xil_printf("[Modbus] TG上限标定触发，值=%d\n", tg_value);
            initialize_calibration();
          }
          break;

        case MB_REG_TG_CAL_FLOOR_START:
          if (usRegValue == 1) {
            uint16_t tg_value = (uint16_t)Xil_In32(REG_THICK_AVG);
            TGCalibrationFloor = tg_value;
            save_single_to_eeprom(0x1044, 34, tg_value, &TGCalibrationFloor);
            xil_printf("[Modbus] TG下限标定触发，值=%d\n", tg_value);
            initialize_calibration();
          }
          break;
        case MB_REG_FRONT_CAL_ZERO_START:
          if (usRegValue == 1) {
            uint16_t zero_value = g_adc_ch1_avg;
            ZeroVoltage = zero_value;
            save_single_to_eeprom(0x101E, 15, zero_value, &ZeroVoltage);
            xil_printf("[Modbus] 零点标定触发，值=%d\n", zero_value);
          }
          break;
        case MB_REG_CV_DISPLAY_CAL_START: {
          // usRegValue 为用户期望显示的 CV，单位 0.01%（例如 250 表示 2.50%）
          uint16_t targetCV = usRegValue;
          if (targetCV == 0) {
            // 写 0 可重置状态
            xil_printf("[CV Cal] Reset status\n");
            break;
          }

          // 检查原始 CV 是否有效
          if (g_raw_cv_full <= 0) {
            xil_printf("[CV Cal] Fail: raw CV invalid (%d)\n", g_raw_cv_full);
            break;
          }

          // 限幅目标 CV（0.2% ~ 12%）
          if (targetCV < 20 || targetCV > 1200) {
            xil_printf("[CV Cal] Fail: target CV out of range \n");
            break;
          }

          // 转换单位
          float target_raw = (float)targetCV;
          float raw_raw = (float)g_raw_cv_full;

          float ratio = target_raw / raw_raw;

          // 转换为千分比并保存
          // uint16_t newFactor = (uint16_t)(ratio * 1000.0f);
          float nf = ratio * 1000.0f;
          if (nf < 1.0f)
            nf = 1.0f;
          if (nf > 65535.0f)
            nf = 65535.0f;
          uint16_t newFactor = (uint16_t)(nf + 0.5f);
          CVDisplayAdjustmentFactor = newFactor;
          save_single_to_eeprom(0x107C, 62, newFactor,
                                &CVDisplayAdjustmentFactor);

          u16 ref = (g_raw_cv_full > 0) ? (u16)(g_raw_cv_full) : 0;
          CVCalibrationReferenceValue = ref;
          save_single_to_eeprom(0x107E, 63, ref, &CVCalibrationReferenceValue);

          xil_printf("[CV Cal] Success: target=%d (0.01%%), raw=%d (0.01%%), "
                     "factor=%d(0.001%%)\n",
                     targetCV, g_raw_cv_full, newFactor);
          break;
        }
        case MB_REG_WEIGHT_MEASURED_OFFSET:
          // 普通重量调节系数计算
          // 实测重量 usRegValue（单位：0.01g/5m）
          // 目标重量从 PresetWeight 获取（索引 35）
          {
            uint16_t measured = usRegValue;
            uint16_t target = PresetWeight; // 目标重量，×100
            if (target == 0 || measured == 0) {
              xil_printf("[Modbus] 目标或实测重量为零，忽略计算\n");
              break;
            }
            float fTarget = (float)target / 100.0f;
            float fMeasured = (float)measured / 100.0f;
            float ratio = fTarget / fMeasured;
            if (ratio < 0.6f || ratio > 1.5f) {
              xil_printf("[Modbus] 普通重量偏差过大 ratio=%.3f\n", ratio);
              break;
            }
            float oldCoeff = (float)WeightAdjustmentCoefficient / 1000.0f;
            float newCoeff = oldCoeff * ratio;
            if (newCoeff < 0.001f)
              newCoeff = 0.001f;
            if (newCoeff > 10.0f)
              newCoeff = 10.0f;
            uint16_t newCoeffU16 = (uint16_t)(newCoeff * 1000.0f + 0.5f);
            WeightAdjustmentCoefficient = newCoeffU16;
            usSRegHoldEEPROMBuf[36] = newCoeffU16; // 索引 36 对应调节系数

            // 写入 EEPROM 地址 0x1048
            u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
            WriteBuffer[0] = 0x10;
            WriteBuffer[1] = 0x48;
            WriteBuffer[2] = (uint8_t)(newCoeffU16 & 0xFF);
            WriteBuffer[3] = (uint8_t)(newCoeffU16 >> 8);
            if (EepromWriteData(WriteBuffer, 4) == XST_SUCCESS) {
              xil_printf("[Modbus] 普通重量系数更新：%d → %d\n", measured,
                         newCoeffU16);
            } else {
              xil_printf("[Modbus] EEPROM 写入失败（0x1048）\n");
            }
          }
          break;
        case MB_REG_WEIGHT_FIRST_STAGE_START_MEAS_OFFSET:
          // 第一段启动调节系数计算，逻辑同启动段 StartCompCoeff
          {
            uint16_t measured = usRegValue;
            uint16_t target = PresetWeight;
            if (target == 0 || measured == 0)
              break;

            float fTarget = (float)target / 100.0f;
            float fMeasured = (float)measured / 100.0f;
            float ratio = fMeasured / fTarget;

            if (ratio < 0.6f || ratio > 1.5f) {
              xil_printf("[Modbus] 第一段启动重量偏差过大");
              break;
            }

            float oldCoeff = (float)FirstStageStartCompCoeff / 1000.0f;
            float newCoeff = oldCoeff * ratio;

            if (newCoeff < 0.001f)
              newCoeff = 0.001f;
            if (newCoeff > 10.0f)
              newCoeff = 10.0f;

            uint16_t newCoeffU16 = (uint16_t)(newCoeff * 1000.0f + 0.5f);

            FirstStageStartCompCoeff = newCoeffU16;
            usSRegHoldEEPROMBuf[64] = newCoeffU16; // 索引 64 对应地址 0x1080

            // 写入 EEPROM 地址 0x1080
            u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
            WriteBuffer[0] = 0x10;
            WriteBuffer[1] = 0x80;
            WriteBuffer[2] = (uint8_t)(newCoeffU16 & 0xFF);
            WriteBuffer[3] = (uint8_t)(newCoeffU16 >> 8);

            if (EepromWriteData(WriteBuffer, 4) == XST_SUCCESS) {
              xil_printf("[Modbus] 第一段启动系数更新：→ %d\n", newCoeffU16);
            } else {
              xil_printf("[Modbus] EEPROM 写入失败（0x1080）\n");
            }
          }
          break;
        case MB_REG_WEIGHT_START_MEAS_OFFSET:
          // 启动段调节系数计算
          {
            uint16_t measured = usRegValue;
            uint16_t target = PresetWeight;
            if (target == 0 || measured == 0)
              break;
            float fTarget = (float)target / 100.0f;
            float fMeasured = (float)measured / 100.0f;
            float ratio = fMeasured / fTarget;
            if (ratio < 0.6f || ratio > 1.5f) {
              xil_printf("[Modbus] 启动段重量偏差过大 ratio=%.3f\n", ratio);
              break;
            }
            float oldCoeff = (float)StartCompCoeff / 1000.0f;
            float newCoeff = oldCoeff * ratio;
            if (newCoeff < 0.001f)
              newCoeff = 0.001f;
            if (newCoeff > 10.0f)
              newCoeff = 10.0f;
            uint16_t newCoeffU16 = (uint16_t)(newCoeff * 1000.0f + 0.5f);
            StartCompCoeff = newCoeffU16;
            usSRegHoldEEPROMBuf[30] = newCoeffU16; // 索引 30

            // 写入 EEPROM 地址 0x103C
            u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
            WriteBuffer[0] = 0x10;
            WriteBuffer[1] = 0x3C;
            WriteBuffer[2] = (uint8_t)(newCoeffU16 & 0xFF);
            WriteBuffer[3] = (uint8_t)(newCoeffU16 >> 8);
            if (EepromWriteData(WriteBuffer, 4) == XST_SUCCESS) {
              xil_printf("[Modbus] 启动段系数更新：%.3f → %.3f\n", oldCoeff,
                         newCoeff);
            } else {
              xil_printf("[Modbus] EEPROM 写入失败（0x103C）\n");
            }
          }
          break;

        case MB_REG_WEIGHT_STOP_MEAS_OFFSET:
          // 停止段调节系数计算
          {
            uint16_t measured = usRegValue;
            uint16_t target = PresetWeight;
            if (target == 0 || measured == 0)
              break;
            float fTarget = (float)target / 100.0f;
            float fMeasured = (float)measured / 100.0f;
            float ratio = fMeasured / fTarget;
            if (ratio < 0.6f || ratio > 1.5f) {
              xil_printf("[Modbus] 停止段重量偏差过大 ratio=%.3f\n", ratio);
              break;
            }
            float oldCoeff = (float)StopCompCoeff / 1000.0f;
            float newCoeff = oldCoeff * ratio;
            if (newCoeff < 0.001f)
              newCoeff = 0.001f;
            if (newCoeff > 10.0f)
              newCoeff = 10.0f;
            uint16_t newCoeffU16 = (uint16_t)(newCoeff * 1000.0f + 0.5f);
            StopCompCoeff = newCoeffU16;
            usSRegHoldEEPROMBuf[31] = newCoeffU16; // 索引 31

            // 写入 EEPROM 地址 0x103E
            u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
            WriteBuffer[0] = 0x10;
            WriteBuffer[1] = 0x3E;
            WriteBuffer[2] = (uint8_t)(newCoeffU16 & 0xFF);
            WriteBuffer[3] = (uint8_t)(newCoeffU16 >> 8);
            if (EepromWriteData(WriteBuffer, 4) == XST_SUCCESS) {
              xil_printf("[Modbus] 停止段系数更新：%.3f → %.3f\n", oldCoeff,
                         newCoeff);
            } else {
              xil_printf("[Modbus] EEPROM 写入失败（0x103E）\n");
            }
          }
          break;
        case MB_REG_WEIGHT_INCHING_MEAS_OFFSET:
          /* 寸行段调节系数计算（参考停止段逻辑）
           *   measured : 实测重量（0.01 g/5m）
           *   target   : PresetWeight
           *   方向：实测偏重(measured>target) → 系数增大（牵伸加大）
           */
          {
            uint16_t measured = usRegValue;
            uint16_t target = PresetWeight;
            if (measured == 0) {
              save_single_to_eeprom(0x1088, 68, 1000, &InchingCompCoeff);
              break;
            }
            if (target == 0)
              break;

            float fTarget = (float)target / 100.0f;
            float fMeasured = (float)measured / 100.0f;
            float ratio = fMeasured / fTarget;

            if (ratio < 0.6f || ratio > 1.5f) {
              xil_printf("[Modbus] 寸行段重量偏差过大 ratio=%.3f\n", ratio);
              break;
            }

            float oldCoeff = (float)InchingCompCoeff / 1000.0f;
            float newCoeff = oldCoeff * ratio;
            if (newCoeff < 0.001f)
              newCoeff = 0.001f;
            if (newCoeff > 10.0f)
              newCoeff = 10.0f;

            uint16_t newCoeffU16 = (uint16_t)(newCoeff * 1000.0f + 0.5f);
            InchingCompCoeff = newCoeffU16;
            usSRegHoldEEPROMBuf[68] = newCoeffU16; /* EEPROM 索引 68 → 0x1088 */

            u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
            WriteBuffer[0] = 0x10;
            WriteBuffer[1] = 0x88;
            WriteBuffer[2] = (uint8_t)(newCoeffU16 & 0xFF);
            WriteBuffer[3] = (uint8_t)(newCoeffU16 >> 8);
            if (EepromWriteData(WriteBuffer, 4) == XST_SUCCESS) {
              xil_printf("[Modbus] 寸行段系数更新：%.3f → %.3f\n", oldCoeff,
                         newCoeff);
            } else {
              xil_printf("[Modbus] EEPROM 写入失败（0x1088）\n");
            }
          }
          break;

        case MB_REG_WEIGHT_CREEP_MEAS_OFFSET:
          /* 低速段调节系数计算（参考停止段逻辑） */
          {
            uint16_t measured = usRegValue;
            uint16_t target = PresetWeight;
            if (measured == 0) {
              save_single_to_eeprom(0x108A, 69, 1000, &CreepCompCoeff);
              break;
            }
            if (target == 0)
              break;

            float fTarget = (float)target / 100.0f;
            float fMeasured = (float)measured / 100.0f;
            float ratio = fMeasured / fTarget;

            if (ratio < 0.6f || ratio > 1.5f) {
              xil_printf("[Modbus] 低速段重量偏差过大 ratio=%.3f\n", ratio);
              break;
            }

            float oldCoeff = (float)CreepCompCoeff / 1000.0f;
            float newCoeff = oldCoeff * ratio;
            if (newCoeff < 0.001f)
              newCoeff = 0.001f;
            if (newCoeff > 10.0f)
              newCoeff = 10.0f;

            uint16_t newCoeffU16 = (uint16_t)(newCoeff * 1000.0f + 0.5f);
            CreepCompCoeff = newCoeffU16;
            usSRegHoldEEPROMBuf[69] = newCoeffU16; /* EEPROM 索引 69 → 0x108A */

            u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
            WriteBuffer[0] = 0x10;
            WriteBuffer[1] = 0x8A;
            WriteBuffer[2] = (uint8_t)(newCoeffU16 & 0xFF);
            WriteBuffer[3] = (uint8_t)(newCoeffU16 >> 8);
            if (EepromWriteData(WriteBuffer, 4) == XST_SUCCESS) {
              xil_printf("[Modbus] 低速段系数更新：%.3f → %.3f\n", oldCoeff,
                         newCoeff);
            } else {
              xil_printf("[Modbus] EEPROM 写入失败（0x108A）\n");
            }
          }
          break;
        case MB_REG_AUTO_DZ_START:
          if (usRegValue == 1) {
            g_auto_deadzone_start = 1;
            xil_printf("[Modbus] 自动死区搜索：启动请求\n");
          } else if (usRegValue == 0) {
            AutoDeadzoneStop();
            xil_printf("[Modbus] 自动死区搜索：停止\n");
          }
          break;
        case MB_REG_AUTO_DZ_APPLY:
          if (usRegValue == 1) {
            if (!AutoDeadzoneApply()) return MB_EIO;
          } else if (usRegValue == 0) {
            AutoDeadzoneDiscardRef();
            xil_printf("[Modbus] 自动死区搜索：用户放弃参考值（不写入死区）\n");
          }
          break;
        /* 只读寄存器，忽略写入 */
        case MB_REG_RATED_SPEED_CAL_STATUS:
        case MB_REG_CREEP_SPEED_CAL_STATUS:
        case MB_REG_INCHING_SPEED_CAL_STATUS:
        default:
          /* 不做任何处理 */
          break;
        }

        iRegIndex++;
        usNRegs--;
      }
    }

    return eStatus;
  } else if ((usAddress >= REG_HOLDING_START) &&
             (usAddress + usNRegs <= REG_HOLDING_START + REG_HOLDING_NREGS)) {
    // ***** 先判断是否命中实时数据只读区 *****
    if ((usAddress >= REG_HOLDING_REALTIME_START) &&
        (usAddress + usNRegs <=
         REG_HOLDING_REALTIME_START + REG_HOLDING_REALTIME_NREGS)) {
      // 实时数据区只读，拒绝写入
      if (eMode == MB_REG_WRITE) {
        return MB_EINVAL;
      }

      // 读取实时数据（按32位变量拆成两个16位寄存器）
      int iRegIndex = usAddress - REG_HOLDING_REALTIME_START;
      int remaining = usNRegs;
      while (remaining--) {
        int32_t *pVar = NULL;
        switch (iRegIndex / 2) {
        case 0:
          pVar = (int32_t *)&g_cv_1m;
          break;
        case 1:
          pVar = (int32_t *)&g_cv_5m;
          break;
        case 2:
          pVar = (int32_t *)&g_cv_10m;
          break;
        case 3:
          pVar = (int32_t *)&g_cv_100m_sliding;
          break;
        case 4:
          pVar = (int32_t *)&g_a_1m;
          break;
        case 5:
          pVar = (int32_t *)&g_a_5m;
          break;
        case 6:
          pVar = (int32_t *)&g_a_10m;
          break;
        case 7:
          pVar = (int32_t *)&g_a_100m_sliding;
          break;
        case 8:
          pVar = (int32_t *)&g_raw_cv_full;
          break;
        default:
          pVar = NULL;
          break;
        }
        USHORT regVal = 0;
        if (pVar) {
          if ((iRegIndex % 2) == 0) // 高16位
            regVal = (USHORT)((*pVar) >> 16);
          else // 低16位
            regVal = (USHORT)((*pVar) & 0xFFFF);
        }
        *pucRegBuffer++ = (UCHAR)(regVal >> 8);
        *pucRegBuffer++ = (UCHAR)(regVal & 0xFF);
        iRegIndex++;
      }
      return MB_ENOERR;
    }
    iRegIndex = usAddress - usRegHoldStart;
    switch (eMode) {
    /* read current register values from the protocol stack. */
    case MB_REG_READ:
      while (usNRegs > 0) {
        *pucRegBuffer++ = (UCHAR)(pusRegHoldingBuf[iRegIndex] >> 8);
        *pucRegBuffer++ = (UCHAR)(pusRegHoldingBuf[iRegIndex] & 0xFF);
        iRegIndex++;
        usNRegs--;
      }
      break;

    /* write current register values with new values from the protocol stack. */
    case MB_REG_WRITE:
      while (usNRegs > 0) {
        pusRegHoldingBuf[iRegIndex] = *pucRegBuffer++ << 8;
        pusRegHoldingBuf[iRegIndex] |= *pucRegBuffer++;
        iRegIndex++;
        usNRegs--;
      }
      break;
    }
  } else if ((usAddress >= REG_HOLDING_EEPROM_START) &&
             (usAddress + usNRegs <=
              REG_HOLDING_EEPROM_START + REG_HOLDING_EEPROM_NREGS)) {
    iRegIndex = usAddress - usRegHoldEEPROMStart;
    // 新增：记录当前访问的下标（每次操作都更新）
    g_usLastEEPROMIndex = iRegIndex;
    switch (eMode) {
    /* read current register values from the protocol stack. */
    case MB_REG_READ:
      while (usNRegs > 0) {
        /* The switches report the live state, including temporary calibration inhibits. */
        u16 value = pusRegHoldingEEPROMBuf[iRegIndex];
        if (iRegIndex == 0U) value = StateQuantity;
        if (iRegIndex == 52U) value = TotalMonitorSwitch;
        *pucRegBuffer++ = (UCHAR)(value >> 8);
        *pucRegBuffer++ = (UCHAR)(value & 0xFF);
        g_usLastEEPROMIndex = iRegIndex; // 同步更新最后下标
        iRegIndex++;
        usNRegs--;
      }
      break;

    /* write current register values with new values from the protocol stack. */
    case MB_REG_WRITE:
      while (usNRegs > 0) {
        u16 value = (u16)*pucRegBuffer++ << 8;
        value |= *pucRegBuffer++;
        if (iRegIndex == 0U && (value & 1U) && g_calibration_status == CALIB_RUNNING)
          return MB_ETIMEDOUT;
        if (iRegIndex == 52U && value != 0U && g_weight_cal_status == WEIGHT_CAL_RUNNING)
          return MB_ETIMEDOUT;
        u16 writeAddress = 0x1000 + iRegIndex * 2;
        u8 buffer[] = {(u8)(writeAddress >> 8), (u8)writeAddress, (u8)value, (u8)(value >> 8)};
        if (EepromWriteData(buffer, sizeof(buffer)) != XST_SUCCESS) return MB_EIO;
        assignValueAll(writeAddress, iRegIndex, value);
        g_usLastEEPROMIndex = iRegIndex;
        iRegIndex++;
        usNRegs--;
      }
      break;
    }
  } else if ((usAddress >= S_REG_SPECTRUM_START) &&
             (usAddress + usNRegs <=
              S_REG_SPECTRUM_START + S_REG_SPECTRUM_NREGS)) {

    /* 波谱数据只读 */
    if (eMode == MB_REG_WRITE) {
      eStatus = MB_EINVAL;
      return eStatus;
    }

    /* 计算通道索引: 0-54 */
    iRegIndex = usAddress - S_REG_SPECTRUM_START;

    while (usNRegs > 0) {
      if (iRegIndex < 55) {
        /*
         * FPGA数据格式: {8'd0, spectrum_amp[15:0], channel[7:0]}
         * 提取中间16位幅值: (g_spectrum_data[i] >> 8) & 0xFFFF
         */
        u32 raw_data = g_spectrum_data[iRegIndex];
        USHORT amplitude = (USHORT)((raw_data >> 8) & 0xFFFF);

        *pucRegBuffer++ = (UCHAR)(amplitude >> 8);   /* 幅值高字节 */
        *pucRegBuffer++ = (UCHAR)(amplitude & 0xFF); /* 幅值低字节 */
      } else {
        /* 超出范围补0 */
        *pucRegBuffer++ = 0;
        *pucRegBuffer++ = 0;
      }

      iRegIndex++;
      usNRegs--;
    }
  }
  // ====== CV历史只读 ======
  else if ((usAddress >= S_REG_CV_HISTORY_START) &&
           (usAddress + usNRegs <=
            S_REG_CV_HISTORY_START + S_REG_CV_HISTORY_NREGS)) {
    if (eMode == MB_REG_WRITE) {
      return MB_EINVAL; // 只读
    }

    int offset = usAddress - S_REG_CV_HISTORY_START; // 0~99
    for (int i = 0; i < usNRegs; i++) {
      // 地址递增：0 对应最旧数据，99 对应最新数据
      int realIdx = (g_history_idx + offset) % HISTORY_SIZE;
      uint16_t val = g_cv_history[realIdx];
      *pucRegBuffer++ = (UCHAR)(val >> 8);
      *pucRegBuffer++ = (UCHAR)(val & 0xFF);
      offset++;
    }
    return MB_ENOERR;
  } else if ((usAddress >= S_REG_CV_HISTORY_1M_START) &&
             (usAddress + usNRegs <=
              S_REG_CV_HISTORY_1M_START + S_REG_CV_HISTORY_1M_NREGS)) {
    if (eMode == MB_REG_WRITE)
      return MB_EINVAL;
    int offset = usAddress - S_REG_CV_HISTORY_1M_START;
    for (int i = 0; i < usNRegs; i++) {
      int realIdx = (g_history_idx_1m + offset) % HISTORY_SIZE;
      uint16_t val = g_cv_history_1m[realIdx];
      *pucRegBuffer++ = (uint8_t)(val >> 8);
      *pucRegBuffer++ = (uint8_t)(val & 0xFF);
      offset++;
    }
    return MB_ENOERR;
  } else if ((usAddress >= S_REG_CV_HISTORY_5M_START) &&
             (usAddress + usNRegs <=
              S_REG_CV_HISTORY_5M_START + S_REG_CV_HISTORY_5M_NREGS)) {
    if (eMode == MB_REG_WRITE)
      return MB_EINVAL;
    int offset = usAddress - S_REG_CV_HISTORY_5M_START;
    for (int i = 0; i < usNRegs; i++) {
      int realIdx = (g_history_idx_5m + offset) % HISTORY_SIZE;
      uint16_t val = g_cv_history_5m[realIdx];
      *pucRegBuffer++ = (uint8_t)(val >> 8);
      *pucRegBuffer++ = (uint8_t)(val & 0xFF);
      offset++;
    }
    return MB_ENOERR;
  } else if ((usAddress >= S_REG_CV_HISTORY_10M_START) &&
             (usAddress + usNRegs <=
              S_REG_CV_HISTORY_10M_START + S_REG_CV_HISTORY_10M_NREGS)) {
    if (eMode == MB_REG_WRITE)
      return MB_EINVAL;
    int offset = usAddress - S_REG_CV_HISTORY_10M_START;
    for (int i = 0; i < usNRegs; i++) {
      int realIdx = (g_history_idx_10m + offset) % HISTORY_SIZE;
      uint16_t val = g_cv_history_10m[realIdx];
      *pucRegBuffer++ = (uint8_t)(val >> 8);
      *pucRegBuffer++ = (uint8_t)(val & 0xFF);
      offset++;
    }
    return MB_ENOERR;
  }

  // ====== AS历史只读 ======
  else if ((usAddress >= S_REG_AS_HISTORY_START) &&
           (usAddress + usNRegs <=
            S_REG_AS_HISTORY_START + S_REG_AS_HISTORY_NREGS)) {
    if (eMode == MB_REG_WRITE) {
      return MB_EINVAL; // 只读
    }

    int offset = usAddress - S_REG_AS_HISTORY_START; // 0~99
    for (int i = 0; i < usNRegs; i++) {
      int realIdx = (g_history_idx + offset) % HISTORY_SIZE;
      int16_t val = g_a_history[realIdx];
      uint16_t regVal = (uint16_t)val; // 补码直接发送
      *pucRegBuffer++ = (UCHAR)(regVal >> 8);
      *pucRegBuffer++ = (UCHAR)(regVal & 0xFF);
      offset++;
    }
    return MB_ENOERR;
  } else if ((usAddress >= S_REG_AS_HISTORY_5M_START) &&
             (usAddress + usNRegs <=
              S_REG_AS_HISTORY_5M_START + S_REG_AS_HISTORY_5M_NREGS)) {
    if (eMode == MB_REG_WRITE)
      return MB_EINVAL;
    int offset = usAddress - S_REG_AS_HISTORY_5M_START;
    for (int i = 0; i < usNRegs; i++) {
      int realIdx = (g_history_idx_a5m + offset) % HISTORY_SIZE;
      int16_t val = g_a_history_5m[realIdx];
      uint16_t regVal = (uint16_t)val; // 直接发送补码
      *pucRegBuffer++ = (uint8_t)(regVal >> 8);
      *pucRegBuffer++ = (uint8_t)(regVal & 0xFF);
      offset++;
    }
    return MB_ENOERR;
  } else {
    eStatus = MB_ENOREG;
  }
  return eStatus;
}

/**
 * Modbus slave coils callback function.
 *
 * @param pucRegBuffer coils buffer
 * @param usAddress coils address
 * @param usNCoils coils number
 * @param eMode read or write
 *
 * @return result
 */
eMBErrorCode eMBRegCoilsCB(UCHAR *pucRegBuffer, USHORT usAddress,
                           USHORT usNCoils, eMBRegisterMode eMode) {
  eMBErrorCode eStatus = MB_ENOERR;
  USHORT iRegIndex, iRegBitIndex, iNReg;
  UCHAR *pucCoilBuf;
  USHORT COIL_START;
  USHORT COIL_NCOILS;
  USHORT usCoilStart;
  iNReg = usNCoils / 8 + 1;

  pucCoilBuf = ucSCoilBuf;
  COIL_START = S_COIL_START;
  COIL_NCOILS = S_COIL_NCOILS;
  usCoilStart = usSCoilStart;

  /* it already plus one in modbus function method. */
  usAddress--;

  if ((usAddress >= COIL_START) &&
      (usAddress + usNCoils <= COIL_START + COIL_NCOILS)) {
    iRegIndex = (USHORT)(usAddress - usCoilStart) / 8;
    iRegBitIndex = (USHORT)(usAddress - usCoilStart) % 8;
    switch (eMode) {
    /* read current coil values from the protocol stack. */
    case MB_REG_READ:
      while (iNReg > 0) {
        *pucRegBuffer++ =
            xMBUtilGetBits(&pucCoilBuf[iRegIndex++], iRegBitIndex, 8);
        iNReg--;
      }
      pucRegBuffer--;
      /* last coils */
      usNCoils = usNCoils % 8;
      /* filling zero to high bit */
      *pucRegBuffer = *pucRegBuffer << (8 - usNCoils);
      *pucRegBuffer = *pucRegBuffer >> (8 - usNCoils);
      break;

      /* write current coil values with new values from the protocol stack. */
    case MB_REG_WRITE:
      while (iNReg > 1) {
        xMBUtilSetBits(&pucCoilBuf[iRegIndex++], iRegBitIndex, 8,
                       *pucRegBuffer++);
        iNReg--;
      }
      /* last coils */
      usNCoils = usNCoils % 8;
      /* xMBUtilSetBits has bug when ucNBits is zero */
      if (usNCoils != 0) {
        xMBUtilSetBits(&pucCoilBuf[iRegIndex++], iRegBitIndex, usNCoils,
                       *pucRegBuffer++);
      }
      break;
    }
  } else {
    eStatus = MB_ENOREG;
  }
  return eStatus;
}

/**
 * Modbus slave discrete callback function.
 *
 * @param pucRegBuffer discrete buffer
 * @param usAddress discrete address
 * @param usNDiscrete discrete number
 *
 * @return result
 */
eMBErrorCode eMBRegDiscreteCB(UCHAR *pucRegBuffer, USHORT usAddress,
                              USHORT usNDiscrete) {
  eMBErrorCode eStatus = MB_ENOERR;
  USHORT iRegIndex, iRegBitIndex, iNReg;
  UCHAR *pucDiscreteInputBuf;
  USHORT DISCRETE_INPUT_START;
  USHORT DISCRETE_INPUT_NDISCRETES;
  USHORT usDiscreteInputStart;
  iNReg = usNDiscrete / 8 + 1;

  pucDiscreteInputBuf = ucSDiscInBuf;
  DISCRETE_INPUT_START = S_DISCRETE_INPUT_START;
  DISCRETE_INPUT_NDISCRETES = S_DISCRETE_INPUT_NDISCRETES;
  usDiscreteInputStart = usSDiscInStart;

  /* it already plus one in modbus function method. */
  usAddress--;

  if ((usAddress >= DISCRETE_INPUT_START) &&
      (usAddress + usNDiscrete <=
       DISCRETE_INPUT_START + DISCRETE_INPUT_NDISCRETES)) {
    iRegIndex = (USHORT)(usAddress - usDiscreteInputStart) / 8;
    iRegBitIndex = (USHORT)(usAddress - usDiscreteInputStart) % 8;

    while (iNReg > 0) {
      *pucRegBuffer++ =
          xMBUtilGetBits(&pucDiscreteInputBuf[iRegIndex++], iRegBitIndex, 8);
      iNReg--;
    }
    pucRegBuffer--;
    /* last discrete */
    usNDiscrete = usNDiscrete % 8;
    /* filling zero to high bit */
    *pucRegBuffer = *pucRegBuffer << (8 - usNDiscrete);
    *pucRegBuffer = *pucRegBuffer >> (8 - usNDiscrete);
  } else {
    eStatus = MB_ENOREG;
  }

  return eStatus;
}
