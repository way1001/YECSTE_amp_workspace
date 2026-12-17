/*
 * This source file is part of the EtherCAT Slave Stack Code licensed by
 * Beckhoff Automation GmbH & Co KG, 33415 Verl, Germany. The corresponding
 * license agreement applies. This hint shall not be removed.
 */

/**
\addtogroup appl appl
@{
*/

/**
\file appl.c
\brief Implementation
 Created with SSC Tool application parser 1.6.3.0
\version 0.0.0.1
*/

/*-----------------------------------------------------------------------------------------
------
------    Includes
------
-----------------------------------------------------------------------------------------*/
#include "ecat_def.h"

#include "cpu1_adc_input.h"
#include "cpu1_control_runtime.h"
#include "applInterface.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <xil_types.h>

#define _APPL_ 1
#include "appl.h"
#undef _APPL_

#include "position_fifo.h"
#include "time_utils.h"
#include "cpu1_profile.h"
#include <xil_io.h>
extern volatile float g_cpu1_primary_velocity_p;
extern volatile float g_cpu1_primary_velocity_s;
extern volatile PositionFIFO *g_pPositionFIFO;

/* CPU1 owns these states; keep the SSC application names local to this file. */
typedef Cpu1AlarmState AlarmStatus_t;
extern Cpu1AlarmState g_alarm_status;
#define g_calibration_status       g_cpu1_calibration_status
#define g_calibration_type         g_cpu1_calibration_type
#define g_calibration_sum          g_cpu1_calibration_sum
#define g_calibration_speed_sum    g_cpu1_calibration_speed_sum
#define g_calibration_count        g_cpu1_calibration_count
#define g_calibration_result       g_cpu1_calibration_result
#define g_calibration_voltage      g_cpu1_calibration_voltage
#define g_calibration_speed        g_cpu1_calibration_speed
#define g_speed_cal_current_len    g_cpu1_speed_cal_current_len
#define g_speed_cal_progress       g_cpu1_speed_cal_progress
#define CALIB_RUNNING              CPU1_CALIB_RUNNING
#define CALIB_SUCCESS              CPU1_CALIB_SUCCESS
#define CALIB_FAIL_ZERO            CPU1_CALIB_FAIL_ZERO
#define CALIB_FAIL_TIMEOUT         CPU1_CALIB_FAIL_TIMEOUT
#define CALIB_TYPE_RATED            CPU1_CALIB_TYPE_RATED
#define CALIB_TYPE_HIGH             CPU1_CALIB_TYPE_HIGH
#define CALIB_TYPE_MEDIUM           CPU1_CALIB_TYPE_MEDIUM
#define CALIB_TYPE_CREEP            CPU1_CALIB_TYPE_CREEP
#define CALIB_TYPE_INCHING          CPU1_CALIB_TYPE_INCHING
/* CPU1 build: Modbus is supplied through the snapshot adapter. */
/* CPU1-only replacement for Modbus realtime register macros. */
static volatile unsigned short cpu1_realtime_regs[16];
#define RealTimeDraftRatio  g_cpu1_realtime_draft_ratio
#define RealTimeTG          cpu1_realtime_regs[1]
#define RealTimeDValue      g_cpu1_realtime_d_value
#define RealTimeTGDistance  g_cpu1_tg_measured_um
#define RealTimeAlarmStatus cpu1_realtime_regs[5]

#define COMP_X_LIMIT 0.76f
#define COMP_MIN_SPEED_RATIO 0.002f
#define ACC_THRESHOLD 500.0f // 加速度阈值 (mm/s²)，只有超过此值才视为变速
#define ACC_INTERVAL_MS 20
#define ACC_HYS 400.0f

#define MM_PER_PULSE (54 * 3.1415926535f / 2048)

extern u16 RearDraft, TotalDraftMultiple, DeadZoneLength, MagnificationRatio,
    StateQuantity, TRollersTratio, TRollersDiameter, MainRollersDiameter;
extern u16 ConvexRollerCalibrationZero, ConvexRollerCalibrationCeiling,
    ConvexRollerCalibrationFloor, CalibrationLength;
extern u16 TGCalibrationZero, TGCalibrationCeiling, TGCalibrationFloor,
    WeightAdjustmentCoefficient;
extern u16 RatedSpeedCalibration, CreepSpeedCalibration,
    InchingSpeedCalibration, RatedSpeed, CreepSpeed, InchingSpeed;
extern u16 T1Diameter, T2Diameter;
extern u16 StartCompCoeff, StopCompCoeff, FirstStageStartCompCoeff;
extern u16 InchingCompCoeff, CreepCompCoeff;

extern u16 TGMinSpeed, DValue;

extern float upper_slope;
extern float upper_intercept;
extern float lower_slope;
extern float lower_intercept;

extern float g_front_tension_ratio;

extern uint32_t g_cpu1_quality_alarm_bits;
int16_t g_cpu1_realtime_d_value;
uint16_t g_cpu1_realtime_draft_ratio;
uint16_t g_cpu1_tg_measured_um;
extern volatile int32_t g_d_alarm_value;

volatile float s_ecatOutputThickness = 0;
volatile float g_outputThickness = 0;

const float GearRatio = (61.0f / 59.0f) * (48.0f / 30.0f);

/*--------------------------------------------------------------------------------------
------
------    local types and defines
------
--------------------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------------------
------
------    local variables and constants
------
-----------------------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------------------
------
------    application specific functions
------
-----------------------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------------------
------
------    generic functions
------
-----------------------------------------------------------------------------------------*/

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief    The function is called when an error state was acknowledged by the
 master

*////////////////////////////////////////////////////////////////////////////////////////

void APPL_AckErrorInd(UINT16 stateTrans) {}

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return    AL Status Code (see ecatslv.h ALSTATUSCODE_....)

 \brief    The function is called in the state transition from INIT to PREOP
 when all general settings were checked to start the mailbox handler. This
 function informs the application about the state transition, the application
 can refuse the state transition when returning an AL Status error code. The
 return code NOERROR_INWORK can be used, if the application cannot confirm the
 state transition immediately, in that case this function will be called
 cyclically until a value unequal NOERROR_INWORK is returned

*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StartMailboxHandler(void) { return ALSTATUSCODE_NOERROR; }

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return     0, NOERROR_INWORK

 \brief    The function is called in the state transition from PREEOP to INIT
             to stop the mailbox handler. This functions informs the application
             about the state transition, the application cannot refuse
             the state transition.

*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StopMailboxHandler(void) { return ALSTATUSCODE_NOERROR; }

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \param    pIntMask    pointer to the AL Event Mask which will be written to the
 AL event Mask register (0x204) when this function is succeeded. The event mask
 can be adapted in this function \return    AL Status Code (see ecatslv.h
 ALSTATUSCODE_....)

 \brief    The function is called in the state transition from PREOP to SAFEOP
 when all general settings were checked to start the input handler. This
 function informs the application about the state transition, the application
 can refuse the state transition when returning an AL Status error code. The
 return code NOERROR_INWORK can be used, if the application cannot confirm the
 state transition immediately, in that case the application need to be complete
           the transition by calling ECAT_StateChange.
*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StartInputHandler(UINT16 *pIntMask) { return ALSTATUSCODE_NOERROR; }

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return     0, NOERROR_INWORK

 \brief    The function is called in the state transition from SAFEOP to PREEOP
             to stop the input handler. This functions informs the application
             about the state transition, the application cannot refuse
             the state transition.

*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StopInputHandler(void) { return ALSTATUSCODE_NOERROR; }

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return    AL Status Code (see ecatslv.h ALSTATUSCODE_....)

 \brief    The function is called in the state transition from SAFEOP to OP when
             all general settings were checked to start the output handler. This
 function informs the application about the state transition, the application
 can refuse the state transition when returning an AL Status error code. The
 return code NOERROR_INWORK can be used, if the application cannot confirm the
 state transition immediately, in that case the application need to be complete
           the transition by calling ECAT_StateChange.
*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StartOutputHandler(void) { return ALSTATUSCODE_NOERROR; }

/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return     0, NOERROR_INWORK

 \brief    The function is called in the state transition from OP to SAFEOP
             to stop the output handler. This functions informs the application
             about the state transition, the application cannot refuse
             the state transition.

*////////////////////////////////////////////////////////////////////////////////////////

UINT16 APPL_StopOutputHandler(void) { return ALSTATUSCODE_NOERROR; }

/////////////////////////////////////////////////////////////////////////////////////////
/**
\return     0(ALSTATUSCODE_NOERROR), NOERROR_INWORK
\param      pInputSize  pointer to save the input process data length
\param      pOutputSize  pointer to save the output process data length

\brief    This function calculates the process data sizes from the actual
SM-PDO-Assign and PDO mapping
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 APPL_GenerateMapping(UINT16 *pInputSize, UINT16 *pOutputSize) {
  UINT16 result = ALSTATUSCODE_NOERROR;
  UINT16 InputSize = 0;
  UINT16 OutputSize = 0;

#if COE_SUPPORTED
  UINT16 PDOAssignEntryCnt = 0;
  OBJCONST TOBJECT OBJMEM *pPDO = NULL;
  UINT16 PDOSubindex0 = 0;
  UINT32 *pPDOEntry = NULL;
  UINT16 PDOEntryCnt = 0;

#if MAX_PD_OUTPUT_SIZE > 0
  /*Scan object 0x1C12 RXPDO assign*/
  for (PDOAssignEntryCnt = 0; PDOAssignEntryCnt < sRxPDOassign.u16SubIndex0;
       PDOAssignEntryCnt++) {
    pPDO = OBJ_GetObjectHandle(sRxPDOassign.aEntries[PDOAssignEntryCnt]);
    if (pPDO != NULL) {
      PDOSubindex0 = *((UINT16 *)pPDO->pVarPtr);
      for (PDOEntryCnt = 0; PDOEntryCnt < PDOSubindex0; PDOEntryCnt++) {
        pPDOEntry = (UINT32 *)(((UINT16 *)pPDO->pVarPtr) +
                               (OBJ_GetEntryOffset((PDOEntryCnt + 1), pPDO) >>
                                4)); // goto PDO entry
        // we increment the expected output size depending on the mapped Entry
        OutputSize += (UINT16)((*pPDOEntry) & 0xFF);
      }
    } else {
      /*assigned PDO was not found in object dictionary. return invalid
       * mapping*/
      OutputSize = 0;
      result = ALSTATUSCODE_INVALIDOUTPUTMAPPING;
      break;
    }
  }

  OutputSize = (OutputSize + 7) >> 3;
#endif

#if MAX_PD_INPUT_SIZE > 0
  if (result == 0) {
    /*Scan Object 0x1C13 TXPDO assign*/
    for (PDOAssignEntryCnt = 0; PDOAssignEntryCnt < sTxPDOassign.u16SubIndex0;
         PDOAssignEntryCnt++) {
      pPDO = OBJ_GetObjectHandle(sTxPDOassign.aEntries[PDOAssignEntryCnt]);
      if (pPDO != NULL) {
        PDOSubindex0 = *((UINT16 *)pPDO->pVarPtr);
        for (PDOEntryCnt = 0; PDOEntryCnt < PDOSubindex0; PDOEntryCnt++) {
          pPDOEntry = (UINT32 *)(((UINT16 *)pPDO->pVarPtr) +
                                 (OBJ_GetEntryOffset((PDOEntryCnt + 1), pPDO) >>
                                  4)); // goto PDO entry
          // we increment the expected output size depending on the mapped Entry
          InputSize += (UINT16)((*pPDOEntry) & 0xFF);
        }
      } else {
        /*assigned PDO was not found in object dictionary. return invalid
         * mapping*/
        InputSize = 0;
        result = ALSTATUSCODE_INVALIDINPUTMAPPING;
        break;
      }
    }
  }
  InputSize = (InputSize + 7) >> 3;
#endif

#else
#if _WIN32
#pragma message("Warning: Define 'InputSize' and 'OutputSize'.")
#else
#warning "Define 'InputSize' and 'OutputSize'."
#endif
#endif

  *pInputSize = InputSize;
  *pOutputSize = OutputSize;
  return result;
}

float voltage_to_um(float voltage) {
  // 防御性检查：若电压无效（NaN 或 Inf），直接返回零点值
  if (isnan(voltage) || isinf(voltage)) {
    return (float)ConvexRollerCalibrationZero;
  }

  float result;

  if (voltage < TGCalibrationZero) {
    // 高压段（上限）
    result = upper_slope * voltage + upper_intercept;
  } else if (voltage > TGCalibrationZero) {
    // 低压段（下限）
    result = lower_slope * voltage + lower_intercept;
  } else {
    // 等于零点，直接返回标定零点
    result = (float)ConvexRollerCalibrationZero;
  }

  // 安全限幅：防止因斜率异常产生负数或超大值
  // 根据实际厚度量程调整上限（此处假设最大厚度为 10000 um）
  const float MIN_UM = 0.0f;
  const float MAX_UM = 10000.0f;
  if (result < MIN_UM)
    result = MIN_UM;
  if (result > MAX_UM)
    result = MAX_UM;

  return result;
}

// float voltage_to_um(float voltage) {

//   if (voltage < TGCalibrationZero) {
//     return lower_slope * voltage + lower_intercept;
//   } else if (voltage > TGCalibrationZero) {
//     // return lower_slope * voltage + lower_intercept;
//     return upper_slope * voltage + upper_intercept;   // 使用上段
//   } else {
//     return ConvexRollerCalibrationZero;
//   }

//   //    // 确定使用哪一段线性关系
//   ////    if (voltage < ConvexRollerCalibrationZero && voltage >=
//   /// ConvexRollerCalibrationCeiling) {
//   //	if (voltage < ConvexRollerCalibrationZero) {
//   //        // 计算上限段的斜率和截距
//   //		float s1 = (float)(TGCalibrationCeiling - TGCalibrationZero);
//   //		float s2 = (float)(ConvexRollerCalibrationCeiling -
//   // ConvexRollerCalibrationZero);
//   //        slope = s1/s2;
//   //        float i1 = (float)TGCalibrationZero;
//   //        intercept = i1 - slope * ConvexRollerCalibrationZero;
//   ////    } else if (voltage > ConvexRollerCalibrationZero && voltage <=
//   /// ConvexRollerCalibrationFloor) {
//   //	} else if (voltage > ConvexRollerCalibrationZero) {
//   //        // 计算下限段的斜率和截距
//   //		float s3 = (float)(TGCalibrationFloor - TGCalibrationZero);
//   //		float s4 = (float)(ConvexRollerCalibrationFloor -
//   // ConvexRollerCalibrationZero);
//   //        slope = s3/s4;
//   //        float i2 = (float)TGCalibrationZero;
//   //        intercept = i2 - slope * ConvexRollerCalibrationZero;
//   //    } else {
//   //        return TGCalibrationZero;
//   //    }

//   // 使用线性方程计算毫米值
//   //    return slope * voltage + intercept;
// }

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param      pData  pointer to input process data

\brief      This function will copies the inputs from the local memory to the
ESC memory to the hardware
*////////////////////////////////////////////////////////////////////////////////////////
void APPL_InputMapping(UINT16 *pData) {
  /***************************************************************************
   * 0x6000 DigitalIn (2 字节, pData[0-1])
   *   低字节：报警/停车位 (由 APPL_Application 1ms 节拍打包)
   *   pData[1]：ADC 原始均值
   **************************************************************************/
  pData[0] = (pData[0] & 0xFF00) | (RealTimeAlarmStatus & 0x00FF);
  pData[1] = g_outputThickness;

  /***************************************************************************
   * 0x6001 SecondaryRoller (6 字节, pData[2-4])
   *   pData[2]：实测厚度 (um)
   *   pData[3]：补偿后输出厚度
   *   pData[4-5]：从机速度控制量 (REAL32)
   **************************************************************************/
  pData[2] = (UINT16)Xil_In32(CPU1_REG_THICK_AVG);
  // RealTimeTGDistance;            // == s_ecatThicknessUm
  pData[3] = (UINT16)s_ecatOutputThickness; // == s_ecatOutputThickness
  memcpy(&pData[4], &SecondaryRoller0x6001.VelocityControl, sizeof(REAL32));
}
/**
 * @brief 按当前主轴速度 (m/min) 计算目标厚度补偿系数。
 *        - speed <= InchingSpeed           : InchingCompCoeff/1000
 *        - (Inching, Creep]                : 线性插值 寸行→爬行
 *        - (Creep, Rated]                  : 线性插值 爬行→额定
 *        - speed >  RatedSpeed             : 1.0（钳位，不外推）
 * @return 补偿系数，正常 1.0 表示不补偿
 */
static float calc_speed_comp_coeff(float speed_m_min) {
  const float v_inching = (float)InchingSpeed;
  const float v_creep = (float)CreepSpeed;
  const float v_rated = (float)RatedSpeed;

  const float c_inching = InchingCompCoeff * 0.001f;
  const float c_creep = CreepCompCoeff * 0.001f;
  const float c_rated = 1.0f;

  /* ---- 快速路径：三点系数都为 1.0 → 整条曲线恒等于 1.0，无需插值 ----
   * 放在最前面，是 1ms 周期里最常走的路径（默认参数就是 1000/1000）
   */
  if (InchingCompCoeff == 1000 && CreepCompCoeff == 1000) {
    return 1.0f;
  }

  /* ---- 静止/极低速：不补偿 ----
   * 阈值远小于 InchingSpeed（60 m/min），正常低速补偿完全不受影响
   * 0.1 m/min ≈ 1.67 mm/s，远大于编码器静止抖动
   */
  const float SPEED_ZERO_THRESHOLD = 0.1f;
  if (speed_m_min < SPEED_ZERO_THRESHOLD) {
    return 1.0f;
  }

  /* 参数健全性检查：三点必须严格递增，否则不做速度补偿 */
  if (v_inching < 0.1f || v_creep <= v_inching || v_rated <= v_creep) {
    return 1.0f;
  }

  /* ---- 额定速度 ±5% 死区：进入 95% 额定即锁死 1.0，不外推 ---- */
  const float RATED_DEADBAND = 0.95f; /* ★ 关键：0.95 就钳 1.0 */
  const float v_rated_lo = v_rated * RATED_DEADBAND; /* 如 570 */

  if (speed_m_min >= v_rated_lo) {
    return c_rated; /* 1.0：包括 570~630 波动区、以及超额定 */
  }

  /* ---- 剩余区间：creep → 0.95*rated 线性插值到 1.0 ---- */
  if (speed_m_min <= v_inching) {
    return c_inching;
  } else if (speed_m_min <= v_creep) {
    float t = (speed_m_min - v_inching) / (v_creep - v_inching);
    return c_inching + (c_creep - c_inching) * t;
  } else {
    /* v_creep < speed < v_rated_lo，走原来的 creep→rated 斜率 */
    float t = (speed_m_min - v_creep) / (v_rated - v_creep);
    return c_creep + (c_rated - c_creep) * t;
  }
}
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \brief  在 APPL_Application 的 1ms 节拍里执行所有 ECAT 输入过程数据的"重计算"
         （ADC 读取、voltage_to_um、速度/加速度补偿、报警位打包）。
         结果写入 s_ecatXxx 缓存，供 APPL_InputMapping 直接拷贝。
\param  measuredThicknessUm  本周期已计算好的被测厚度 (um)
*////////////////////////////////////////////////////////////////////////////////////////
static void UpdateEcatProcessData(UINT16 measuredThicknessUm) {
  /* 缓存一次主辊速度，避免函数内多次读取全局对象 */
  const float primaryVelocity = PrimaryRoller0x7001.ActualVelocityP;

  //   /* ============================================================
  //    * DC 同步状态检查（每 200ms 一次，两级门限 + 去抖）
  //    *   - 0x092C System Time Difference : 32 位有符号，单位 ns
  //    *   - 0x098E SYNC0 Status            : 1 字节，读后写 0 清除
  //    * ============================================================ */
  // #define DC_INVALID_THRESHOLD 10000000 /* 10 ms */
  // #define DC_WARN_NS 1000
  // #define DC_ERROR_NS 10000
  // #define DC_DEBOUNCE_CNT 5
  // #define DC_CHECK_INTERVAL_MS 200

  //   static uint32_t dc_check_cnt = 0;
  //   static uint32_t dc_bad_cnt = 0;
  //   static uint8_t dc_ok = 1;

  //   if (++dc_check_cnt >= DC_CHECK_INTERVAL_MS) {
  //     dc_check_cnt = 0;
  //     /* 0. 先判断 DC 是否启用 + AL OP校验 */
  //     uint8_t assign_high = 0;
  //     HW_EscReadByte(assign_high, 0x0981);
  //     uint8_t al_status = 0;
  //     HW_EscReadByte(al_status, 0x0130);

  //     // SYNC0未使能 或者 AL不在OP → FreeRun，旁路DC检测
  //     if (((assign_high & 0x01) == 0) || (al_status != 0x08)) {
  //       /* DC 未启用（FreeRun），不做 DC 检查，始终保持 dc_ok = 1 */
  //       dc_ok = 1;
  //       dc_bad_cnt = 0;
  //       goto dc_check_done;
  //     }

  //     /* 1. 读 System Time Difference (0x092C) 32bit signed ns */
  //     uint32_t td_raw = 0;
  //     HW_EscReadDWord(td_raw, 0x092C);
  //     int32_t time_diff_raw = 0;
  //     int32_t time_diff_abs = 0;

  //     if (td_raw == 0x80000000U) {
  //       /* ESC规定：0x80000000 时差无效，跳过本次判断 */
  //       time_diff_abs = 0;
  //       time_diff_raw = 0;
  //     } else {
  //       time_diff_raw = (int32_t)td_raw;
  //       time_diff_abs = time_diff_raw < 0 ? -time_diff_raw : time_diff_raw;
  //       if (time_diff_abs > DC_INVALID_THRESHOLD) {
  //         /* 超大异常值，视为无效 */
  //         time_diff_abs = 0;
  //       }
  //     }

  //     /* 2. 读 SYNC0 Status (0x098E)，只读！删除写0清除操作 ❗ */
  //     uint8_t sync0_status = 0;
  //     HW_EscReadByte(sync0_status, 0x098E);

  //     /* 3. 防抖逻辑 */
  //     if (time_diff_abs > DC_ERROR_NS || sync0_status != 0) {
  //       if (dc_bad_cnt < DC_DEBOUNCE_CNT)
  //         dc_bad_cnt++;
  //     } else if (time_diff_abs < DC_WARN_NS && sync0_status == 0) {
  //       dc_bad_cnt = 0;
  //     } else {
  //       /* 介于 WARN 和 ERROR 之间：保持 dc_bad_cnt，不切换 */
  //     }

  //     if (dc_bad_cnt >= DC_DEBOUNCE_CNT) {
  //       // if (dc_ok) {
  //       //   // 打印原始时差，能看到时钟快慢方向 time_diff_raw
  //       //   xil_printf("WARN: DC lost! diff=%d ns, sync0=0x%02X\n",
  //       time_diff_raw,
  //       //              sync0_status);
  //       // }
  //       dc_ok = 0;
  //     } else if (time_diff_abs < DC_WARN_NS && sync0_status == 0) {
  //       // if (!dc_ok) {
  //       //   xil_printf("DC recovered, diff=%d ns\n", time_diff_raw);
  //       // }
  //       dc_ok = 1;
  //     }

  //   dc_check_done:;
  //   }
  //   /* ============================================================
  //    * 速度输出：DC 失步则强制为 0，跳过所有补偿计算
  //    * ============================================================ */
  //   if (!dc_ok) {
  //     SecondaryRoller0x6001.VelocityControl = 0.0f;
  //   } else
  const bool levelling_enabled = (StateQuantity & 1U) != 0U;
  float speed_rpm = primaryVelocity * g_front_tension_ratio;
  float speed_mm_s = speed_rpm * PROLLER_CIRCUMFERENCE / 60.0f;
  float speed_m_min = speed_mm_s * 0.06f;
  float speed_comp = calc_speed_comp_coeff(speed_m_min);
  const float targetThickness = (float)RatedSpeedCalibration *
      WeightAdjustmentCoefficient * 0.001f / (speed_comp > 0.0f ? speed_comp : 1.0f);

  if (!levelling_enabled || speed_mm_s <= 0.1f)
    g_alarm_status.d_alarm = 0;
  if (speed_mm_s > 0.1f && targetThickness > 0.0f) {
    float percent = ((float)measuredThicknessUm - targetThickness) / targetThickness * 100.0f;
    RealTimeDValue = (int16_t)fminf(32767.0f, fmaxf(-32768.0f, percent * 100.0f));
    if (levelling_enabled && g_outputThickness != 0.0f &&
        speed_m_min >= TGMinSpeed && fabsf(percent) > (float)DValue) {
      g_d_alarm_value = RealTimeDValue;
      g_alarm_status.d_alarm = 1;
    }
  } else {
    RealTimeDValue = 0;
    if (speed_mm_s <= 0.1f) g_d_alarm_value = 0;
  }

  if (levelling_enabled) {

    float multiplier = 1.0f;

    /* FIFO 低速时可多周期保持同一点，启停系数只作用于原始厚度。 */
    const float rawThickness = g_outputThickness;
    if (rawThickness > 0.0f && isfinite(rawThickness)) {
      /* 首个有效点跳过软补偿，直接用原始厚度计算倍率。 */
      float compensated = rawThickness;
      // const float targetThickness =
      //     (float)RatedSpeedCalibration * WeightAdjustmentCoefficient *
      //     0.001f;

      // static float last_speed_20ms_mm_s = 0.0f;
      // static uint32_t last_acc_ms = 0;
      // static float acc_target = 0.0f;
      // static float acc_smooth = 0.0f;

      // uint32_t now_us = getSystemTime_us();
      // uint32_t now_ms = now_us / 1000;

      static uint8_t startup_active = 0;
      static float last_speed_mm_s = 0.0f;
      static double startup_start_pos_mm = 0.0;

      static uint8_t stopping_active = 0;

      // static uint32_t last_pulse = 0;
      // uint32_t curr_pulse = Xil_In32(ENC_CNT0);
      // uint32_t diff_pulse = curr_pulse - last_pulse; /* 无符号溢出安全 */
      // last_pulse = curr_pulse;

      // float delta_mm = (float)diff_pulse * MM_PER_PULSE;

      float rated_speed_mm_s = RatedSpeed * 1000.0f / 60.0f;

      uint8_t stop_signal = DigitalOut0x7000.LED1;

      if (stop_signal && !stopping_active) {
        stopping_active = 1; // 信号上升沿，进入停车段
      } else if (!stop_signal && stopping_active) {
        stopping_active = 0; // 信号回 0，退出停车段
      }

      /* 检测启动事件 */
      if (last_speed_mm_s <= 0.1f && speed_mm_s > 0.1f) {
        startup_active = 1;
        startup_start_pos_mm =
            g_pPositionFIFO ? g_pPositionFIFO->total_accumulated_mm : 0.0;
        stopping_active = 0; /* 新启动，清停车段 */
      }
      /* 停车/停止：复位启动段，避免下次"接着上次"继续补偿 */
      if (speed_mm_s <= 0.1f) {
        startup_active = 0;
        stopping_active = 0;
      }
      last_speed_mm_s = speed_mm_s;

      static bool initialized = false;
      if (!initialized) {
        initialized = true;
        goto skip_compensation;
      }

      /* 启动段软补偿 */
      if (startup_active) {
        /* 用 queue 累计位移算已走距离（double 差值） */
        double acc_d = 0.0;
        float deadzone_mm = 0.0f;

        if (g_pPositionFIFO) {
          acc_d = g_pPositionFIFO->total_accumulated_mm - startup_start_pos_mm;
          if (acc_d < 0.0) {
            /* queue 被 resetDeadzone 过，以当前点为新起点 */
            startup_start_pos_mm = g_pPositionFIFO->total_accumulated_mm;
            acc_d = 0.0;
          }
          deadzone_mm = g_pPositionFIFO->deadzoneLength_mm;
        }
        float startup_accumulated_mm = (float)acc_d;

        if (deadzone_mm > 0.01f) {
          // 启动系数最大值（来自 StartCompCoeff，单位千分之一）
          float max_coeff = StartCompCoeff * 0.001f;
          float fist_coeff = FirstStageStartCompCoeff * 0.001f;

          // 当前进度比例
          float p = startup_accumulated_mm / deadzone_mm;
          float comp_factor = 1.0f;

          const float p_start = 0.92f; // 开始补偿
          // const float p_peak = 1.0f;   // 达到最大补偿
          const float p_end = 1.12f; // 补偿结束

          if (p >= p_start && p < p_end) {
            //   // 上升段：从 1.0 线性增加到 max_coeff
            //   float r = (p - p_start) / (p_peak - p_start);
            //   comp_factor = 1.0f + (max_coeff - 1.0f) * r;
            // } else if (p >= p_peak && p < p_end) {
            //   // 下降段：从 max_coeff 线性减小到 1.0
            // float r = (p - p_peak) / (p_end - p_peak);
            // comp_factor = max_coeff + (1.0f - max_coeff) * r;
            comp_factor = max_coeff;
          } else if (p >= p_end) {
            comp_factor = 1.0f;
          } else {

            // 从 fist_coeff 平滑降到 1.0，前期降得慢，后期降得快
            float r = p / p_start;
            if (r < 0.0f)
              r = 0.0f;
            if (r > 1.0f)
              r = 1.0f;

            r = r * r * r; // 三次方，前期保持接近 fist_coeff
            comp_factor = fist_coeff + (1.0f - fist_coeff) * r;
          }

          compensated = fminf(fmaxf(rawThickness * comp_factor, 2000.0f), 6000.0f);
        }

        // 退出启动段的条件：达到 deadzone_mm * 1.24
        if (startup_accumulated_mm >= deadzone_mm * 1.12f) {
          startup_active = 0;
        }

        goto skip_compensation;
      }

      /* ---- 停车段软补偿：速度越小补偿越大 ---- */
      // if (stopping_active) {
      //   /* 速度比值 X ∈ [0,1] */
      //   float X = (rated_speed_mm_s > 0.001f) ? (speed_mm_s /
      //   rated_speed_mm_s)
      //                                         : 0.0f;
      //   if (X > 1.0f)
      //     X = 1.0f;
      //   if (X < 0.0f)
      //     X = 0.0f;

      //   // /* ---- 每 10 个周期打印一次 X（不能用 %f） ---- */
      //   // static uint32_t print_cnt = 0;
      //   // if (++print_cnt >= 10) {
      //   //   print_cnt = 0;
      //   //   int32_t x_int = (int32_t)(X * 1000.0f + 0.5f); /* 放大1000倍 */
      //   //   xil_printf("stop X = %d.%03d (speed=%d, rated=%d)\n",
      //   //              x_int / 1000, /* 整数部分 */
      //   //              x_int % 1000, /* 小数部分，固定3位 */
      //   //              (int32_t)speed_mm_s, (int32_t)rated_speed_mm_s);
      //   // }

      //   /* 把 u16 系数换算成浮点（千分制，和 StartCompCoeff 一致） */
      //   float stop_coeff = StopCompCoeff * 0.001f;

      //   // /* 关键补偿曲线：X=1 时不补偿；X=0 时达到 StopCompCoeff */
      //   // float comp_factor = stop_coeff + (1.0f - stop_coeff) * X;
      //   /* 关键补偿曲线：X=1 时不补偿；X=0 时达到 StopCompCoeff
      //    * k=0 全速，k=1 停止；用 k² 让越接近停车补偿越猛
      //    */
      //   // float k = 1.0f - X;
      //   // // float comp_factor = stop_coeff + (1.0f - stop_coeff) * k * k;
      //   // float comp_factor = 1.0f - (1.0f - stop_coeff) * k * k;
      //   float k = 1.0f - X;
      //   const float k_full = 0.435f; // 最后 1m 对应 X ≈ 0.535

      //   float comp_factor;
      //   if (k >= k_full) {
      //     comp_factor = stop_coeff;
      //   } else {
      //     // float t = k / k_full;
      //     // float s = t * t * t * t * t * t;
      //     // comp_factor = 1.0f - (1.0f - stop_coeff) * s;
      //     comp_factor = 1.0f;
      //   }

      //   s_ecatOutputThickness = g_outputThickness * comp_factor;
      //   s_ecatOutputThickness =
      //       fminf(fmaxf(s_ecatOutputThickness, 2000.0f), 6000.0f);

      //   goto skip_compensation;
      // }
      /* ---- 停车段软补偿：直线过 (k=0, 1.0) 和 (k=0.5, stop_coeff) ---- */
      if (stopping_active) {
        float X = (rated_speed_mm_s > 0.001f) ? (speed_mm_s / rated_speed_mm_s)
                                              : 0.0f;
        if (X > 1.0f)
          X = 1.0f;
        if (X < 0.0f)
          X = 0.0f;
        float k = 1.0f - X; /* k=0 全速，k=1 停止 */

        float stop_coeff = StopCompCoeff * 0.001f;

        /* 斜率 = (stop_coeff - 1.0) / 0.5 = 2*(stop_coeff - 1.0) */
        float comp_factor = 1.0f + 2.0f * (stop_coeff - 1.0f) * k;

        /* 动态钳位：最大变化率 = 2 倍 rate → 终点 = 2*stop_coeff - 1
         *   0.8 → 0.6,  0.7 → 0.4,  1.2 → 1.4
         * 该值正好等于 k=1 时的自然延伸值，正常路径不会触发；
         * 仅当 k 因异常被撑出 [0,1] 或参数异常时兜底。
         */
        float limit = 2.0f * stop_coeff - 1.0f;
        if (stop_coeff < 1.0f) {
          if (comp_factor < limit)
            comp_factor = limit;
        } else if (stop_coeff > 1.0f) {
          if (comp_factor > limit)
            comp_factor = limit;
        }

        compensated = fminf(fmaxf(rawThickness * comp_factor, 2000.0f), 6000.0f);

        goto skip_compensation;
      }

    skip_compensation:
      s_ecatOutputThickness = compensated;
      multiplier = targetThickness / compensated;

      if (multiplier > 2.0f)
        multiplier = 2.0f;
      else if (multiplier < 0.5f)
        multiplier = 0.5f;
    }

    float adjustmentError;
    if (multiplier > 1.0f) {
      adjustmentError = 100.0f + (multiplier - 1.0f) * MagnificationRatio;
    } else if (multiplier < 1.0f) {
      adjustmentError = 100.0f - (1.0f - multiplier) * MagnificationRatio;
    } else {
      adjustmentError = 100.0f;
    }

    SecondaryRoller0x6001.VelocityControl =
        (T2Diameter != 0U && TotalDraftMultiple != 0U)
            ? PrimaryRoller0x7001.ActualVelocityP * T1Diameter * adjustmentError /
                  (TotalDraftMultiple * T2Diameter * GearRatio)
            : 0.0f;
  } else {
    SecondaryRoller0x6001.VelocityControl =
        (T2Diameter != 0U && TotalDraftMultiple != 0U)
            ? PrimaryRoller0x7001.ActualVelocityP * T1Diameter /
                  (TotalDraftMultiple * 0.01 * T2Diameter * GearRatio)
            : 0.0f;
  }

  /* ---- 4. 报警位打包 ---- */
  uint8_t alarm_bits = 0;
  if (g_alarm_status.d_alarm)
    alarm_bits |= (1 << 1);
  if (g_alarm_status.tg_alarm)
    alarm_bits |= (1 << 2);
  if (g_alarm_status.as_alarm)
    alarm_bits |= (1 << 3);
  if (g_alarm_status.cv_alarm)
    alarm_bits |= (1 << 4);
  if (g_alarm_status.tp2_alarm)
    alarm_bits |= (1 << 5);
  if (g_alarm_status.enc_alarm)
    alarm_bits |= (1 << 6);
  // if (!dc_ok)
  //   alarm_bits |= (1 << 7);
  RealTimeAlarmStatus = alarm_bits | g_cpu1_quality_alarm_bits;
}

/////////////////////////////////////////////////////////////////////////////////////////
/**
\param      pData  pointer to output process data

\brief    This function will copies the outputs from the ESC memory to the
local memory to the hardware
*////////////////////////////////////////////////////////////////////////////////////////
void APPL_OutputMapping(UINT16 *pData) {
  /***************************************************************************
   * 第一部分: 0x7000 DigitalOut (2字节，位打包)
   * 数据位置: pData[0] (字节0-1)
   * LED映射: bit0=LED1, bit1=LED2, bit2=LED3
   **************************************************************************/
  UINT16 digitalOutRaw = pData[0];

  // 从低3位提取LED状态
  DigitalOut0x7000.LED1 = (digitalOutRaw >> 0) & 0x01; // 第0位
  DigitalOut0x7000.LED2 = (digitalOutRaw >> 1) & 0x01; // 第1位
  DigitalOut0x7000.LED3 = (digitalOutRaw >> 2) & 0x01; // 第2位
  // 位3-15通常保留未使用

  /***************************************************************************
   * 第二部分: 0x7001 PrimaryRoller (12字节，3个REAL32)
   * 数据位置: 从pData[1]开始(偏移2字节)
   **************************************************************************/
  // ActualVelocityP - 字节2-5
  memcpy(&PrimaryRoller0x7001.ActualVelocityP, &pData[1], sizeof(REAL32));

  // ActualVelocityS - 字节6-9
  memcpy(&PrimaryRoller0x7001.ActualVelocityS, &pData[3], sizeof(REAL32));
  g_cpu1_primary_velocity_p = PrimaryRoller0x7001.ActualVelocityP;
  g_cpu1_primary_velocity_s = PrimaryRoller0x7001.ActualVelocityS;
  ++g_pdo_rx_sequence; /* Output mapping calls, not task iterations. */

  float ratio = 0.0f;
  if (PrimaryRoller0x7001.ActualVelocityS != 0.0f) {
    ratio = (float)PrimaryRoller0x7001.ActualVelocityP * PROLLER_CIRCUMFERENCE /
            ((float)PrimaryRoller0x7001.ActualVelocityS * ROLLER_CIRCUMFERENCE *
             GearRatio);
  }

  RealTimeDraftRatio = (u16)round(ratio * 100.0f); // +0.5实现四舍五入

  // SetSpeedP - 字节10-13
  // memcpy(&PrimaryRoller0x7001.SetSpeedP, &pData[5], sizeof(REAL32));
}

// void CalcQualityAlarm(float speed_m_per_min, float thk_um) {
//   // 1. 外部复位请求优先：一键清空所有报警、累计长度
//   if (g_quality_alarm.alarm_reset_req == 1) {
//     memset(&g_quality_alarm, 0, sizeof(QualityAlarmFlags_t));
//     return;
//   }

//   // 2. 全局监控关闭，全部清零
//   if (TotalMonitorSwitch != 1) {
//     memset(&g_quality_alarm, 0, sizeof(QualityAlarmFlags_t));
//     return;
//   }

//   uint8_t is_running = (speed_m_per_min > 0.1f) ? 1 : 0;

//   g_quality_alarm.tg_alarm = 0;
//   if (TGMonitorSwitch == 1 && is_running) {
//     if (speed_m_per_min >= TGMinSpeed) {
//       if (thk_um < TGMinDistance || thk_um > TGMaxDistance) {
//         g_quality_alarm.tg_alarm = 1;
//       }
//     }
//   }
// }

/////////////////////////////////////////////////////////////////////////////////////////
/**
\brief    This function will called from the synchronisation ISR
            or from the mainloop if no synchronisation is supported
*////////////////////////////////////////////////////////////////////////////////////////
/*
 * APPL_Application.c - 2ms DMA输入 + 1ms ECAT输出
 */

void APPL_Application(void) {
  const uint32_t app_start = cpu1_profile_ticks();

  // static uint32_t lastPrintTime = 0;
  // static uint32_t deadzoneWarningCount = 0;

  // 时间戳相关
  static TickType_t lastEcatTime = 0;

  static float calibPos = 0.0f; // 校准用累积位移

  static uint32_t last_timestamp_us = 0;
  static uint8_t first_time = 1;


  // ================ 【测试 ECAT 1ms 时间抖动】 ================
  // static uint32_t last_ecat_us = 0;
  // static uint32_t min_dt = 0xFFFFFFFF;
  // static uint32_t max_dt = 0;
  // uint32_t now_us = getSystemTime_us();
  // uint32_t dt_ecat_us = now_us - last_ecat_us;
  // last_ecat_us = now_us;

  // // 记录最大/最小抖动
  // if(dt_ecat_us < min_dt) min_dt = dt_ecat_us;
  // if(dt_ecat_us > max_dt) max_dt = dt_ecat_us;

  // // 每 1 秒打印一次抖动结果
  // static uint32_t print_cnt = 0;
  // if(print_cnt++ >= 1000) {
  //     print_cnt = 0;
  //     xil_printf("ECAT 1ms JITTER: min=%u us, max=%u us, now=%u us\n",
  //                min_dt, max_dt, dt_ecat_us);
  //     // 清空重测
  //     min_dt = 0xFFFFFFFF;
  //     max_dt = 0;
  // }

  // ========== 2. ECAT 1ms周期输出处理 ==========
  TickType_t currentTime = xTaskGetTickCount();

  // 每1ms执行一次输出（FreeRTOS tick 默认为1ms）
  if (currentTime - lastEcatTime >= 1) {
    lastEcatTime = currentTime;

    if (g_pPositionFIFO) {
      static TickType_t last_fifo_tick;

      uint32_t now_us = getSystemTime_us();
      /* Observe actual spacing without changing compensation or alarm timing. */
      const uint32_t dt_us = 1000U;
      uint32_t elapsed_us = first_time ? 0U : now_us - last_timestamp_us;
      if (!first_time) cpu1_fifo_interval(elapsed_us, currentTime - last_fifo_tick);
      last_fifo_tick = currentTime;
      first_time = 0;
      g_fifo_actual_dt_us = elapsed_us;
      last_timestamp_us = now_us;

      // 在 APPL_Application 的 ECAT 1ms 周期内添加以下代码
      uint16_t thickness_avg = (uint16_t)Xil_In32(CPU1_REG_THICK_AVG);
      RealTimeTG = thickness_avg;

      // uint16_t thickness_max = (uint16_t)Xil_In32(REG_THICK_MAX);
      // uint16_t thickness_min = (uint16_t)Xil_In32(REG_THICK_MIN);
      int16_t voltage = (int16_t)thickness_avg;
      uint16_t tgDistance = (uint16_t)voltage_to_um(voltage);

      RealTimeTGDistance = tgDistance;

      // int32_t diff = (int32_t)tgDistance - (int32_t)RatedSpeedCalibration;
      // float percent = ((float)diff / RatedSpeedCalibration) * 10000.0f;
      // // 如果需要整数，且范围在±32767内
      // int16_t dvalue = (int16_t)percent;
      // RealTimeDValue = dvalue;

      // float currentSpeed = PrimaryRoller0x7001.ActualVelocityS;

      // // 处理厚度值，填充 FIFO
      // process1msThickness(g_pPositionFIFO, voltage, currentSpeed, dt_us);
      // int16_t outputVoltage = 0;

      // // 使用1ms输出函数
      // if (getOutputVoltage1ms(g_pPositionFIFO, &outputVoltage)) {
      //   g_outputThickness = voltage_to_um(outputVoltage);
      //   // TODO: 将输出值写入ECAT从站
      //   // PrimaryRoller0x7010.OutputVoltage = outputVoltage;
      // }
      int16_t outputVoltage = 0;
      float servo_speed = PrimaryRoller0x7001.ActualVelocityS;

      const uint32_t fifo_start = cpu1_profile_ticks();
      bool updated = process1msAndOutput(g_pPositionFIFO, voltage, dt_us, servo_speed,
                                        &outputVoltage, elapsed_us);
      cpu1_profile_end(AMP_FIFO, fifo_start);
      if (updated) {
        ++cpu1_profile.fifo_outputs;
        g_outputThickness = voltage_to_um(outputVoltage);
      }

      /* ---------- 更新 ECAT 过程数据缓存 ----------
       * 原本这些重计算都在 APPL_InputMapping (同步 ISR) 里跑，
       * 现在搬到这里，1ms 一次，与 ECAT 同步解耦。
       * ------------------------------------------------------ */
      UpdateEcatProcessData(tgDistance);

      // float speed_rpm = PrimaryRoller0x7001.ActualVelocityP;
      // float speed_m_per_min =
      //     speed_rpm * PROLLER_CIRCUMFERENCE * 60.0f / 1000.0f;

      // CalcQualityAlarm(speed_m_per_min, g_outputThickness);

      // 6. 校准逻辑（仍依赖 FIFO 中的电压值，保持不变）
      if (g_calibration_status == CALIB_RUNNING) {
        float calibSpeed = PrimaryRoller0x7001.ActualVelocityP;
        static uint32_t last_calibration_request;
        if (last_calibration_request != g_cpu1_speed_cal_request) {
          calibPos = 0.0f;
          last_calibration_request = g_cpu1_speed_cal_request;
        }
        uint32_t target_length_mm = g_cpu1_speed_cal_target_mm;

        if (calibSpeed <= 0.0f) {
          g_calibration_status = CALIB_FAIL_ZERO;
        } else {
          float speed_mm_per_sec = calibSpeed * PROLLER_CIRCUMFERENCE / 60.0f;
          float distance_mm = speed_mm_per_sec * dt_us * 0.000001f;
          calibPos += distance_mm;

          g_speed_cal_current_len = (int32_t)(calibPos);
          g_speed_cal_progress =
              (uint32_t)((calibPos / target_length_mm) * 100.0f);
          if (g_speed_cal_progress > 100)
            g_speed_cal_progress = 100;

          if (calibPos <= target_length_mm) {
            if (g_pPositionFIFO != NULL && g_pPositionFIFO->count > 0) {
              int lastIdx =
                  (g_pPositionFIFO->tail + g_pPositionFIFO->count - 1) %
                  g_pPositionFIFO->capacity;
              g_calibration_sum += g_pPositionFIFO->buffer[lastIdx].voltage_raw;
              g_calibration_speed_sum += PrimaryRoller0x7001.ActualVelocityS;
              g_calibration_count++;
            }
          } else {
            if (g_calibration_count > 0) {
              uint16_t mean_thickness = g_calibration_sum / g_calibration_count;
              int32_t mean_speed =
                  g_calibration_speed_sum / g_calibration_count;
              g_calibration_voltage = mean_thickness;
              g_calibration_result =
                  (uint16_t)voltage_to_um((float)mean_thickness);
              float fvalue = (mean_speed / 60.0f) * EFFECTIVE_CIRCUMFERENCE;
              if (fvalue > 65535.0f) {
                g_calibration_speed = 65535;
              } else {
                g_calibration_speed = (u16)round(fvalue);
              }
              g_calibration_status = CALIB_SUCCESS;
            } else {
              g_calibration_status = CALIB_FAIL_TIMEOUT;
            }
            calibPos = 0;
            g_calibration_sum = 0;
            g_calibration_speed_sum = 0;
            g_calibration_count = 0;
          }
        }
      }
    } else {
      ++cpu1_profile.no_fifo;
    }
  } else {
    ++cpu1_profile.same_tick;
  }
  cpu1_profile_end(AMP_APPL, app_start);

  // // ========== 3. 调试输出（每15秒打印一次） ==========
  // const TickType_t printInterval = pdMS_TO_TICKS(15000);

  // if (currentTime - lastPrintTime >= printInterval) {
  //   lastPrintTime = currentTime;

  //   if (g_pPositionFIFO) {
  //     int pos_mm = (int)(getCurrentPosition(g_pPositionFIFO) + 0.5f);
  //     int speed_rpm = (int)(PrimaryRoller0x7001.ActualVelocityS + 0.5f);
  //     int queue_count = g_pPositionFIFO->count;
  //     int out_um = (int)(g_outputThickness + 0.5f);

  //     float actualSpeed = PrimaryRoller0x7001.ActualVelocityS * GearRatio *
  //                         ROLLER_CIRCUMFERENCE * 0.001;
  //     // 转为整数，避免浮点打印（放大10倍，显示1位小数）
  //     int actualSpeed_int = (int)(actualSpeed * 10 + 0.5f);

  //     DeadzoneStatus dzStatus = getDeadzoneStatus(g_pPositionFIFO);
  //     float avgLag = getAverageLag(g_pPositionFIFO);

  //     // xil_printf("[%u] Pos: %d mm, Speed: %d rpm, Actual: %.df mm/s，
  //     Queue:
  //     // "
  //     //            "%d/%d, Out: %d um, ",
  //     //            totalFrameCount, pos_mm, speed_rpm, queue_count,
  //     //            STATIC_QUEUE_CAPACITY, out_um);
  //     xil_printf("[%u] Pos: %d mm, Speed: %d rpm, Actual: %d.%d m/min,
  //     Queue:
  //     "
  //                "%d/%d, Out: %d um, ",
  //                totalFrameCount, pos_mm, speed_rpm, actualSpeed_int / 10,
  //                actualSpeed_int % 10, queue_count, STATIC_QUEUE_CAPACITY,
  //                out_um);

  //     if (!dzStatus.passed) {
  //       int remaining_mm_int = (int)(dzStatus.remaining_mm * 10);
  //       int startPos_int = (int)(dzStatus.startPos_mm * 10);
  //       xil_printf("Deadzone: %d.%d mm left (start=%d.%d)\n",
  //                  remaining_mm_int / 10, remaining_mm_int % 10,
  //                  startPos_int / 10, startPos_int % 10);
  //     } else {
  //       int avgLag_int = (int)(avgLag * 10);
  //       int maxLag_int = (int)(g_pPositionFIFO->maxLag_mm * 10);
  //       int in_acc_int = (int)(g_pPositionFIFO->inputAccumulator * 1000);
  //       int out_acc_int = (int)(g_pPositionFIFO->outputAccumulator * 1000);
  //       xil_printf("Deadzone: PASSED, lag=%d.%d/%d.%d mm, acc=%d/%d\n",
  //                  avgLag_int / 10, avgLag_int % 10, maxLag_int / 10,
  //                  maxLag_int % 10, in_acc_int, out_acc_int);
  //     }

  //     // 监控死区状态（仅在接近死区结束时）
  //     if (!dzStatus.passed && dzStatus.remaining_mm < 100.0f &&
  //         dzStatus.remaining_mm > 0) {
  //       if (deadzoneWarningCount++ % 10 == 0) {
  //         int rem_int = (int)(dzStatus.remaining_mm * 10);
  //         int pos_int = (int)(getCurrentPosition(g_pPositionFIFO) * 10);
  //         xil_printf("Approaching deadzone end: %d.%d mm left (pos=%d.%d
  //         mm)\n",
  //                    rem_int / 10, rem_int % 10, pos_int / 10, pos_int %
  //                    10);
  //       }
  //     }
  //   }
  // }

  // 每10秒打印一次详细状态
  // static TickType_t lastDetailPrint = 0;
  // if (currentTime - lastDetailPrint >= pdMS_TO_TICKS(10000)) {
  //   lastDetailPrint = currentTime;
  //   if (g_pPositionFIFO) {
  //     printQueueStatus(g_pPositionFIFO);
  //   }
  // }
}

#if EXPLICIT_DEVICE_ID
/////////////////////////////////////////////////////////////////////////////////////////
/**
 \return    The Explicit Device ID of the EtherCAT slave

 \brief     Read the Explicit Device ID (from an external ID switch)
*////////////////////////////////////////////////////////////////////////////////////////
UINT16 APPL_GetDeviceID() {
#if _WIN32
#pragma message("Warning: Implement explicit Device ID latching")
#else
#warning "Implement explicit Device ID latching"
#endif
  /* Explicit Device 5 is expected by Explicit Device ID conformance tests*/
  return 0x5;
}
#endif

#if USE_DEFAULT_MAIN
/////////////////////////////////////////////////////////////////////////////////////////
/**

 \brief    This is the main function

*////////////////////////////////////////////////////////////////////////////////////////
#if _PIC24 && EL9800_HW
int main(void)
#elif _WIN32
int main(int argc, char *argv[])
#else
void main(void)
#endif
{
  /* initialize the Hardware and the EtherCAT Slave Controller */
#if FC1100_HW
#if _WIN32
  u16FcInstance = 0;
  if (argc > 1) {
    u16FcInstance = atoi(argv[1]);
  }
#endif
  if (HW_Init()) {
    HW_Release();
    return;
  }
#else
  HW_Init();
#endif
  MainInit();

  bRunApplication = TRUE;
  do {
    MainLoop();

  } while (bRunApplication == TRUE);

  HW_Release();
#if _PIC24
  return 0;
#endif
}
#endif //#if USE_DEFAULT_MAIN
/** @} */




