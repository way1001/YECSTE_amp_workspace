#ifndef    USER_APP
#define USER_APP
/* ----------------------- Modbus includes ----------------------------------*/
#include "mb.h"
#include "mbconfig.h"
#include "mbframe.h"
#include "mbutils.h"

/* -----------------------Slave Defines -------------------------------------*/
#define S_DISCRETE_INPUT_START        0
#define S_DISCRETE_INPUT_NDISCRETES   16
#define S_COIL_START                  0
#define S_COIL_NCOILS                 64
#define S_REG_INPUT_START             0
#define S_REG_INPUT_NREGS             100

#define S_REG_HOLDING_START           0
#define S_REG_HOLDING_NREGS           100 + 20

#define REG_HOLDING_REALTIME_OFFSET    100      // 偏移量，确保不重叠
#define REG_HOLDING_REALTIME_START     (REG_HOLDING_START + REG_HOLDING_REALTIME_OFFSET)
#define REG_HOLDING_REALTIME_NREGS     20       // 9个变量 × 2个寄存器

#define S_REG_HOLDING_EEPROM_START           0x1000
#define S_REG_HOLDING_EEPROM_NREGS           200

#define S_REG_SPECTRUM_START          0x100
#define S_REG_SPECTRUM_NREGS          110   /* 55通道 */

#define S_REG_SPEED_CAL_START           0x200
#define S_REG_SPEED_CAL_NREGS           40

/* 额定速度标定 */
#define MB_REG_RATED_SPEED_CAL_START    0x200
#define MB_REG_RATED_SPEED_CAL_STATUS   0x201   /* 合并原ENABLE，只读，返回状态码 */
#define MB_REG_RATED_SPEED_CAL_PROGRESS 0x202

/* 高速标定 */
#define MB_REG_HIGH_SPEED_CAL_START     0x203
#define MB_REG_HIGH_SPEED_CAL_STATUS    0x204
#define MB_REG_HIGH_SPEED_CAL_PROGRESS  0x205

/* 中速标定 */
#define MB_REG_MEDIUM_SPEED_CAL_START   0x206
#define MB_REG_MEDIUM_SPEED_CAL_STATUS  0x207
#define MB_REG_MEDIUM_SPEED_CAL_PROGRESS 0x208

/* 爬行标定 */
#define MB_REG_CREEP_SPEED_CAL_START    0x209
#define MB_REG_CREEP_SPEED_CAL_STATUS   0x20A
#define MB_REG_CREEP_SPEED_CAL_PROGRESS 0x20B

/* 寸行标定 */
#define MB_REG_INCHING_SPEED_CAL_START  0x20C
#define MB_REG_INCHING_SPEED_CAL_STATUS 0x20D
#define MB_REG_INCHING_SPEED_CAL_PROGRESS 0x20E

#define MB_REG_WEIGHT_CAL_START    0x20F   // 写1启动，写0重置
#define MB_REG_WEIGHT_CAL_STATUS   0x210   // RO: 0 idle, 1 running, 2 success, 3 zero speed/length, 4 timeout/save error
#define MB_REG_WEIGHT_CAL_PROGRESS   0x211   // RO: 0..100 percent only; status is in register 528

#define MB_REG_WEIGHT_MEASURED_OFFSET   0x212 
#define MB_REG_WEIGHT_START_MEAS_OFFSET 0x213 
#define MB_REG_WEIGHT_STOP_MEAS_OFFSET  0x214 

#define MB_REG_TG_CAL_ZERO_START     0x215
#define MB_REG_TG_CAL_CEILING_START  0x216
#define MB_REG_TG_CAL_FLOOR_START    0x217

#define MB_REG_CAL_CURRENT_STAGE   0x218
#define MB_REG_CAL_GLOBAL_STATUS   0x219  
#define MB_REG_CAL_TOTAL_PROGRESS  0x21A   /* 总进度 */

#define MB_REG_FRONT_CAL_ZERO_START  0x21B

#define MB_REG_CV_DISPLAY_CAL_START  0x21C  

#define MB_REG_WEIGHT_FIRST_STAGE_START_MEAS_OFFSET  0x21D

#define MB_REG_AUTO_DZ_START  0x21E

/* 权重系数换算寄存器（参考启动/停止段） */
#define MB_REG_WEIGHT_INCHING_MEAS_OFFSET  0x21F   /* 寸行段实测重量 → InchingCompCoeff */
#define MB_REG_WEIGHT_CREEP_MEAS_OFFSET    0x220   /* 低速段实测重量 → CreepCompCoeff   */
#define MB_REG_AUTO_DZ_APPLY  0x221   /* 自动死区搜索：写 1 = 用户确认将参考值写入死区；读回 1=有参考值可应用 */
#define MB_REG_AUTO_DZ_STATE       0x222 /* RO: 0 idle, 1 waiting, 2 measuring, 3 restoring, 4 ready, 5 pending */
#define MB_REG_AUTO_DZ_CANDIDATE   0x223 /* RO: trial deadzone in mm */
#define MB_REG_AUTO_DZ_PROGRESS    0x224 /* RO: current candidate progress, 0-100 */
#define MB_REG_AUTO_DZ_REASON      0x225 /* RO: latest search condition or result */


// CV 历史区（原全长：0x0300 ~ 0x0363）
#define S_REG_CV_HISTORY_START    0x0300
#define S_REG_CV_HISTORY_NREGS    100

// 新增 1m、5m、10m CV历史
#define S_REG_CV_HISTORY_1M_START 0x0400
#define S_REG_CV_HISTORY_1M_NREGS 100
#define S_REG_CV_HISTORY_5M_START 0x0500
#define S_REG_CV_HISTORY_5M_NREGS 100
#define S_REG_CV_HISTORY_10M_START 0x0600
#define S_REG_CV_HISTORY_10M_NREGS 100

// AS 历史区（原全长：0x0400 ~ 0x0463）
#define S_REG_AS_HISTORY_START    0x0700
#define S_REG_AS_HISTORY_NREGS    100

// 新增 1m、5m、10m AS历史
// #define S_REG_AS_HISTORY_1M_START 0x0800
// #define S_REG_AS_HISTORY_1M_NREGS 100
#define S_REG_AS_HISTORY_5M_START 0x0900
#define S_REG_AS_HISTORY_5M_NREGS 100
// #define S_REG_AS_HISTORY_10M_START 0x0A00
// #define S_REG_AS_HISTORY_10M_NREGS 100

/* 标定状态编码 */
#define MB_CALIB_STATUS_IDLE            0x00
#define MB_CALIB_STATUS_RUNNING         0x01
#define MB_CALIB_STATUS_SUCCESS         0x02
#define MB_CALIB_STATUS_FAIL_ZERO       0x03
#define MB_CALIB_STATUS_FAIL_TIMEOUT    0x04

/* salve mode: holding register's all address */
#define          S_HD_RESERVE                     0
#define          S_HD_CPU_USAGE_MAJOR             1
#define          S_HD_CPU_USAGE_MINOR             2
/* salve mode: input register's all address */
#define          S_IN_RESERVE                     0
/* salve mode: coil's all address */
#define          S_CO_RESERVE                     0
/* salve mode: discrete's all address */
#define          S_DI_RESERVE                     0

/* -----------------------Master Defines -------------------------------------*/
#define M_DISCRETE_INPUT_START        0
#define M_DISCRETE_INPUT_NDISCRETES   16
#define M_COIL_START                  0
#define M_COIL_NCOILS                 64
#define M_REG_INPUT_START             0
#define M_REG_INPUT_NREGS             100
#define M_REG_HOLDING_START           0
#define M_REG_HOLDING_NREGS           100
/* master mode: holding register's all address */
#define          M_HD_RESERVE                     0
/* master mode: input register's all address */
#define          M_IN_RESERVE                     0
/* master mode: coil's all address */
#define          M_CO_RESERVE                     0
/* master mode: discrete's all address */
#define          M_DI_RESERVE                     0

#define RealTimeDraftRatio   (usSRegHoldBuf[0])
#define RealTimeTG           (usSRegHoldBuf[1])
#define RealTimeFWD          (usSRegHoldBuf[2])
#define RealTimeDValue       (usSRegHoldBuf[3])
#define RealTimeTGDistance   (usSRegHoldBuf[4])
#define RealTimeAlarmStatus  (usSRegHoldBuf[5])

// extern volatile uint32_t g_defect_count_history[6];   // [0]当前, [1]~[5]历史

#define RealTimeDefectCount_2h   (usSRegHoldBuf[6])   // 当前
#define RealTimeDefectCount_Prev1 (usSRegHoldBuf[7])
#define RealTimeDefectCount_Prev2 (usSRegHoldBuf[8])
#define RealTimeDefectCount_Prev3 (usSRegHoldBuf[9])
#define RealTimeDefectCount_Prev4 (usSRegHoldBuf[10])
#define RealTimeDefectCount_Prev5 (usSRegHoldBuf[11])

#define RealTimeCVAlarm      (usSRegHoldBuf[12])  // CV% 报警时的 cv_value（显示值，0~65535）
#define RealTimeASAlarm      (usSRegHoldBuf[13])  // A%  报警时的 a_value（int16，负值用补码）
#define RealTimeTP2Alarm     (usSRegHoldBuf[14])  // TP2 报警时的平均 ADC 码值
#define RealTimeStopLength   (usSRegHoldBuf[15])  // 报警后到停车指令结束期间走过的长度(mm)
#define RealTimeDAlarm       (usSRegHoldBuf[16])
#define RealTimeSpectrumDone (usSRegHoldBuf[17])
#define RealTimeAutoDzRef    (usSRegHoldBuf[18])

extern USHORT usSRegHoldBuf[];

extern void writeSRegHoldBuf(int index, USHORT value);
extern void setCoilStatus(UCHAR coilIndex, uint8_t status);
extern UCHAR getCoilStatus(UCHAR coilIndex);
extern void assignValue(u16 writeAddress, u16 iRegIndex);
#endif
