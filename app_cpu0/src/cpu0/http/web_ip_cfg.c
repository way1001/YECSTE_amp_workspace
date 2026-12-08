#include "web_ip_cfg.h"
#include <stdint.h>
extern volatile int g_adc_ch0_avg;
extern volatile int g_adc_ch1_avg;
#include "FreeRTOS.h"
#include "auth.h"
#include "cpu0_modbus_compat.h"
#include "cpu0_realtime_snapshot.h"
#include "eeprom.h"
#include "event_groups.h"
#include "lwip/apps/fs.h"
#include "lwip/apps/httpd.h"
#include "lwip/ip4_addr.h"
#include "lwip/netif.h"
#include "semphr.h"
#include "task.h"
#include "user_mb_app.h"
#include "xil_printf.h"
#include "xstatus.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 外部变量 */
extern struct netif server_netif;
extern struct {
  ip_addr_t ip, netmask, gw;
  uint8_t valid;
} saved_addr;
extern EventGroupHandle_t xLWIP_EventGroup;

extern u16 TGCalibrationZero, TGCalibrationCeiling, TGCalibrationFloor,
    ZeroVoltage;
extern USHORT usSRegHoldEEPROMBuf[S_REG_HOLDING_EEPROM_NREGS];
extern u16 RearDraft, TotalDraftMultiple, DeadZoneLength, MagnificationRatio,
    SpeedRefType, ServoSpeedRatio, WorkingMode, CalibrationLength, SampleLength,
    DValue;
extern u16 T1Gear, T1ReductionRatio, T1Diameter, T2Gear, T2ReductionRatio,
    T2Diameter, T3Gear, T3ReductionRatio, T3Diameter, MainServoReductionRatio,
    MainServoDiameter, EvennessServoReductionRatio, EvennessServoDiameter;

u16 TGCalibrationCurrent = 0;     // 当前标定值（新增）
u16 SensorCalibrationCurrent = 0; // 当前标定值（新增）

#define WEB_RESP_BUF_SIZE 1024

static char g_web_resp_buf[WEB_RESP_BUF_SIZE] = {0}; // 通用响应缓冲区
static int g_web_resp_ready = 0;                     // 响应就绪标记
static int g_web_resp_type = 0; // 响应类型标记：0-无, 1-匀整参数, 2-TG值
static uint32_t g_web_resp_sequence = 0;
static uint32_t g_web_resp_overwrite_count = 0;
static uint32_t g_web_resp_empty_count = 0;

static void web_response_ready_set(void)
{
  if (g_web_resp_ready) {
    ++g_web_resp_overwrite_count;
    xil_printf("[WEB RESP] overwrite count=%u seq=%u\r\n",
               (unsigned)g_web_resp_overwrite_count,
               (unsigned)g_web_resp_sequence);
  }
  ++g_web_resp_sequence;
  g_web_resp_ready = 1;
}

/* 单核 Web 使用的独立标定响应状态。 */
static char g_speed_cal_resp_buf[WEB_RESP_BUF_SIZE] = {0};
static int g_speed_cal_resp_ready = 0;
static char g_weight_cal_resp_buf[WEB_RESP_BUF_SIZE] = {0};
static int g_weight_cal_resp_ready = 0;
static SemaphoreHandle_t xRespMutex = NULL;

/* 匀整配置参数结构 */
typedef struct {
  float total_draft_ratio; /* 总牵伸倍数（原draft_ratio） */
  float back_draft_ratio;  /* 后驱牵伸倍数（新增） */
  uint16_t dead_zone;      /* 死区长度 (mm) */
  uint8_t magnification_ratio;
  uint8_t d_ratio_range; /* 新增：D%范围（%），取值范围0~50 */
  uint8_t
      speed_ref_type; /* 主速度参考类型：0-主罗拉速度，1-主伺服速度（新增） */
  float servo_speed_ratio; /* 主伺服速度转换倍数（新增） */
  uint8_t working_mode;    /* 工作模式 */
  int16_t tg_zero;         /* TG校准零点 (0.001um) 新增 */
  int16_t tg_ceiling;      /* TG校准上限 (0.001um) 新增 */
  int16_t tg_floor;        /* TG校准下限 (0.001um) 新增 */
  float rated_speed_calibration; /* 额定速度标定系数（原speed_calibration） */
  float creep_speed_calibration;   /* 蠕行速度标定系数（新增） */
  float inching_speed_calibration; /* 寸行速度标定系数（新增） */
  uint16_t calibration_length;     /* 校准长度 (m) 新增 */
} EvennessConfig;

static EvennessConfig current_config = {
    .total_draft_ratio = 6.0f, // 总牵伸倍数（原1.5f）
    .back_draft_ratio = 1.2f,  // 后驱牵伸倍数默认值
    .dead_zone = 1050,
    .magnification_ratio = 100,
    .d_ratio_range = 25,
    .speed_ref_type = 0,       // 默认主罗拉速度
    .servo_speed_ratio = 1.0f, // 主伺服转换倍数默认值
    .working_mode = 1,
    .tg_zero = 4000,
    .tg_ceiling = 3000,
    .tg_floor = 5000,
    .rated_speed_calibration = 1.0f,   // 额定速度标定系数默认值
    .creep_speed_calibration = 1.0f,   // 蠕行速度标定系数默认值
    .inching_speed_calibration = 1.0f, // 寸行速度标定系数默认值
    .calibration_length = 100          // 校准长度默认值100m
};

/* 质量监控配置参数结构 */
typedef struct {
  uint8_t tg_monitor_switch; // TG监控开关 0-关闭 1-开启
  uint16_t tg_min_distance;  // TG最小距离 (um)
  uint16_t tg_max_distance;  // TG最大距离 (um)
  uint16_t tg_min_speed;     // 最小速度 (m/min)

  uint8_t total_monitor_switch; // 总监控开关 0-关闭 1-开启
  // A%S 栏目配置
  uint8_t as_monitor_switch; // A%S监控开关
  uint16_t as_stop_limit;    // A%S停车界限 (%)
  uint16_t as_stop_length;   // A%S停车长度 (%)
  // CV% 栏目配置
  uint8_t cv_monitor_switch; // CV%监控开关
  uint16_t cv_stop_limit;    // CV%停车界限 (%)
  uint16_t cv_stop_length;   // CV%停车长度 (%)
  // 粗节/TP相关配置
  uint16_t tp1_count_limit;   // TP1计数界限
  uint8_t tp2_monitor_switch; // TP2监控开关
  uint16_t tp2_stop_limit;    // TP2停车界限
} QualityConfig;

// 质量配置默认值
static QualityConfig quality_config = {
    .tg_monitor_switch = 0,    // 默认开启TG监控
    .tg_min_distance = 0,      // 默认最小距离0um
    .tg_max_distance = 5000,   // 默认最大距离5000um
    .tg_min_speed = 100,       // 默认最小速度100m/min
    .total_monitor_switch = 1, // 默认开启总监控
    .as_monitor_switch = 1,    // 默认开启A%S监控
    .as_stop_limit = 5,        // A%S停车界限默认5%
    .as_stop_length = 10,      // A%S停车长度默认10%
    .cv_monitor_switch = 1,    // 默认开启CV%监控
    .cv_stop_limit = 8,        // CV%停车界限默认8%
    .cv_stop_length = 15,      // CV%停车长度默认15%
    .tp1_count_limit = 50,     // TP1计数界限默认50
    .tp2_monitor_switch = 1,   // 默认开启TP2监控
    .tp2_stop_limit = 25       // TP2停车界限默认25
};

/* 质量传感器参数结构 */
typedef struct {
  uint16_t zero_voltage;     // 零点电压 (mV)
  uint16_t realtime_voltage; // 实时电压值 (mV)
} QualitySensorConfig;

/* 棉条重量校准参数结构 */
typedef struct {
  uint8_t sample_length;    // 采样长度选项：0=10m, 1=20m, 2=50m, 3=100m
  uint16_t nominal_voltage; // 标定名义电压 (mV)
  float target_weight;      // 目标重量 (g/m)
  float measured_weight;    // 实测重量 (g/m)
} CottonWeightCalConfig;

typedef struct {
  uint16_t gear;         // 齿轮数
  float reduction_ratio; // 减速比
  float diameter;        // 直径 (mm)
} SpeedConfig;

typedef struct {
  float reduction_ratio; // 减速比
  float diameter;        // 直径
} ServoConfig;

static ServoConfig main_servo_config = {1.00f, 100.0f}; // 主伺服默认配置
static ServoConfig evenness_servo_config = {1.00f, 100.0f}; // 匀整伺服默认配置

/* 全局转速配置实例 */
static SpeedConfig t1_config = {
    .gear = 100, .reduction_ratio = 1.0f, .diameter = 30.0f};
static SpeedConfig t2_config = {
    .gear = 100, .reduction_ratio = 1.0f, .diameter = 30.0f};
static SpeedConfig t3_config = {
    .gear = 100, .reduction_ratio = 1.0f, .diameter = 30.0f};

// 全局配置实例
static QualitySensorConfig sensor_config = {.zero_voltage = 0,
                                            .realtime_voltage = 0};

static CottonWeightCalConfig weight_config = {
    .sample_length = 50, // 默认50m
    .nominal_voltage = 2000,
    .target_weight = 25.0f,  // 默认25g/m
    .measured_weight = 25.0f // 默认25g/m
};

// 棉条重量校准任务状态枚举
typedef enum {
  WEIGHT_CAL_STATUS_IDLE = 0,     // 空闲（无任务运行）
  WEIGHT_CAL_STATUS_RUNNING = 1,  // 运行中
  WEIGHT_CAL_STATUS_COMPLETE = 2, // 完成
  WEIGHT_CAL_STATUS_FAILED = 3    // 失败
} WeightCalStatus;

typedef struct {
  WeightCalStatus status;      // 任务状态
  uint8_t progress;            // 任务进度（0-100%）
  uint16_t sample_length;      // 采样长度（m）
  uint16_t current_run_length; // 当前已运行长度（m）
  uint16_t nominal_voltage;    // 标定名义电压（完成后填充）
  char error_msg[64];          // 错误信息（失败时填充）
} WeightCalTaskInfo;

static WeightCalTaskInfo g_weight_cal_task = {.status = WEIGHT_CAL_STATUS_IDLE,
                                              .progress = 0,
                                              .sample_length = 50,
                                              .current_run_length = 0,
                                              .nominal_voltage = 0,
                                              .error_msg = ""};

typedef enum {
  SPEED_CAL_STATUS_IDLE = 0,     // 空闲（无任务运行）
  SPEED_CAL_STATUS_RUNNING = 1,  // 运行中
  SPEED_CAL_STATUS_COMPLETE = 2, // 完成
  SPEED_CAL_STATUS_FAILED = 3    // 失败
} SpeedCalStatus;

typedef struct {
  SpeedCalStatus status;       // 任务状态
  uint8_t progress;            // 任务进度（0-100%）
  uint16_t calibration_length; // 校准长度（m）
  uint16_t current_run_length; // 当前已运行长度（m）
  float rated_speed_cal;       // 额定速度标定系数（完成后填充）
  char error_msg[64];          // 错误信息（失败时填充）
} SpeedCalTaskInfo;

static SpeedCalTaskInfo g_speed_cal_task = {.status = SPEED_CAL_STATUS_IDLE,
                                            .progress = 0,
                                            .calibration_length = 100,
                                            .current_run_length = 0,
                                            .rated_speed_cal = 1.0f,
                                            .error_msg = ""};

static TaskHandle_t xWeightCalTaskHandle = NULL;

static SemaphoreHandle_t xWeightCalMutex = NULL;

static TaskHandle_t xSpeedCalTaskHandle = NULL;
static SemaphoreHandle_t xSpeedCalMutex = NULL;

static const char *ssi_tags[] = {"ip",
                                 "mask",
                                 "gw",
                                 "total_draft_ratio",
                                 "back_draft_ratio",
                                 "dead_zone",
                                 "speed_ref_type",
                                 "servo_speed_ratio",
                                 "rated_speed_calibration",
                                 "creep_speed_calibration",
                                 "inching_speed_calibration",
                                 "working_mode",
                                 "tg_zero",
                                 "tg_ceiling",
                                 "tg_floor",
                                 "tg_current",
                                 "calibration_length",
                                 "tg_monitor_switch",
                                 "tg_min_distance",
                                 "tg_max_distance",
                                 "tg_min_speed",
                                 "total_monitor_switch",
                                 "as_monitor_switch",
                                 "as_stop_limit",
                                 "as_stop_length",
                                 "cv_monitor_switch",
                                 "cv_stop_limit",
                                 "cv_stop_length",
                                 "tp1_count_limit",
                                 "tp2_monitor_switch",
                                 "tp2_stop_limit",
                                 "sensor_zero_voltage",
                                 "sensor_realtime_voltage",
                                 "weight_sample_length",
                                 "weight_nominal_voltage",
                                 "weight_target_weight",
                                 "weight_measured_weight"};

static uint8_t validate_subnet_mask(uint32_t mask) {
  if (mask == 0x00000000 || mask == 0xFFFFFFFF) {
    return 0; /* 全0或全FF无效 */
  }

  uint8_t found_zero = 0;
  for (int i = 31; i >= 0; i--) {
    uint32_t bit = (mask >> i) & 0x01;
    if (bit == 0) {
      found_zero = 1;
    } else {
      if (found_zero) {
        return 0; /* 0后出现1，掩码不合法 */
      }
    }
  }
  return 1; /* 合法掩码 */
}

/* 辅助函数：校验IP地址有效性 */
static uint8_t validate_ip_addr(uint32_t ip) {
  return (ip != 0x00000000 && ip != 0xFFFFFFFF) ? 1 : 0; /* 非全0且非全FF */
}

/* 辅助函数：校验网关有效性 */
static uint8_t validate_gateway(uint32_t gw) {
  return (gw == 0x00000000 || gw != 0xFFFFFFFF)
             ? 1
             : 0; /* 允许0.0.0.0（无网关）或非全FF */
}

static u16_t ssi_handler(int iTag, char *pcInsert, int iInsertLen) {
  // 安全检查：防止缓冲区溢出
  if (iInsertLen <= 0 || pcInsert == NULL) {
    return 0;
  }

  // 清空输出缓冲区（避免脏数据）
  memset(pcInsert, 0, iInsertLen);

  // 1. 通过iTag获取对应的标签名（核心：从数组中拿真实标签名）
  const char *tag_name = NULL;
  if (iTag >= 0 && iTag < LWIP_ARRAYSIZE(ssi_tags)) {
    tag_name = ssi_tags[iTag];
  }

  // 2. 按标签名匹配（而非索引），避免索引错位问题
  if (tag_name != NULL) {
    // 网络参数
    if (strcmp(tag_name, "ip") == 0) {
      snprintf(pcInsert, iInsertLen, "%s",
               ip4addr_ntoa(netif_ip4_addr(&server_netif)));
    } else if (strcmp(tag_name, "mask") == 0) {
      snprintf(pcInsert, iInsertLen, "%s",
               ip4addr_ntoa(netif_ip4_netmask(&server_netif)));
    } else if (strcmp(tag_name, "gw") == 0) {
      snprintf(pcInsert, iInsertLen, "%s",
               ip4addr_ntoa(netif_ip4_gw(&server_netif)));
    }
    // 匀整参数
    else if (strcmp(tag_name, "total_draft_ratio") == 0) {
      snprintf(pcInsert, iInsertLen, "%.2f", current_config.total_draft_ratio);
    } else if (strcmp(tag_name, "back_draft_ratio") == 0) {
      snprintf(pcInsert, iInsertLen, "%.2f", current_config.back_draft_ratio);
    } else if (strcmp(tag_name, "dead_zone") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", current_config.dead_zone);
    } else if (strcmp(tag_name, "magnification_ratio") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", current_config.magnification_ratio);
    } else if (strcmp(tag_name, "speed_ref_type") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", current_config.speed_ref_type);
    } else if (strcmp(tag_name, "servo_speed_ratio") == 0) {
      snprintf(pcInsert, iInsertLen, "%.3f", current_config.servo_speed_ratio);
    } else if (strcmp(tag_name, "rated_speed_calibration") == 0) {
      snprintf(pcInsert, iInsertLen, "%.3f",
               current_config.rated_speed_calibration);
    } else if (strcmp(tag_name, "creep_speed_calibration") == 0) {
      snprintf(pcInsert, iInsertLen, "%.3f",
               current_config.creep_speed_calibration);
    } else if (strcmp(tag_name, "inching_speed_calibration") == 0) {
      snprintf(pcInsert, iInsertLen, "%.3f",
               current_config.inching_speed_calibration);
    } else if (strcmp(tag_name, "working_mode") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", current_config.working_mode);
    }
    // TG标定参数
    else if (strcmp(tag_name, "tg_zero") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", current_config.tg_zero);
    } else if (strcmp(tag_name, "tg_ceiling") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", current_config.tg_ceiling);
    } else if (strcmp(tag_name, "tg_floor") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", current_config.tg_floor);
    } else if (strcmp(tag_name, "tg_current") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", TGCalibrationCurrent);
    } else if (strcmp(tag_name, "calibration_length") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", current_config.calibration_length);
    }
    // 质量配置标签
    else if (strcmp(tag_name, "tg_monitor_switch") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.tg_monitor_switch);
    } else if (strcmp(tag_name, "tg_min_distance") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.tg_min_distance);
    } else if (strcmp(tag_name, "tg_max_distance") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.tg_max_distance);
    } else if (strcmp(tag_name, "tg_min_speed") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.tg_min_speed);
    }
    //
    else if (strcmp(tag_name, "total_monitor_switch") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.total_monitor_switch);
    } else if (strcmp(tag_name, "as_monitor_switch") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.as_monitor_switch);
    } else if (strcmp(tag_name, "as_stop_limit") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.as_stop_limit);
    } else if (strcmp(tag_name, "as_stop_length") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.as_stop_length);
    } else if (strcmp(tag_name, "cv_monitor_switch") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.cv_monitor_switch);
    } else if (strcmp(tag_name, "cv_stop_limit") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.cv_stop_limit);
    } else if (strcmp(tag_name, "cv_stop_length") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.cv_stop_length);
    } else if (strcmp(tag_name, "tp1_count_limit") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.tp1_count_limit);
    } else if (strcmp(tag_name, "tp2_monitor_switch") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.tp2_monitor_switch);
    } else if (strcmp(tag_name, "tp2_stop_limit") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", quality_config.tp2_stop_limit);
    } else if (strcmp(tag_name, "sensor_zero_voltage") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", sensor_config.zero_voltage);
    } else if (strcmp(tag_name, "sensor_realtime_voltage") == 0) {
      // 实时更新电压值
      // sensor_config.realtime_voltage = g_adc_ch1_avg; // 假设使用ADC通道1
      snprintf(pcInsert, iInsertLen, "%d", sensor_config.realtime_voltage);
    }
    // 棉条重量校准参数
    else if (strcmp(tag_name, "weight_sample_length") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", weight_config.sample_length);
    } else if (strcmp(tag_name, "weight_nominal_voltage") == 0) {
      snprintf(pcInsert, iInsertLen, "%d", FrontCalibration);
    } else if (strcmp(tag_name, "weight_target_weight") == 0) {
      snprintf(pcInsert, iInsertLen, "%.2f", weight_config.target_weight);
    } else if (strcmp(tag_name, "weight_measured_weight") == 0) {
      snprintf(pcInsert, iInsertLen, "%.2f", weight_config.measured_weight);
    }
  }

  // 兜底：如果标签匹配失败，返回0
  if (pcInsert[0] == '\0') {
    snprintf(pcInsert, iInsertLen, "0");
  }

  // 返回实际写入的字符数
  return strlen(pcInsert);
  // const char *txt = NULL;
  // char temp_buf[32];

  // switch (iTag) {
  // case 0:
  //     txt = ip4addr_ntoa(netif_ip4_addr(&server_netif));
  //     break;
  // case 1:
  //     txt = ip4addr_ntoa(netif_ip4_netmask(&server_netif));
  //     break;
  // case 2:
  //     txt = ip4addr_ntoa(netif_ip4_gw(&server_netif));
  //     break;
  // case 3:
  //     snprintf(temp_buf, sizeof(temp_buf), "%.2f",
  //     current_config.draft_ratio); txt = temp_buf; break;
  // case 4:
  //     snprintf(temp_buf, sizeof(temp_buf), "%d", current_config.dead_zone);
  //     txt = temp_buf;
  //     break;
  // case 5:
  //     snprintf(temp_buf, sizeof(temp_buf), "%.3f",
  //     current_config.speed_calibration); txt = temp_buf; break;
  // case 6:
  //     snprintf(temp_buf, sizeof(temp_buf), "%d",
  //     current_config.material_thickness); txt = temp_buf; break;
  // case 7:
  //     snprintf(temp_buf, sizeof(temp_buf), "%d",
  //     current_config.working_mode); txt = temp_buf; break;
  // case 8:
  //     snprintf(temp_buf, sizeof(temp_buf), "%d",
  //     current_config.tension_setpoint); txt = temp_buf; break;
  // case 9:  // tg_zero
  //     snprintf(temp_buf, sizeof(temp_buf), "%d", current_config.tg_zero);
  //     txt = temp_buf;
  //     break;
  // case 10: // tg_ceiling
  //     snprintf(temp_buf, sizeof(temp_buf), "%d", current_config.tg_ceiling);
  //     txt = temp_buf;
  //     break;
  // case 11: // tg_floor
  //     snprintf(temp_buf, sizeof(temp_buf), "%d", current_config.tg_floor);
  //     txt = temp_buf;
  //     break;
  // case 12: // tg_current
  //     snprintf(temp_buf, sizeof(temp_buf), "%d", TGCalibrationCurrent);
  //     txt = temp_buf;
  //     break;
  // }

  // if (!txt) txt = "0";
  // return snprintf(pcInsert, iInsertLen, "%s", txt);
}

/* ---------- CGI 回调函数 ---------- */
static const char *cgi_login(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;

  char *username = NULL;
  char *password = NULL;
  // static char response[1024]; // 增大缓冲区
  const char *json_response;
  // int json_len;

  xil_printf("[Web] CGI login called with %d parameters\n", n);

  /* 解析参数 */
  for (int i = 0; i < n; i++) {
    if (strcmp(pc[i], "username") == 0 && pv[i] != NULL) {
      username = pv[i];
    } else if (strcmp(pc[i], "password") == 0 && pv[i] != NULL) {
      password = pv[i];
    }
  }

  if (username && password && authenticate_user(username, password)) {
    xil_printf("[Web] User %s login successful\n", username);

    // json_response =
    // "{\"status\":\"success\",\"message\":\"登录成功\",\"redirect\":\"/index.html\"}";
    // json_len = strlen(json_response);

    // /* 返回完整的HTTP响应 */
    // snprintf(response, sizeof(response),
    //     "HTTP/1.1 200 OK\r\n"
    //     "Content-Type: application/json; charset=utf-8\r\n"
    //     "Set-Cookie: sessionid=auth_ok; Path=/; HttpOnly\r\n"
    //     "Cache-Control: no-cache, no-store\r\n"
    //     "Content-Length: %d\r\n"
    //     "Connection: close\r\n"
    //     "\r\n"  // 空行分隔头和体
    //     "%s", json_len, json_response);
    /* 设置认证状态 */
    // set_auth_status(1);  // 确保有这个函数

    /* 返回重定向URI */
    // return "/index.html";
    json_response = "{\"status\":\"success\",\"message\":\"登录成功\","
                    "\"redirect\":\"/index.html\"}";
    // json_len = strlen(json_response);

    // 写入通用响应缓冲区（替代原有直接返回重定向）
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf), "%s", json_response);

    // 设置响应标记
    g_web_resp_type = 6; // 新增登录响应类型
    web_response_ready_set();

    // 返回通用响应URL
    return "/web_resp.txt";
  } else {
    xil_printf("[Web] Login failed for user %s\n",
               username ? username : "NULL");

    json_response = "{\"status\":\"error\",\"message\":\"用户名或密码错误\"}";
    // json_len = strlen(json_response);

    // snprintf(response, sizeof(response),
    //          "HTTP/1.1 200 OK\r\n"
    //          "Content-Type: application/json; charset=utf-8\r\n"
    //          "Content-Length: %d\r\n"
    //          "Cache-Control: no-cache, no-store\r\n"
    //          "Connection: close\r\n"
    //          "\r\n" // 空行分隔头和体
    //          "%s",
    //          json_len, json_response);
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf), "%s", json_response);

    // 设置响应标记
    g_web_resp_type = 6; // 登录响应类型
    web_response_ready_set();

    return "/web_resp.txt";
  }

  // xil_printf("[Web] CGI response: %s\n", response);
  // return response;
}

static const char *cgi_logout(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;

  /* 清除认证状态 */
  logout_user();

  /* 返回登录页面URI */
  return "/login.html";

  // return "HTTP/1.0 303 See Other\r\nLocation: /login.html\r\n\r\n";
  /* 返回登出成功页面，带重定向 */
  // static char response[512];
  // snprintf(response, sizeof(response),
  //          "<html>"
  //          "<head><title>已登出</title></head>"
  //          "<body>"
  //          "<h2>已成功退出登录</h2>"
  //          "<p>正在跳转到登录页面...</p>"
  //          "<script>"
  //          "setTimeout(function() { window.location.href = '/login.html'; },
  //          1000);"
  //          "</script>"
  //          "</body>"
  //          "</html>");
  // return response;
}

// 新增：模拟TG传感器读取函数（实际项目中替换为硬件驱动）
static int16_t read_tg_sensor_value(void) {
  // 这里替换为你的TG传感器硬件读取逻辑
  // 示例：读取ADC值/传感器寄存器值等
  // 模拟：返回当前实测值（可根据硬件接口修改）
  int16_t tg_raw_value = 0;

  // 示例：如果是ADC读取，替换为实际ADC读取代码
  // tg_raw_value = adc_read(TG_SENSOR_CHANNEL);

  // 模拟值（实际项目删除此段，替换为真实读取）
  // tg_raw_value = (int16_t)(rand() % (6000 - 2000 + 1)) + 2000; //
  // 2000-6000范围模拟

  tg_raw_value = g_adc_ch0_avg;

  return tg_raw_value;
}

static const char *cgi_tgcali(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  char *cal_type = NULL;

  int need_write_eeprom = 0;

  // 1. 解析标定类型参数（zero/ceiling/floor）
  for (int i = 0; i < n; i++) {
    if (strcmp(pc[i], "type") == 0 && pv[i] != NULL) {
      cal_type = pv[i];
      break;
    }
  }

  if (cal_type == NULL) {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf), "错误：未指定标定类型");
  } else {
    // 读取当前TG传感器实测值
    int16_t current_tg_value = read_tg_sensor_value();
    xil_printf("[TG Calibration] 读取到当前TG值: %d ×0.001um\n",
               current_tg_value);

    // 根据类型写入对应参数
    if (strcmp(cal_type, "zero") == 0) {
      current_config.tg_zero = current_tg_value;
      TGCalibrationZero = current_tg_value;
      need_write_eeprom = 1;
      snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
               "零点标定成功！写入值: %d ×0.001um", current_tg_value);
    } else if (strcmp(cal_type, "ceiling") == 0) {
      current_config.tg_ceiling = current_tg_value;
      TGCalibrationCeiling = current_tg_value;
      need_write_eeprom = 1;
      snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
               "上限标定成功！写入值: %d ×0.001um", current_tg_value);
    } else if (strcmp(cal_type, "floor") == 0) {
      current_config.tg_floor = current_tg_value;
      TGCalibrationFloor = current_tg_value;
      need_write_eeprom = 1;
      snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
               "下限标定成功！写入值: %d ×0.001um", current_tg_value);
    } else {
      snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
               "错误：无效的标定类型 %s", cal_type);
    }

    // 更新实时标定值
    TGCalibrationCurrent = current_tg_value;

    if (need_write_eeprom) {
      int index = 0;
      u16 eeprom_addr = 0x00;
      int modbus_eeprom_index = 0;
      u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
      memset(WriteBuffer, 0, sizeof(WriteBuffer)); // 清空缓冲区，防止脏数据

      // 1. 确定对应变量的EEPROM存储地址（需和device_data_init读取地址一致）
      if (strcmp(cal_type, "zero") == 0) {
        // 示例：TGCalibrationZero 存储地址 0x102C（可根据你的实际读取地址修改）
        eeprom_addr = 0x1018;
        modbus_eeprom_index = 12;
      } else if (strcmp(cal_type, "ceiling") == 0) {
        // 示例：TGCalibrationCeiling 存储地址
        // 0x102E（每个u16占2字节，依次递增）
        eeprom_addr = 0x101A;
        modbus_eeprom_index = 13;
      } else if (strcmp(cal_type, "floor") == 0) {
        // 示例：TGCalibrationFloor 存储地址 0x1030
        eeprom_addr = 0x101C;
        modbus_eeprom_index = 14;
      }

      WriteBuffer[index++] = (u8)(eeprom_addr >> 8);
      WriteBuffer[index++] = (u8)(eeprom_addr);

      // 3. 写入标定值（低字节在前，高字节在后，和读取格式对齐，兼容int16_t）
      WriteBuffer[index++] = (u8)((u16)current_tg_value & 0xFF);
      WriteBuffer[index++] = (u8)((u16)current_tg_value >> 8);

      int eeprom_status = EepromWriteData(WriteBuffer, index);
      if (eeprom_status == XST_SUCCESS) {

        usSRegHoldEEPROMBuf[modbus_eeprom_index] = current_tg_value;
        xil_printf(
            "[TG Calibration] 标定值成功写入EEPROM地址 0x%04X（共%d字节）\n",
            eeprom_addr, index);
      } else {
        xil_printf("[TG Calibration] 标定值写入EEPROM失败！状态码：%d\n",
                   eeprom_status);
      }
    }
  }

  g_web_resp_type = 3;  // 新增TG标定响应类型
  web_response_ready_set(); // 标记响应就绪

  // 调试日志
  xil_printf("[TG Calibration] %s\n", g_web_resp_buf);

  // 6. 核心：返回通用响应URL（由fs_open_custom处理完整HTTP响应）
  return "/web_resp.txt";
}

static const char *cgi_sensorcali(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  char *cal_type = NULL;

  // 解析校准类型参数
  for (int i = 0; i < n; i++) {
    if (strcmp(pc[i], "type") == 0 && pv[i] != NULL) {
      cal_type = pv[i];
      break;
    }
  }

  if (cal_type == NULL) {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf), "错误：未指定校准类型");
  } else {
    // 读取当前传感器电压值（使用ADC通道1）
    sensor_config.realtime_voltage = g_adc_ch1_avg;
    xil_printf("[Sensor Calibration] 读取到当前电压值: %d mV\n",
               sensor_config.realtime_voltage);

    // 零点校准
    if (strcmp(cal_type, "zero") == 0) {
      sensor_config.zero_voltage = sensor_config.realtime_voltage;
      ZeroVoltage = sensor_config.realtime_voltage;
      snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
               "零点校准成功！写入值: %d mV", sensor_config.realtime_voltage);
    } else {
      snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
               "错误：无效的校准类型 %s", cal_type);
    }

    SensorCalibrationCurrent = sensor_config.realtime_voltage;

    int index = 0;
    u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
    memset(WriteBuffer, 0, sizeof(WriteBuffer)); // 清空缓冲区，防止脏数据

    WriteBuffer[index++] = (u8)(0x101E >> 8);
    WriteBuffer[index++] = (u8)(0x101E);

    // 3. 写入标定值（低字节在前，高字节在后，和读取格式对齐，兼容int16_t）
    WriteBuffer[index++] = (u8)((u16)SensorCalibrationCurrent & 0xFF);
    WriteBuffer[index++] = (u8)((u16)SensorCalibrationCurrent >> 8);

    int eeprom_status = EepromWriteData(WriteBuffer, index);
    if (eeprom_status == XST_SUCCESS) {

      usSRegHoldEEPROMBuf[15] = SensorCalibrationCurrent;
      xil_printf(
          "[Sensor Calibration] 标定值成功写入EEPROM地址 0x%04X（共%d字节）\n",
          0x101B, index);
    } else {
      xil_printf("[Sensor Calibration] 标定值写入EEPROM失败！状态码：%d\n",
                 eeprom_status);
    }
  }

  g_web_resp_type = 7; // 7=传感器校准响应
  web_response_ready_set();

  xil_printf("[Sensor Calibration] %s\n", g_web_resp_buf);
  return "/web_resp.txt";
}

static const char *cgi_getip(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv; // 屏蔽未使用参数警告

  // 1. 获取原始倒序数值（你的系统存储格式：主机字节序）
  const ip4_addr_t *ip_addr = netif_ip4_addr(&server_netif);
  const ip4_addr_t *netmask_addr = netif_ip4_netmask(&server_netif);
  const ip4_addr_t *gw_addr = netif_ip4_gw(&server_netif);

  // 2. 提取原始32位数值（保留你的倒序，不做任何修正）
  uint32_t ip_val = ip_addr ? ip_addr->addr : 0; // 0x0F0AA8C0（你的原始值）
  uint32_t mask_val =
      netmask_addr ? netmask_addr->addr : 0; // 0x00FFFFFF（你的原始值）
  uint32_t gw_val = gw_addr ? gw_addr->addr : 0; // 0x010AA8C0（你的原始值）

  // 3. 按「倒序」解析为点分十进制（核心匹配你的系统逻辑）
  char ip_str[16] = "0.0.0.0";
  char mask_str[16] = "255.255.255.0";
  char gw_str[16] = "0.0.0.0";

  // ✅ IP解析（倒序：低字节→高字节）
  if (ip_val != 0) {
    snprintf(ip_str, sizeof(ip_str), "%d.%d.%d.%d",
             ip_val & 0xFF,          // 0x0F → 15
             (ip_val >> 8) & 0xFF,   // 0x0A → 10
             (ip_val >> 16) & 0xFF,  // 0xA8 → 168
             (ip_val >> 24) & 0xFF); // 0xC0 → 192
    // 最终：192.168.10.15（匹配你的倒序逻辑）
  }

  // ✅ 掩码解析（倒序：低字节→高字节）
  if (mask_val != 0) {
    snprintf(mask_str, sizeof(mask_str), "%d.%d.%d.%d",
             mask_val & 0xFF,          // 0xFF → 255
             (mask_val >> 8) & 0xFF,   // 0xFF → 255
             (mask_val >> 16) & 0xFF,  // 0xFF → 255
             (mask_val >> 24) & 0xFF); // 0x00 → 0
    // 最终：255.255.255.0（正确解析你的0x00FFFFFF）
  }

  // ✅ 网关解析（倒序：低字节→高字节）
  if (gw_val != 0) {
    snprintf(gw_str, sizeof(gw_str), "%d.%d.%d.%d",
             gw_val & 0xFF,          // 0x01 → 1
             (gw_val >> 8) & 0xFF,   // 0x0A → 10
             (gw_val >> 16) & 0xFF,  // 0xA8 → 168
             (gw_val >> 24) & 0xFF); // 0xC0 → 192
    // 最终：192.168.10.1（匹配你的倒序逻辑）
  }

  // 调试日志（仅显示，不修改原始值）
  xil_printf(
      "[CGI_GETIP] 原始值(16进制) - IP: 0x%08X, Mask: 0x%08X, GW: 0x%08X\n",
      ip_val, mask_val, gw_val);
  xil_printf("[CGI_GETIP] 倒序解析后     - IP: %s, Mask: %s, GW: %s\n", ip_str,
             mask_str, gw_str);

  // 4. 写入通用缓冲区（前端能正确解析）
  snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
           "IP: %s\n"
           "Mask: %s\n"
           "Gateway: %s",
           ip_str, mask_str, gw_str);

  // 5. 设置响应标记（避免404）
  g_web_resp_type = 4;
  web_response_ready_set();

  // 6. 返回通用URL（由fs_open_custom统一处理）
  return "/web_resp.txt";
}

static const char *cgi_getevenness(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;
  //  // 1. 增大缓冲区到足够大小（1024字节，容纳完整HTTP响应）
  // static char buf[1024];
  // static SemaphoreHandle_t buf_mutex = NULL;

  // // 初始化互斥锁（仅第一次调用时）
  // if (buf_mutex == NULL) {
  //     buf_mutex = xSemaphoreCreateMutex();
  // }

  // // 2. 加锁保护缓冲区
  // if (buf_mutex != NULL) {
  //     xSemaphoreTake(buf_mutex, pdMS_TO_TICKS(100));
  // }

  // // 第一步：拼接参数内容（纯文本部分）
  // char content[512];
  // int content_len = snprintf(content, sizeof(content),
  //          "draft_ratio: %.2f\r\n"
  //          "dead_zone: %d\r\n"
  //          "speed_calibration: %.3f\r\n"
  //          "material_thickness: %d\r\n"
  //          "working_mode: %d\r\n"
  //          "tension_setpoint: %d\r\n"
  //          "tg_zero: %d\r\n"
  //          "tg_ceiling: %d\r\n"
  //          "tg_floor: %d\r\n"
  //          "tg_current: %d\r\n",
  //          current_config.draft_ratio,
  //          current_config.dead_zone,
  //          current_config.speed_calibration,
  //          current_config.material_thickness,
  //          current_config.working_mode,
  //          current_config.tension_setpoint,
  //          current_config.tg_zero,
  //          current_config.tg_ceiling,
  //          current_config.tg_floor,
  //          TGCalibrationCurrent);

  // // 第二步：拼接完整的HTTP响应（关键！）
  // int http_len = snprintf(buf, sizeof(buf),
  //          "HTTP/1.1 200 OK\r\n"          // 状态码
  //          "Content-Type: text/plain\r\n" // 内容类型（纯文本）
  //          "Content-Length: %d\r\n"       // 内容长度（必须）
  //          "Connection: close\r\n"        // 关闭连接
  //          "Cache-Control: no-cache\r\n"  // 禁止缓存
  //          "\r\n"                         // 空行分隔Header和Body
  //          "%s",                          // 实际参数内容
  //          content_len, content);

  // // 安全检查：确保写入未溢出
  // if (http_len < 0 || http_len >= sizeof(buf)) {
  //     snprintf(buf, sizeof(buf),
  //              "HTTP/1.1 500 Internal Error\r\n"
  //              "Content-Type: text/plain\r\n"
  //              "Content-Length: 22\r\n"
  //              "\r\n"
  //              "Error: Buffer overflow");
  // }

  // // 3. 解锁
  // if (buf_mutex != NULL) {
  //     xSemaphoreGive(buf_mutex);
  // }

  // // 调试日志（可保留）
  // xil_printf("[CGI] getevenness HTTP response:\n%s\n", buf);
  // return buf;

  current_config.total_draft_ratio = TotalDraftMultiple / 100.0f;
  current_config.back_draft_ratio = RearDraft / 100.0f;
  current_config.dead_zone = DeadZoneLength;
  current_config.magnification_ratio = MagnificationRatio;
  current_config.d_ratio_range = DValue;
  current_config.speed_ref_type = SpeedRefType;
  current_config.servo_speed_ratio = ServoSpeedRatio / 100.0f;
  current_config.working_mode = WorkingMode;
  current_config.calibration_length = CalibrationLength;
  weight_config.sample_length = SampleLength;

  current_config.tg_zero = TGCalibrationZero;
  current_config.tg_ceiling = TGCalibrationCeiling;
  current_config.tg_floor = TGCalibrationFloor;

  sensor_config.zero_voltage = ZeroVoltage;

  t1_config.gear = T1Gear;
  t1_config.reduction_ratio =
      T1ReductionRatio / 100.0f;            // 0.01 精度还原为 float
  t1_config.diameter = T1Diameter / 100.0f; // 0.01 mm 精度还原为 float
  t2_config.gear = T2Gear;
  t2_config.reduction_ratio = T2ReductionRatio / 100.0f;
  t2_config.diameter = T2Diameter / 100.0f;
  t3_config.gear = T3Gear;
  t3_config.reduction_ratio = T3ReductionRatio / 100.0f;
  t3_config.diameter = T3Diameter / 100.0f;
  main_servo_config.reduction_ratio = MainServoReductionRatio / 100.0f;
  main_servo_config.diameter = MainServoDiameter / 100.0f;
  evenness_servo_config.reduction_ratio = EvennessServoReductionRatio / 100.0f;
  evenness_servo_config.diameter = EvennessServoDiameter / 100.0f;

  snprintf(
      g_web_resp_buf, sizeof(g_web_resp_buf),
      "total_draft_ratio: %.2f\n"
      "back_draft_ratio: %.2f\n"
      "dead_zone: %d\n"
      "magnification_ratio: %d\n"
      "d_ratio_range: %d\n"
      "speed_ref_type: %d\n"
      "servo_speed_ratio: %.3f\n"
      "rated_speed: %u\n"
      "creep_speed: %u\n"
      "inching_speed: %u\n"
      "rated_speed_calibration: %.3f\n"
      "creep_speed_calibration: %.3f\n"
      "inching_speed_calibration: %.3f\n"
      "calibration_length: %d\n"
      "working_mode: %d\n"
      "tg_zero: %d\n"
      "tg_ceiling: %d\n"
      "tg_floor: %d\n"
      "tg_current: %d\n"
      "sensor_zero_voltage: %d\n"
      "sensor_realtime_voltage: %d\n"
      "weight_sample_length: %d\n"
      "weight_nominal_voltage: %d\n"
      "weight_target_weight: %.2f\n"
      "weight_adjustment_coefficient: %.3f\n"
      "start_weight_coefficient: %.3f\n"
      "stop_weight_coefficient: %.3f\n"
      "t1_gear: %d\n"
      "t1_reduction_ratio: %.2f\n"
      "t1_diameter: %.1f\n"
      "t2_gear: %d\n"
      "t2_reduction_ratio: %.2f\n"
      "t2_diameter: %.1f\n"
      "t3_gear: %d\n"
      "t3_reduction_ratio: %.2f\n"
      "t3_diameter: %.1f\n"
      "main_servo_reduction_ratio: %.2f\n"
      "main_servo_diameter: %.1f\n"
      "evenness_servo_reduction_ratio: %.2f\n"
      "evenness_servo_diameter: %.1f",
      current_config.total_draft_ratio, current_config.back_draft_ratio,
      current_config.dead_zone, current_config.magnification_ratio,
      current_config.d_ratio_range, current_config.speed_ref_type,
      current_config.servo_speed_ratio,
      (unsigned)RatedSpeed, (unsigned)CreepSpeed, (unsigned)InchingSpeed,
      RatedSpeedCalibration / 1000.0,
      CreepSpeedCalibration / 1000.0,
      InchingSpeedCalibration / 1000.0,
      current_config.calibration_length, current_config.working_mode,
      current_config.tg_zero, current_config.tg_ceiling,
      current_config.tg_floor, TGCalibrationCurrent, sensor_config.zero_voltage,
      SensorCalibrationCurrent, weight_config.sample_length,
      FrontCalibration, PresetWeight / 100.0,
      WeightAdjustmentCoefficient / 1000.0, StartCompCoeff / 1000.0,
      StopCompCoeff / 1000.0,
      t1_config.gear, t1_config.reduction_ratio, t1_config.diameter,
      t2_config.gear, t2_config.reduction_ratio, t2_config.diameter,
      t3_config.gear, t3_config.reduction_ratio, t3_config.diameter,
      main_servo_config.reduction_ratio, main_servo_config.diameter,
      evenness_servo_config.reduction_ratio, evenness_servo_config.diameter);

  // 2. 标记响应类型和就绪状态
  g_web_resp_type = 1; // 1=匀整参数响应
  web_response_ready_set();

  // 3. 返回通用响应URL
  return "/web_resp.txt";
}

static const char *cgi_setevenness(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;

  EvennessConfig new_config = current_config;
  int update_count = 0;

  /* 解析表单参数 */
  for (int i = 0; i < n; i++) {
    if (strcmp(pc[i], "total_draft_ratio") == 0 && pv[i] != NULL) {
      float value = atof(pv[i]);
      if (value >= 1.0f && value <= 10.0f) {
        new_config.total_draft_ratio = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "back_draft_ratio") == 0 && pv[i] != NULL) {
      float value = atof(pv[i]);
      if (value >= 1.0f && value <= 10.0f) {
        new_config.back_draft_ratio = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "dead_zone") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 600 && value <= 1500) {
        new_config.dead_zone = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "magnification_ratio") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 80 && value <= 120) {
        new_config.magnification_ratio = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "d_ratio_range") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 0 && value <= 50) {
        new_config.d_ratio_range = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "speed_ref_type") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value == 0 || value == 1) {
        new_config.speed_ref_type = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "servo_speed_ratio") == 0 && pv[i] != NULL) {
      float value = atof(pv[i]);
      if (value >= 0.1f && value <= 10.0f) {
        new_config.servo_speed_ratio = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "rated_speed") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value > 0 && value <= 2000) {
        RatedSpeed = (u16)value;
        usSRegHoldEEPROMBuf[12] = RatedSpeed;
        update_count++;
      }
    } else if (strcmp(pc[i], "creep_speed") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value > 0 && value <= 2000) {
        CreepSpeed = (u16)value;
        usSRegHoldEEPROMBuf[13] = CreepSpeed;
        update_count++;
      }
    } else if (strcmp(pc[i], "inching_speed") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value > 0 && value <= 2000) {
        InchingSpeed = (u16)value;
        usSRegHoldEEPROMBuf[14] = InchingSpeed;
        update_count++;
      }
      // } else if (strcmp(pc[i], "rated_speed_calibration") == 0 && pv[i] !=
      // NULL) {
      //   float value = atof(pv[i]);
      //   if (value >= 0.1f && value <= 2.0f) {
      //     new_config.rated_speed_calibration = value;
      //     update_count++;
      //   }
      // } else if (strcmp(pc[i], "creep_speed_calibration") == 0 && pv[i] !=
      // NULL) {
      //   float value = atof(pv[i]);
      //   if (value >= 0.1f && value <= 2.0f) {
      //     new_config.creep_speed_calibration = value;
      //     update_count++;
      //   }
      // } else if (strcmp(pc[i], "inching_speed_calibration") == 0 &&
      //            pv[i] != NULL) {
      //   float value = atof(pv[i]);
      //   if (value >= 0.1f && value <= 2.0f) {
      //     new_config.inching_speed_calibration = value;
      //     update_count++;
      //   }
    } else if (strcmp(pc[i], "calibration_length") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value == 100 || value == 200) {
        new_config.calibration_length = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "working_mode") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 0 && value <= 4) {
        new_config.working_mode = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "weight_sample_length") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 10 && value <= 200) {
        weight_config.sample_length = value;
        update_count++;
      }
    }
    // } else if (strcmp(pc[i], "tg_zero") == 0 && pv[i] != NULL) {
    //   int value = atoi(pv[i]);
    //   if (value >= -10000 && value <= 10000) {
    //     new_config.tg_zero = value;
    //     TGCalibrationZero = value;
    //     update_count++;
    //   }
    // } else if (strcmp(pc[i], "tg_ceiling") == 0 && pv[i] != NULL) {
    //   int value = atoi(pv[i]);
    //   if (value >= -10000 && value <= 10000) {
    //     new_config.tg_ceiling = value;
    //     TGCalibrationCeiling = value;
    //     update_count++;
    //   }
    // } else if (strcmp(pc[i], "tg_floor") == 0 && pv[i] != NULL) {
    //   int value = atoi(pv[i]);
    //   if (value >= -10000 && value <= 10000) {
    //     new_config.tg_floor = value;
    //     TGCalibrationFloor = value;
    //     update_count++;
    //   }
    // }
  }

  if (update_count > 0) {
    current_config = new_config;
    xil_printf("[Web] Evenness configuration updated:\n");
    xil_printf("  Total Draft Ratio: %.2f\n", current_config.total_draft_ratio);
    xil_printf("  Back Draft Ratio: %.2f\n", current_config.back_draft_ratio);
    xil_printf("  Dead Zone: %d mm\n", current_config.dead_zone);
    xil_printf("  Magnification Ratio: %d \n",
               current_config.magnification_ratio);
    xil_printf("  D Ratio Range: %d \n", current_config.d_ratio_range);
    xil_printf("  Speed Ref Type: %d (0=罗拉,1=伺服)\n",
               current_config.speed_ref_type);
    xil_printf("  Servo Speed Ratio: %.3f\n", current_config.servo_speed_ratio);
    xil_printf("  Calibration Length: %d m\n",
               current_config.calibration_length);
    xil_printf("  Working Mode: %d\n", current_config.working_mode);
    xil_printf("  Weight Sample Length: %d m\n", weight_config.sample_length);

    RearDraft = (u16)(current_config.back_draft_ratio * 100.0f);
    TotalDraftMultiple = (u16)(current_config.total_draft_ratio * 100.0f);
    DeadZoneLength = (u16)current_config.dead_zone;
    MagnificationRatio = (u16)current_config.magnification_ratio; // 直接赋值
    DValue = (u16)current_config.d_ratio_range;
    SpeedRefType = (u16)current_config.speed_ref_type; // 直接赋值
    ServoSpeedRatio =
        (u16)(current_config.servo_speed_ratio * 100.0f); // float×100→u16
    WorkingMode = (u16)current_config.working_mode;       // 直接赋值
    CalibrationLength = (u16)current_config.calibration_length; // 直接赋值
    SampleLength = (u16)weight_config.sample_length;            // 直接赋值
    int modbus_eeprom_index = 2;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = RearDraft;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = TotalDraftMultiple;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = DeadZoneLength;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = MagnificationRatio;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = DValue;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = SpeedRefType;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = ServoSpeedRatio;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = WorkingMode;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = CalibrationLength;
    usSRegHoldEEPROMBuf[modbus_eeprom_index++] = SampleLength;
    int index = 0;
    u16 initialAddress = 0x1000; // 牵伸倍数存储的起始地址（与原有代码一致）
    u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
    memset(WriteBuffer, 0, sizeof(WriteBuffer)); // 清空写入缓冲区，防止脏数据

    // 1. 写入 EEPROM 目标地址（高位在前，低位在后）
    WriteBuffer[index++] = (u8)(initialAddress >> 8);
    WriteBuffer[index++] = (u8)(initialAddress);

    // 2. 跳过 StateQuantity、Reserve（对应原有 ptr[0]、ptr[1]，共 4 字节）
    // 若需要同步更新这两个值，可补充写入，此处保持原有逻辑跳过
    index += 4;

    // 3. 写入 RearDraft（低字节在前，高字节在后，与原有写入格式一致）
    WriteBuffer[index++] = (u8)(RearDraft & 0xFF);
    WriteBuffer[index++] = (u8)(RearDraft >> 8);

    // 4. 写入 TotalDraftMultiple（低字节在前，高字节在后）
    WriteBuffer[index++] = (u8)(TotalDraftMultiple & 0xFF);
    WriteBuffer[index++] = (u8)(TotalDraftMultiple >> 8);
    WriteBuffer[index++] = (u8)(DeadZoneLength & 0xFF);
    WriteBuffer[index++] = (u8)(DeadZoneLength >> 8);
    WriteBuffer[index++] = (u8)(MagnificationRatio & 0xFF);
    WriteBuffer[index++] = (u8)(MagnificationRatio >> 8);
    WriteBuffer[index++] = (u8)(DValue & 0xFF);
    WriteBuffer[index++] = (u8)(DValue >> 8);
    WriteBuffer[index++] = (u8)(SpeedRefType & 0xFF);
    WriteBuffer[index++] = (u8)(SpeedRefType >> 8);
    WriteBuffer[index++] = (u8)(ServoSpeedRatio & 0xFF);
    WriteBuffer[index++] = (u8)(ServoSpeedRatio >> 8);
    WriteBuffer[index++] = (u8)(WorkingMode & 0xFF);
    WriteBuffer[index++] = (u8)(WorkingMode >> 8);
    WriteBuffer[index++] = (u8)(CalibrationLength & 0xFF);
    WriteBuffer[index++] = (u8)(CalibrationLength >> 8);
    WriteBuffer[index++] = (u8)(SampleLength & 0xFF);
    WriteBuffer[index++] = (u8)(SampleLength >> 8);
    WriteBuffer[index++] = (u8)(RatedSpeed & 0xFF);
    WriteBuffer[index++] = (u8)(RatedSpeed >> 8);
    WriteBuffer[index++] = (u8)(CreepSpeed & 0xFF);
    WriteBuffer[index++] = (u8)(CreepSpeed >> 8);
    WriteBuffer[index++] = (u8)(InchingSpeed & 0xFF);
    WriteBuffer[index++] = (u8)(InchingSpeed >> 8);

    // 5. 调用 EEPROM
    // 写函数，完成写入（仅写入必要的牵伸倍数数据，无需重写整个页）
    int EepromStatus = EepromWriteData(WriteBuffer, index);
    if (EepromStatus == XST_SUCCESS) {
      xil_printf("[Web] 牵伸倍数数据成功写入 EEPROM 地址 0x%04X\n",
                 initialAddress);
    } else {
      xil_printf("[Web] 牵伸倍数数据写入 EEPROM 失败！状态码：%d\n",
                 EepromStatus);
      // 写入失败不影响配置更新，仅打印日志提示
    }

    // 写入全局响应缓冲区，替代原有静态局部缓冲区response
    snprintf(
        g_web_resp_buf, sizeof(g_web_resp_buf),
        "Evenness configuration updated successfully (%d parameters changed)",
        update_count);
  } else {
    // 写入全局响应缓冲区
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "No valid parameters to update");
  }

  /* 设置响应标记（与其他CGI函数保持一致，自定义响应类型8=匀整参数设置响应） */
  g_web_resp_type = 8;
  web_response_ready_set();

  /* 核心：返回通用响应路径，由fs_open_custom处理完整HTTP响应 */
  return "/web_resp.txt";
}

static const char *cgi_text_response(const char *message) {
  snprintf(g_web_resp_buf, sizeof(g_web_resp_buf), "%s", message);
  g_web_resp_type = 0;
  web_response_ready_set();
  return "/web_resp.txt";
}

static const char *cgi_setip(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;

  /* 认证检查 */
  if (check_authentication("/setip") != AUTH_AUTHENTICATED) {
    return "/login.html";
  }

  ip_addr_t ip, gw, msk;
  ip.addr = 0;
  gw.addr = 0;
  msk.addr = 0;
  static char response[256];

  /* 解析表单参数 */
  for (int i = 0; i < n; i++) {
    if (strcmp(pc[i], "ip") == 0 && pv[i] != NULL) {
      if (!ipaddr_aton(pv[i], &ip)) {
        snprintf(response, sizeof(response), "Invalid IP address: %s\r\n",
                 pv[i]);
        return cgi_text_response(response);
      }
    }
    if (strcmp(pc[i], "msk") == 0 && pv[i] != NULL) {
      if (!ipaddr_aton(pv[i], &msk)) {
        snprintf(response, sizeof(response), "Invalid subnet mask: %s\r\n",
                 pv[i]);
        return cgi_text_response(response);
      }
    }
    if (strcmp(pc[i], "gw") == 0 && pv[i] != NULL) {
      if (!ipaddr_aton(pv[i], &gw)) {
        snprintf(response, sizeof(response), "Invalid gateway: %s\r\n", pv[i]);
        return cgi_text_response(response);
      }
    }
  }

  /* 校验IP配置有效性（与lwip_init_task.c保持一致） */
  uint32_t ip_host = ntohl(ip.addr);
  uint32_t mask_host = ntohl(msk.addr);
  uint32_t gw_host = ntohl(gw.addr);

  if (!validate_ip_addr(ip_host)) {
    snprintf(
        response, sizeof(response),
        "Invalid IP address: %s (cannot be 0.0.0.0 or 255.255.255.255)\r\n",
        ip4addr_ntoa(&ip));
    return cgi_text_response(response);
  }

  if (!validate_subnet_mask(mask_host)) {
    snprintf(
        response, sizeof(response),
        "Invalid subnet mask: %s (must be continuous 1s followed by 0s)\r\n",
        ip4addr_ntoa(&msk));
    return cgi_text_response(response);
  }

  if (!validate_gateway(gw_host)) {
    snprintf(response, sizeof(response),
             "Invalid gateway: %s (cannot be 255.255.255.255)\r\n",
             ip4addr_ntoa(&gw));
    return cgi_text_response(response);
  }

  /* 按照 lwip_init_task.c 格式保存到 EEPROM 0x100 */
  uint16_t eeprom_target_addr = 0x100; /* 与加载地址一致 */
  uint16_t eeprom_addr_be = htons(eeprom_target_addr); /* 大端序存储地址 */

  u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
  memset(WriteBuffer, 0, sizeof(WriteBuffer)); /* 清空缓冲区 */
  memcpy(WriteBuffer, &eeprom_addr_be, 2); /* 前2字节：EEPROM地址（大端序） */
  memcpy(WriteBuffer + 2, &ip.addr, 4);  /* IP地址（网络字节序） */
  memcpy(WriteBuffer + 6, &msk.addr, 4); /* 子网掩码（网络字节序） */
  memcpy(WriteBuffer + 10, &gw.addr, 4); /* 网关（网络字节序） */

  /* 写入EEPROM（14字节：2字节地址 + 12字节IP配置） */
  if (EepromWriteData(WriteBuffer, 14) == XST_SUCCESS) {
    /* 立即应用新IP配置 */
    netif_set_addr(&server_netif, ip_2_ip4(&ip), ip_2_ip4(&msk), ip_2_ip4(&gw));

    /* 更新全局保存的地址 */
    saved_addr.ip = ip;
    saved_addr.netmask = msk;
    saved_addr.gw = gw;
    saved_addr.valid = 1;

    xil_printf("[Web] IP configuration saved to EEPROM 0x100:\n");
    xil_printf("  IP: %s\n", ip4addr_ntoa(&ip));
    xil_printf("  Mask: %s\n", ip4addr_ntoa(&msk));
    xil_printf("  Gateway: %s\n", ip4addr_ntoa(&gw));

    /* 303重定向回首页 */
    return "/ip_saved.txt";
  } else {
    snprintf(response, sizeof(response), "Failed to write to EEPROM!\r\n");
    xil_printf("[Web] EEPROM write failed when saving IP config\n");
    return cgi_text_response(response);
  }
}

static const char *cgi_gettg(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv; // 屏蔽未使用参数警告

  // 1. 实时更新TG当前值（调用硬件读取函数）
  TGCalibrationCurrent = read_tg_sensor_value();
  SensorCalibrationCurrent = g_adc_ch1_avg;

  // 2. 构造TG值内容到通用缓冲区（纯数字）
  snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
           "tg_value:%d;sensor_value:%d", TGCalibrationCurrent,
           SensorCalibrationCurrent);
  // 3. 标记响应类型和就绪状态
  g_web_resp_type = 2; // 2=TG值响应
  web_response_ready_set();

  // 4. 返回通用响应URL
  return "/web_resp.txt";
}

static QualityConfig current_quality_config(void)
{
  return (QualityConfig){
      .tg_monitor_switch = TGMonitorSwitch,
      .tg_min_distance = TGMinDistance,
      .tg_max_distance = TGMaxDistance,
      .tg_min_speed = TGMinSpeed,
      .total_monitor_switch = TotalMonitorSwitch,
      .as_monitor_switch = ASMonitorSwitch,
      .as_stop_limit = ASStopLimit,
      .as_stop_length = ASStopLength,
      .cv_monitor_switch = CVMonitorSwitch,
      .cv_stop_limit = CVStopLimit,
      .cv_stop_length = CVStopLength,
      .tp1_count_limit = TP1CountLimit,
      .tp2_monitor_switch = TP2MonitorSwitch,
      .tp2_stop_limit = TP2StopLimit,
  };
}

static const char *cgi_getquality(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;

  QualityConfig config = current_quality_config();
  snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
           "tg_monitor_switch: %d\n"
           "tg_min_distance: %d\n"
           "tg_max_distance: %d\n"
           "tg_min_speed: %d\n"
           "total_monitor_switch: %d\n"
           "as_monitor_switch: %d\n"
           "as_stop_limit: %.2f\n"
           "as_stop_length: %d\n"
           "cv_monitor_switch: %d\n"
           "cv_stop_limit: %.2f\n"
           "cv_stop_length: %d\n"
           "tp1_count_limit: %.2f\n"
           "tp2_monitor_switch: %d\n"
           "tp2_stop_limit: %.2f",
           config.tg_monitor_switch, config.tg_min_distance,
           config.tg_max_distance, config.tg_min_speed,
           config.total_monitor_switch,
           config.as_monitor_switch, config.as_stop_limit / 100.0,
           config.as_stop_length, config.cv_monitor_switch,
           config.cv_stop_limit / 100.0, config.cv_stop_length,
           config.tp1_count_limit / 100.0, config.tp2_monitor_switch,
           config.tp2_stop_limit / 100.0);

  g_web_resp_type = 5; // 5=质量配置响应
  web_response_ready_set();

  return "/web_resp.txt";
}

static const char *cgi_getruntime(int idx, int n, char *pc[], char *pv[]) {
  Cpu0RealtimeSnapshot snapshot;
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;

  if (!cpu0_realtime_snapshot_read(&snapshot)) {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"valid\":0,\"reason\":\"inconsistent_snapshot\"}");
  } else {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"valid\":%u,\"alarm_bits\":%u,\"stop_request\":%u,"
             "\"output_thickness_um\":%u,\"primary_speed_milli\":%u,"
             "\"secondary_speed_milli\":%u,\"thickness_raw\":%u,"
             "\"position_mm\":%u,\"sample_sequence\":%u,\"pdo_valid\":%u}",
             snapshot.pdo_valid ? 1U : 0U,
             (unsigned)snapshot.alarm_bits,
             snapshot.stop_request ? 1U : 0U,
             (unsigned)snapshot.output_thickness_um,
             (unsigned)snapshot.primary_speed_milli,
             (unsigned)snapshot.secondary_speed_milli,
             (unsigned)snapshot.thickness_raw,
             (unsigned)snapshot.position_mm,
             (unsigned)snapshot.sample_sequence,
             snapshot.pdo_valid ? 1U : 0U);
  }
  g_web_resp_type = 6;
  web_response_ready_set();
  return "/web_resp.txt";
}

// 设置质量配置参数
static const char *cgi_setquality(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  if (check_authentication("/setquality.cgi") != AUTH_AUTHENTICATED)
    return "/login.html";

  QualityConfig new_config = current_quality_config();
  static char response[256];
  int update_count = 0;

  /* 解析表单参数 */
  for (int i = 0; i < n; i++) {
    // 总监控开关
    if (strcmp(pc[i], "tg_monitor_switch") == 0 && pv[i] != NULL) {
      new_config.tg_monitor_switch = (atoi(pv[i]) == 1) ? 1 : 0;
      update_count++;
    } else if (strcmp(pc[i], "tg_min_distance") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 0 && value <= 10000) {
        new_config.tg_min_distance = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "tg_max_distance") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 0 && value <= 10000) {
        new_config.tg_max_distance = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "tg_min_speed") == 0 && pv[i] != NULL) {
      float value = atof(pv[i]);
      if (value >= 0.0f && value <= 1000.0f) {
        new_config.tg_min_speed = value;
        update_count++;
      }
    } else if (strcmp(pc[i], "total_monitor_switch") == 0 && pv[i] != NULL) {
      new_config.total_monitor_switch = (atoi(pv[i]) == 1) ? 1 : 0;
      update_count++;
    }
    // A%S配置
    else if (strcmp(pc[i], "as_monitor_switch") == 0 && pv[i] != NULL) {
      new_config.as_monitor_switch = (atoi(pv[i]) == 1) ? 1 : 0;
      update_count++;
    } else if (strcmp(pc[i], "as_stop_limit") == 0 && pv[i] != NULL) {
      double value = atof(pv[i]);
      if (value >= 0.0 && value <= 655.35) {
        new_config.as_stop_limit = (uint16_t)(value * 100.0 + 0.5);
        update_count++;
      }
    } else if (strcmp(pc[i], "as_stop_length") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 0 && value <= 100) {
        new_config.as_stop_length = value;
        update_count++;
      }
    }
    // CV%配置
    else if (strcmp(pc[i], "cv_monitor_switch") == 0 && pv[i] != NULL) {
      new_config.cv_monitor_switch = (atoi(pv[i]) == 1) ? 1 : 0;
      update_count++;
    } else if (strcmp(pc[i], "cv_stop_limit") == 0 && pv[i] != NULL) {
      double value = atof(pv[i]);
      if (value >= 0.0 && value <= 655.35) {
        new_config.cv_stop_limit = (uint16_t)(value * 100.0 + 0.5);
        update_count++;
      }
    } else if (strcmp(pc[i], "cv_stop_length") == 0 && pv[i] != NULL) {
      int value = atoi(pv[i]);
      if (value >= 0 && value <= 100) {
        new_config.cv_stop_length = value;
        update_count++;
      }
    }
    // 粗节/TP配置
    else if (strcmp(pc[i], "tp1_count_limit") == 0 && pv[i] != NULL) {
      double value = atof(pv[i]);
      if (value >= 0.0 && value <= 655.35) {
        new_config.tp1_count_limit = (uint16_t)(value * 100.0 + 0.5);
        update_count++;
      }
    } else if (strcmp(pc[i], "tp2_monitor_switch") == 0 && pv[i] != NULL) {
      new_config.tp2_monitor_switch = (atoi(pv[i]) == 1) ? 1 : 0;
      update_count++;
    } else if (strcmp(pc[i], "tp2_stop_limit") == 0 && pv[i] != NULL) {
      double value = atof(pv[i]);
      if (value >= 0.0 && value <= 655.35) {
        new_config.tp2_stop_limit = (uint16_t)(value * 100.0 + 0.5);
        update_count++;
      }
    }
  }

  if (update_count == 0)
    return cgi_text_response("No valid parameters to update");

  if (new_config.total_monitor_switch && get_weight_calibration_status() == WEIGHT_CAL_RUNNING)
    return cgi_text_response("Total monitoring is disabled during weight calibration");

  uint16_t values[] = {
      new_config.tg_monitor_switch,
      new_config.tg_min_distance,
      new_config.tg_max_distance,
      new_config.tg_min_speed,
      new_config.total_monitor_switch,
      new_config.as_monitor_switch,
      new_config.as_stop_limit,
      new_config.as_stop_length,
      new_config.cv_monitor_switch,
      new_config.cv_stop_limit,
      new_config.cv_stop_length,
      new_config.tp1_count_limit,
      new_config.tp2_monitor_switch,
      new_config.tp2_stop_limit,
  };
  uint16_t *const targets[] = {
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
  };
  _Static_assert(sizeof(values) <= PAGE_SIZE, "Quality parameters fit one EEPROM page");
  _Static_assert(sizeof(values) / sizeof(values[0]) == sizeof(targets) / sizeof(targets[0]),
                 "Quality EEPROM and live mappings agree");
  u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
  WriteBuffer[0] = 0x10;
  WriteBuffer[1] = 0x60;
  for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
    WriteBuffer[2U + i * 2U] = (u8)values[i];
    WriteBuffer[3U + i * 2U] = (u8)(values[i] >> 8);
  }
  if (EepromWriteData(WriteBuffer, 2U + sizeof(values)) != XST_SUCCESS)
    return cgi_text_response("Quality configuration EEPROM write failed");

  for (unsigned i = 0; i < sizeof(values) / sizeof(values[0]); ++i) {
    *targets[i] = values[i];
    usSRegHoldEEPROMBuf[48U + i] = values[i];
  }
  quality_config = new_config;
  snprintf(response, sizeof(response),
           "Quality configuration updated successfully (%d parameters changed)", update_count);
  return cgi_text_response(response);
}

static const char *cgi_setspeed(int idx, int n, char *pc[], char *pv[]) {
  (void)idx; // 屏蔽未使用参数警告

  char *speed_type = NULL;
  u16 gear = 0;
  float reduction_ratio = 0.0f;
  float diameter = 0.0f;

  // 新增：EEPROM 写入相关变量（参考 cgi_tgcali 风格）
  int need_write_eeprom = 0;
  u16 eeprom_addr = 0x00; // 对应配置的 EEPROM 起始地址
  int modbus_base_index = 0; // Modbus 缓冲区基础索引（每个配置的参数连续存放）
  u16 u16_reduction_ratio = 0; // 放大后的减速比（u16 类型）
  u16 u16_diameter = 0;        // 放大后的直径（u16 类型）
  int is_servo_type = 0;

  // 1. 解析参数
  for (int i = 0; i < n; i++) {
    if (strcmp(pc[i], "speed_config_type") == 0 && pv[i] != NULL) {
      speed_type = pv[i];
    } else if (strcmp(pc[i], "gear") == 0 && pv[i] != NULL) {
      gear = atoi(pv[i]);
    } else if (strcmp(pc[i], "reduction_ratio") == 0 && pv[i] != NULL) {
      reduction_ratio = atof(pv[i]);
    } else if (strcmp(pc[i], "diameter") == 0 && pv[i] != NULL) {
      diameter = atof(pv[i]);
    }
  }

  // 2. 验证参数（分两种情况：有齿轮项(T1/T2/T3)、无齿轮项(主伺服/匀整伺服)）
  if (!speed_type) {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf), "参数错误：缺少配置类型");
  } else {
    // 判断是否是伺服类型（无齿轮）
    is_servo_type = (strcmp(speed_type, "main_servo") == 0 ||
                     strcmp(speed_type, "evenness_servo") == 0);
    if (is_servo_type) {
      // 伺服类型：仅验证减速比和直径
      if (reduction_ratio <= 0 || diameter <= 0) {
        snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
                 "参数错误：主伺服/匀整伺服减速比和直径必须大于0");
      } else {
        // 3. 放大 float 类型参数（100倍转为 u16，和 Modbus 变量定义一致）
        u16_reduction_ratio = (u16)(reduction_ratio * 100.0f);
        u16_diameter = (u16)(diameter * 100.0f);

        // 4. 更新伺服配置
        if (strcmp(speed_type, "main_servo") == 0) {
          main_servo_config.reduction_ratio = reduction_ratio;
          main_servo_config.diameter = diameter;

          // 【关键新增1：同步更新外部 u16 变量】
          MainServoReductionRatio = u16_reduction_ratio;
          MainServoDiameter = u16_diameter;

          // 配置 EEPROM 地址和 Modbus 基础索引（参考之前 ptr 映射：MainServo 从
          // index 9 开始）
          eeprom_addr =
              0x1020 +
              18; // 对应 0x1020 地址偏移（可根据你的实际 EEPROM 规划修改）
          modbus_base_index = 25;
          snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
                   "主伺服转速配置更新成功");
          xil_printf(
              "[Web] Main Servo Speed Config: ratio=%.2f, diameter=%.1f\n",
              reduction_ratio, diameter);
        } else if (strcmp(speed_type, "evenness_servo") == 0) {
          evenness_servo_config.reduction_ratio = reduction_ratio;
          evenness_servo_config.diameter = diameter;

          // 【关键新增2：同步更新外部 u16 变量】
          EvennessServoReductionRatio = u16_reduction_ratio;
          EvennessServoDiameter = u16_diameter;

          // 配置 EEPROM 地址和 Modbus 基础索引（EvennessServo 从 index 11
          // 开始）
          eeprom_addr =
              0x1020 +
              22; // 对应 0x1020 地址偏移（可根据你的实际 EEPROM 规划修改）
          modbus_base_index = 27;
          snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
                   "匀整伺服转速配置更新成功");
          xil_printf(
              "[Web] Evenness Servo Speed Config: ratio=%.2f, diameter=%.1f\n",
              reduction_ratio, diameter);
        }
        // 标记需要写入 EEPROM
        need_write_eeprom = 1;
      }
    } else {
      // T1/T2/T3类型：验证所有参数（包含齿轮）
      if (gear == 0 || reduction_ratio <= 0 || diameter <= 0) {
        snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
                 "参数错误：请检查输入值（齿轮、减速比、直径必须大于0）");
      } else {
        // 3. 放大 float 类型参数（100倍转为 u16，和 Modbus 变量定义一致）
        u16_reduction_ratio = (u16)(reduction_ratio * 100.0f);
        u16_diameter = (u16)(diameter * 100.0f);

        // 4. 更新T1/T2/T3配置
        if (strcmp(speed_type, "t1") == 0) {
          t1_config.gear = gear;
          t1_config.reduction_ratio = reduction_ratio;
          t1_config.diameter = diameter;

          // 【关键新增3：同步更新外部 u16 变量】
          T1Gear = gear;
          T1ReductionRatio = u16_reduction_ratio;
          T1Diameter = u16_diameter;

          // 配置 EEPROM 地址和 Modbus 基础索引（T1 从 index 0 开始）
          eeprom_addr =
              0x1020; // 对应之前的 0x1020 读取地址（可根据实际规划修改）
          modbus_base_index = 16;
          snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
                   "T1转速配置更新成功");
          xil_printf(
              "[Web] T1 Speed Config: gear=%d, ratio=%.2f, diameter=%.1f\n",
              gear, reduction_ratio, diameter);
        } else if (strcmp(speed_type, "t2") == 0) {
          t2_config.gear = gear;
          t2_config.reduction_ratio = reduction_ratio;
          t2_config.diameter = diameter;

          // 【关键新增4：同步更新外部 u16 变量】
          T2Gear = gear;
          T2ReductionRatio = u16_reduction_ratio;
          T2Diameter = u16_diameter;

          // 配置 EEPROM 地址和 Modbus 基础索引（T2 从 index 3 开始）
          eeprom_addr = 0x1020 + 6; // 每个 u16 占 2 字节，3个参数占 6 字节
          modbus_base_index = 19;
          snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
                   "T2转速配置更新成功");
          xil_printf(
              "[Web] T2 Speed Config: gear=%d, ratio=%.2f, diameter=%.1f\n",
              gear, reduction_ratio, diameter);
        } else if (strcmp(speed_type, "t3") == 0) {
          t3_config.gear = gear;
          t3_config.reduction_ratio = reduction_ratio;
          t3_config.diameter = diameter;

          // 【关键新增5：同步更新外部 u16 变量】
          T3Gear = gear;
          T3ReductionRatio = u16_reduction_ratio;
          T3Diameter = u16_diameter;

          // 配置 EEPROM 地址和 Modbus 基础索引（T3 从 index 6 开始）
          eeprom_addr = 0x1020 + 12; // 3个参数×2字节=6字节，偏移 12 字节
          modbus_base_index = 22;
          snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
                   "T3转速配置更新成功");
          xil_printf(
              "[Web] T3 Speed Config: gear=%d, ratio=%.2f, diameter=%.1f\n",
              gear, reduction_ratio, diameter);
        } else {
          snprintf(g_web_resp_buf, sizeof(g_web_resp_buf), "无效的配置类型");
          need_write_eeprom = 0;
          // 跳出，不执行后续 EEPROM 写入
          goto RESPONSE_MARK;
        }
        // 标记需要写入 EEPROM
        need_write_eeprom = 1;
      }
    }
  }

  // 5. 参考 cgi_tgcali 实现 EEPROM 写入逻辑（仅参数验证通过时执行）
  if (need_write_eeprom) {
    int index = 0;
    u8 WriteBuffer[sizeof(AddressType) + PAGE_SIZE];
    memset(WriteBuffer, 0, sizeof(WriteBuffer)); // 清空缓冲区，防止脏数据

    // 5.1 拼接 EEPROM 目标地址（高字节在前，低字节在后，参考 cgi_tgcali）
    WriteBuffer[index++] = (u8)(eeprom_addr >> 8);
    WriteBuffer[index++] = (u8)(eeprom_addr);

    // 5.2 写入配置参数（按：齿轮→减速比→直径
    // 顺序，伺服类型无齿轮，跳过齿轮写入）
    if (!is_servo_type) {
      // T1/T2/T3 类型：写入齿轮数（u8 转 u16，直接拆分字节）
      WriteBuffer[index++] = (u8)(gear & 0xFF);
      WriteBuffer[index++] = (u8)(gear >> 8);
      // 同步更新 Modbus 缓冲区（齿轮对应 base_index + 0）
      usSRegHoldEEPROMBuf[modbus_base_index + 0] = (u16)gear;
    }

    // 写入放大后的减速比（所有类型都有，u16 拆分字节）
    WriteBuffer[index++] = (u8)(u16_reduction_ratio & 0xFF);
    WriteBuffer[index++] = (u8)(u16_reduction_ratio >> 8);
    // 写入放大后的直径（所有类型都有，u16 拆分字节）
    WriteBuffer[index++] = (u8)(u16_diameter & 0xFF);
    WriteBuffer[index++] = (u8)(u16_diameter >> 8);

    // 5.3 同步更新 Modbus 缓冲区（对应连续索引）
    int ratio_modbus_index =
        is_servo_type ? modbus_base_index + 0 : modbus_base_index + 1;
    int diameter_modbus_index =
        is_servo_type ? modbus_base_index + 1 : modbus_base_index + 2;
    usSRegHoldEEPROMBuf[ratio_modbus_index] = u16_reduction_ratio;
    usSRegHoldEEPROMBuf[diameter_modbus_index] = u16_diameter;

    // 5.4 调用 EepromWriteData 写入 EEPROM
    int eeprom_status = EepromWriteData(WriteBuffer, index);
    if (eeprom_status == XST_SUCCESS) {
      xil_printf("[Web] 转速配置成功写入EEPROM地址 0x%04X（共%d字节）\n",
                 eeprom_addr, index);
    } else {
      xil_printf("[Web] 转速配置写入EEPROM失败！状态码：%d\n", eeprom_status);
      // 写入失败，更新响应信息（保留原有成功提示，补充失败备注）
      // char temp_buf[sizeof(g_web_resp_buf)];
      // strncpy(temp_buf, g_web_resp_buf, sizeof(temp_buf) - 1);
      // snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
      // "%s（EEPROM写入失败）", temp_buf);
    }
  }

RESPONSE_MARK: // 响应标记跳转标签（避免冗余代码）
  // 6. 设置响应标记（新增响应类型9=转速配置响应，与其他类型不冲突）
  g_web_resp_type = 9;
  web_response_ready_set();

  // 7. 核心：返回通用CGI响应路径，由fs_open_custom处理完整HTTP响应
  return "/web_resp.txt";
}

static void vWeightCalibrationTask(void *pvParameters) {
  (void)pvParameters;

  WeightCalTaskInfo task_info;
  uint16_t sample_length = 0;
  BaseType_t xMutexStatus;       // 互斥锁获取状态
  TickType_t xTaskStartTime;     // 任务开始时间（用于超时判断）
  TickType_t xMaxAllowedRunTime; // 任务最大允许运行时间（超时时间）

// 1.
// 采样1m最大允许耗时（ms），根据硬件实际运行速度设定（这里假设1m最多2秒，预留冗余）
#define MAX_TIME_PER_METER_MS 2000
// 2. 任务最大额外冗余时间（ms），防止硬件波动导致误判
#define TASK_EXTRA_REDUNDANT_MS 5000

  // 步骤1：获取互斥锁（带有限超时，避免永久卡死）
  // 互斥锁获取超时时间：1000ms（可根据系统任务调度频率调整）
  xMutexStatus = xSemaphoreTake(xWeightCalMutex, pdMS_TO_TICKS(1000));
  if (xMutexStatus != pdPASS) {
    // 互斥锁获取失败，标记任务失败并退出
    xil_printf("[WeightCal] Error: Failed to take mutex, task exit!\n");
    xWeightCalTaskHandle = NULL;
    vTaskDelete(NULL);
    return;
  }

  // 步骤2：读取全局配置，初始化任务状态
  sample_length = g_weight_cal_task.sample_length;
  task_info.status = WEIGHT_CAL_STATUS_RUNNING;
  task_info.progress = 0;
  task_info.current_run_length = 0;
  strcpy(task_info.error_msg, "");
  task_info.sample_length = sample_length;
  task_info.nominal_voltage = 0;
  g_weight_cal_task = task_info;

  // 【新增2：初始化超时参数】
  xTaskStartTime = xTaskGetTickCount(); // 获取当前系统滴答数（任务开始时间）
  // 计算最大允许运行时间 = 采样长度*每米最大耗时 + 额外冗余时间
  xMaxAllowedRunTime = pdMS_TO_TICKS((sample_length * MAX_TIME_PER_METER_MS) +
                                     TASK_EXTRA_REDUNDANT_MS);
  xil_printf("[WeightCal] Task started, sample length: %d m, max allowed run "
             "time: %d ms\n",
             sample_length,
             (sample_length * MAX_TIME_PER_METER_MS) + TASK_EXTRA_REDUNDANT_MS);

  // 释放互斥锁（初始化完成，先释放，避免持有互斥锁进入长时间循环）
  xSemaphoreGive(xWeightCalMutex);

  // 步骤3：核心校准循环（带超时保护）
  while (1) {
    // 【新增3：超时判断 - 每次循环都检查是否超时】
    TickType_t xCurrentTime = xTaskGetTickCount();
    if (xCurrentTime - xTaskStartTime > xMaxAllowedRunTime) {
      // 超时！标记任务失败，还原状态
      xSemaphoreTake(xWeightCalMutex,
                     pdMS_TO_TICKS(500)); // 尝试获取互斥锁（有限超时）
      g_weight_cal_task.status = WEIGHT_CAL_STATUS_FAILED;
      strcpy(g_weight_cal_task.error_msg,
             "Task timeout: exceed max allowed run time");
      g_weight_cal_task.progress = 0;
      g_weight_cal_task.current_run_length = 0;
      xSemaphoreGive(xWeightCalMutex);

      xil_printf("[WeightCal] Error: Task timeout, stop calibration!\n");
      break;
    }

    // 正常更新任务状态
    xMutexStatus = xSemaphoreTake(xWeightCalMutex, pdMS_TO_TICKS(500));
    if (xMutexStatus != pdPASS) {
      xil_printf("[WeightCal] Warning: Failed to take mutex when update "
                 "status, skip this round\n");
      vTaskDelay(pdMS_TO_TICKS(100)); // 延时后重试，避免频繁尝试
      continue;
    }

    // 模拟：每次运行1m（实际项目中替换为硬件采集的真实长度）
    g_weight_cal_task.current_run_length += 1;
    // 计算进度（避免除零错误，sample_length至少为1）
    if (sample_length > 0) {
      g_weight_cal_task.progress =
          (g_weight_cal_task.current_run_length * 100) / sample_length;
    } else {
      g_weight_cal_task.progress = 100;
    }

    // 判断是否完成
    if (g_weight_cal_task.current_run_length >= sample_length) {
      g_weight_cal_task.status = WEIGHT_CAL_STATUS_COMPLETE;
      g_weight_cal_task.progress = 100;
      // 模拟：完成后填充实测数据（实际项目中替换为真实采集数据）
      g_weight_cal_task.nominal_voltage = sensor_config.realtime_voltage;
      xil_printf("[WeightCal] Task completed, nominal voltage: %d mV\n",
                 g_weight_cal_task.nominal_voltage);
      xSemaphoreGive(xWeightCalMutex);
      break;
    }

    xSemaphoreGive(xWeightCalMutex);

    // 模拟：运行1m耗时（实际项目中根据设备速度调整，无需固定延时）
    vTaskDelay(pdMS_TO_TICKS(1000)); // 简化：每秒运行1m，仅用于测试
  }

  // 步骤4：任务结束（正常完成/超时/失败），重置状态兜底
  xSemaphoreTake(xWeightCalMutex, pdMS_TO_TICKS(1000));
  if (g_weight_cal_task.status == WEIGHT_CAL_STATUS_FAILED) {
    // 超时/失败后，还原任务到空闲态（核心：避免卡死在失败态）
    g_weight_cal_task.status = WEIGHT_CAL_STATUS_IDLE;
    g_weight_cal_task.progress = 0;
    g_weight_cal_task.current_run_length = 0;
  }
  xSemaphoreGive(xWeightCalMutex);

  // 步骤5：任务完成，重置任务句柄并删除自身
  xWeightCalTaskHandle = NULL;
  vTaskDelete(NULL);
}

static const char *cgi_weightcal_start(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;

  // 1. 锁定互斥锁，校验当前任务状态
  xSemaphoreTake(xWeightCalMutex, portMAX_DELAY);
  if (get_weight_calibration_status() == WEIGHT_CAL_RUNNING) {
    // 已有任务运行，返回错误
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"error\",\"message\":"
             "\"当前已有校准任务在运行，请勿重复提交\"}");
    xSemaphoreGive(xWeightCalMutex);
    g_web_resp_type = 6; // JSON响应
    web_response_ready_set();
    return "/web_resp.txt";
  }

  if (xWeightCalTaskHandle != NULL) {
    // 句柄非空但任务未运行，重置句柄（兜底）
    xil_printf("[WeightCal] Warning: Task handle not NULL, reset it\n");
    xWeightCalTaskHandle = NULL;
  }

  // 2. 更新采样长度（从前端传入，这里简化：读取全局配置）
  g_weight_cal_task.sample_length = SampleLength;
  g_weight_cal_task.status = WEIGHT_CAL_STATUS_RUNNING;
  g_weight_cal_task.progress = 0;
  g_weight_cal_task.current_run_length = 0;
  start_weight_calibration(g_weight_cal_task.sample_length);
  WeightCalStatus_t start_status = get_weight_calibration_status();
  xSemaphoreGive(xWeightCalMutex);

  if (start_status == WEIGHT_CAL_FAIL_ZERO) {
    g_weight_cal_task.status = WEIGHT_CAL_STATUS_FAILED;
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"error\",\"message\":\"%s\"}",
             g_weight_cal_task.sample_length == 0U ? "采样长度为零，无法开始重量标定" :
                                                    "主罗拉速度为零，无法开始重量标定");
    g_web_resp_type = 6;
    web_response_ready_set();
    return "/web_resp.txt";
  }

  // 4. 立即返回成功响应（非阻塞）
  snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
           "{\"status\":\"success\",\"message\":\"校准任务提交成功，正在运行\","
           "\"sample_length\":%d}",
           g_weight_cal_task.sample_length);
  g_web_resp_type = 6; // JSON响应
  web_response_ready_set();

  return "/web_resp.txt";
}

static const char *cgi_weightcal_status(int idx, int n, char *pc[],
                                        char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;

  // 1. 锁定互斥锁，读取任务状态
  xSemaphoreTake(xWeightCalMutex, portMAX_DELAY);
  WeightCalStatus_t status = get_weight_calibration_status();
  g_weight_cal_task.status = status >= WEIGHT_CAL_FAIL_ZERO
      ? WEIGHT_CAL_STATUS_FAILED : (int)status;
  g_weight_cal_task.progress = g_weight_cal_progress;
  g_weight_cal_task.current_run_length = g_weight_cal_distance_mm / 1000U;
  g_weight_cal_task.nominal_voltage = FrontCalibration;
  const char *error = status == WEIGHT_CAL_FAIL_SAVE ? "Nominal voltage invalid or EEPROM write failed" :
      status == WEIGHT_CAL_FAIL_TIMEOUT ? "No calibration distance progress for 30 seconds" :
      status == WEIGHT_CAL_FAIL_ZERO ? "Primary speed is zero or sample length is invalid" : "";
  snprintf(g_weight_cal_task.error_msg, sizeof(g_weight_cal_task.error_msg), "%s", error);
  snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
           "{\"status\":\"success\",\"task_status\":%d,\"progress\":%d,"
           "\"current_run_length\":%d,"
           "\"sample_length\":%d,\"nominal_voltage\":%d,\"error_msg\":\"%s\"}",
           g_weight_cal_task.status, g_weight_cal_task.progress,
           g_weight_cal_task.current_run_length,
           g_weight_cal_task.sample_length, g_weight_cal_task.nominal_voltage,
           g_weight_cal_task.error_msg);
  xSemaphoreGive(xWeightCalMutex);

  // 2. 返回JSON响应
  g_web_resp_type = 6;
  web_response_ready_set();

  return "/web_resp.txt";
}

static void vSpeedCalibrationTask(void *pvParameters) {
  (void)pvParameters;

  SpeedCalTaskInfo task_info;
  uint16_t cal_length = 0;
  BaseType_t xMutexStatus;
  TickType_t xTaskStartTime;
  TickType_t xMaxAllowedRunTime;

// 每米最大允许耗时和额外冗余时间（和重量校准保持一致）
#define MAX_TIME_PER_METER_MS 2000
#define TASK_EXTRA_REDUNDANT_MS 5000

  // 获取互斥锁
  xMutexStatus = xSemaphoreTake(xSpeedCalMutex, pdMS_TO_TICKS(1000));
  if (xMutexStatus != pdPASS) {
    xil_printf("[SpeedCal] Error: Failed to take mutex, task exit!\n");
    xSpeedCalTaskHandle = NULL;
    vTaskDelete(NULL);
    return;
  }

  // 初始化任务状态
  cal_length = g_speed_cal_task.calibration_length;
  task_info.status = SPEED_CAL_STATUS_RUNNING;
  task_info.progress = 0;
  task_info.current_run_length = 0;
  task_info.rated_speed_cal = 1.0f;
  strcpy(task_info.error_msg, "");
  task_info.calibration_length = cal_length;
  g_speed_cal_task = task_info;

  // 初始化超时参数
  xTaskStartTime = xTaskGetTickCount();
  xMaxAllowedRunTime = pdMS_TO_TICKS((cal_length * MAX_TIME_PER_METER_MS) +
                                     TASK_EXTRA_REDUNDANT_MS);
  xil_printf("[SpeedCal] Task started, cal length: %d m, max allowed run time: "
             "%d ms\n",
             cal_length,
             (cal_length * MAX_TIME_PER_METER_MS) + TASK_EXTRA_REDUNDANT_MS);

  // 释放互斥锁
  xSemaphoreGive(xSpeedCalMutex);

  // 核心标定循环（带超时保护）
  while (1) {
    // 超时判断
    TickType_t xCurrentTime = xTaskGetTickCount();
    if (xCurrentTime - xTaskStartTime > xMaxAllowedRunTime) {
      xSemaphoreTake(xSpeedCalMutex, pdMS_TO_TICKS(500));
      g_speed_cal_task.status = SPEED_CAL_STATUS_FAILED;
      strcpy(g_speed_cal_task.error_msg,
             "Task timeout: exceed max allowed run time");
      g_speed_cal_task.progress = 0;
      g_speed_cal_task.current_run_length = 0;
      xSemaphoreGive(xSpeedCalMutex);

      xil_printf("[SpeedCal] Error: Task timeout, stop calibration!\n");
      break;
    }

    // 更新任务状态
    xMutexStatus = xSemaphoreTake(xSpeedCalMutex, pdMS_TO_TICKS(500));
    if (xMutexStatus != pdPASS) {
      xil_printf("[SpeedCal] Warning: Failed to take mutex when update status, "
                 "skip this round\n");
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    // 模拟：每次运行1m（实际项目中替换为硬件真实采集逻辑）
    g_speed_cal_task.current_run_length += 1;
    if (cal_length > 0) {
      g_speed_cal_task.progress =
          (g_speed_cal_task.current_run_length * 100) / cal_length;
    } else {
      g_speed_cal_task.progress = 100;
    }

    // 判断是否完成，完成后计算标定系数（此处为模拟，实际需替换为真实算法）
    if (g_speed_cal_task.current_run_length >= cal_length) {
      g_speed_cal_task.status = SPEED_CAL_STATUS_COMPLETE;
      g_speed_cal_task.progress = 100;
      // 核心：模拟标定系数计算（实际项目中替换为基于硬件数据的真实计算）
      // 此处仅为示例，可根据你的业务逻辑修改
      g_speed_cal_task.rated_speed_cal =
          (float)(rand() % 1000 + 1000) / 1000.0f; // 1.000~2.000之间的随机值

      // 同步更新全局配置的额定速度标定系数
      current_config.rated_speed_calibration = g_speed_cal_task.rated_speed_cal;

      xil_printf("[SpeedCal] Task completed, rated speed cal: %.3f\n",
                 g_speed_cal_task.rated_speed_cal);
      xSemaphoreGive(xSpeedCalMutex);
      break;
    }

    xSemaphoreGive(xSpeedCalMutex);

    // 模拟：运行1m耗时（实际项目中根据硬件速度调整）
    vTaskDelay(pdMS_TO_TICKS(1000));
  }

  // 任务结束，重置状态兜底
  xSemaphoreTake(xSpeedCalMutex, pdMS_TO_TICKS(1000));
  if (g_speed_cal_task.status == SPEED_CAL_STATUS_FAILED) {
    g_speed_cal_task.status = SPEED_CAL_STATUS_IDLE;
    g_speed_cal_task.progress = 0;
    g_speed_cal_task.current_run_length = 0;
  }
  xSemaphoreGive(xSpeedCalMutex);

  // 任务完成，重置句柄并删除自身
  xSpeedCalTaskHandle = NULL;
  vTaskDelete(NULL);
}

// 额定速度标定启动CGI
static const char *start_speedcal_response(CalibrationType_t calibration_type) {

  // 锁定互斥锁，校验当前任务状态
  xSemaphoreTake(xSpeedCalMutex, portMAX_DELAY);
  if (get_speed_calibration_status() == CALIB_RUNNING) {
    // 已有任务运行，返回错误
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"error\",\"message\":"
             "\"当前已有额定速度标定任务在运行，请勿重复提交\"}");
    xSemaphoreGive(xSpeedCalMutex);
    g_web_resp_type = 6;
    web_response_ready_set();
    return "/web_resp.txt";
  }

  if (xSpeedCalTaskHandle != NULL) {
    xil_printf("[SpeedCal] Warning: Task handle not NULL, reset it\n");
    xSpeedCalTaskHandle = NULL;
  }

  // 更新校准长度（从全局配置读取）
  g_speed_cal_task.calibration_length = current_config.calibration_length;
  g_speed_cal_task.status = SPEED_CAL_STATUS_RUNNING;
  g_speed_cal_task.progress = 0;
  g_speed_cal_task.current_run_length = 0;
  start_speed_calibration(calibration_type);
  xSemaphoreGive(xSpeedCalMutex);

  // 返回成功响应
  snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
           "{\"status\":\"success\",\"message\":"
           "\"额定速度标定任务提交成功，正在运行\","
           "\"calibration_length\":%d}",
           g_speed_cal_task.calibration_length);
  g_web_resp_type = 6;
  web_response_ready_set();

  return "/web_resp.txt";
}

// 额定速度标定状态查询CGI
static const char *cgi_inching_speedcal_start(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;
  return start_speedcal_response(CALIB_TYPE_INCHING);
}

static const char *cgi_creep_speedcal_start(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;
  return start_speedcal_response(CALIB_TYPE_CREEP);
}

static const char *cgi_rated_speedcal_start(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;
  return start_speedcal_response(CALIB_TYPE_RATED);
}

static const char *cgi_speedcal_status(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  (void)n;
  (void)pc;
  (void)pv;

  // 锁定互斥锁，读取任务状态
  xSemaphoreTake(xSpeedCalMutex, portMAX_DELAY);
  CalibrationStatus_t status = get_speed_calibration_status();
  g_speed_cal_task.status = status >= CALIB_FAIL_ZERO
      ? SPEED_CAL_STATUS_FAILED : (int)status;
  const char *error = "";
  if (status == CALIB_FAIL_SAVE)
    error = "Calibration result invalid or EEPROM write failed";
  else if (status == CALIB_FAIL_ZERO)
    error = "Calibration speed is zero";
  else if (status == CALIB_FAIL_TIMEOUT)
    error = "Calibration completed without valid samples";
  snprintf(g_speed_cal_task.error_msg, sizeof(g_speed_cal_task.error_msg), "%s", error);
  g_speed_cal_task.progress = g_speed_cal_progress;
  g_speed_cal_task.current_run_length = g_speed_cal_current_len;
  g_speed_cal_task.rated_speed_cal = (float)get_speed_calibration_result() / 1000.0f;
  snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
           "{\"status\":\"success\",\"task_status\":%d,\"progress\":%d,"
           "\"current_run_length\":%d,"
           "\"calibration_length\":%d,\"speed_cal\":%.3f,\"rated_speed_cal\":%.3f,\"error_msg\":"
           "\"%s\"}",
           g_speed_cal_task.status, g_speed_cal_task.progress,
           g_speed_cal_task.current_run_length,
           g_speed_cal_task.calibration_length,
           g_speed_cal_task.rated_speed_cal, g_speed_cal_task.rated_speed_cal, g_speed_cal_task.error_msg);
  xSemaphoreGive(xSpeedCalMutex);

  // 返回JSON响应
  g_web_resp_type = 6;
  web_response_ready_set();

  return "/web_resp.txt";
}

static const char *cgi_send_target_weight(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  float value = 0.0f;
  for (int i = 0; i < n; ++i)
    if (strcmp(pc[i], "target_weight") == 0 && pv[i] != NULL) value = atof(pv[i]);
  if (!(value >= 0.01f && value <= 655.35f)) {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"error\",\"message\":\"目标重量无效\"}");
  } else if (!cpu0_save_calibration_value(0x1046U, &PresetWeight,
                                         (int32_t)(value * 100.0f + 0.5f))) {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"error\",\"message\":\"目标重量保存失败\"}");
  } else {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"success\",\"value\":%.2f}", PresetWeight / 100.0);
  }
  g_web_resp_type = 6;
  web_response_ready_set();
  return "/web_resp.txt";
}

static const char *cgi_adjust_weight(int n, char *pc[], char *pv[],
                                     uint16_t address, uint16_t *coefficient)
{
  float measured = 0.0f, target = 0.0f;
  for (int i = 0; i < n; ++i) {
    if (strcmp(pc[i], "measured_weight") == 0 && pv[i] != NULL) measured = atof(pv[i]);
    if (strcmp(pc[i], "target_weight") == 0 && pv[i] != NULL) target = atof(pv[i]);
  }
  if (target <= 0.0f) target = PresetWeight / 100.0f;
  float ratio = measured > 0.0f ? target / measured : 0.0f;
  if (!(ratio >= 0.6f && ratio <= 1.5f)) {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"error\",\"message\":\"重量无效或重量偏差超限\"}");
  } else if (!cpu0_save_calibration_value(address, coefficient,
                                         (int32_t)(*coefficient * ratio + 0.5f))) {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"error\",\"message\":\"系数无效或 EEPROM 保存失败\"}");
  } else {
    snprintf(g_web_resp_buf, sizeof(g_web_resp_buf),
             "{\"status\":\"success\",\"message\":\"重量校准完成\",\"new_cal\":%.3f}",
             *coefficient / 1000.0);
  }
  g_web_resp_type = 6;
  web_response_ready_set();
  return "/web_resp.txt";
}

static const char *cgi_send_measured_weight(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  return cgi_adjust_weight(n, pc, pv, 0x1048U, &WeightAdjustmentCoefficient);
}

static const char *cgi_send_start_measured_weight(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  return cgi_adjust_weight(n, pc, pv, 0x103CU, &StartCompCoeff);
}

static const char *cgi_send_stop_measured_weight(int idx, int n, char *pc[], char *pv[]) {
  (void)idx;
  return cgi_adjust_weight(n, pc, pv, 0x103EU, &StopCompCoeff);
}

/* CGI 表定义 */
static const tCGI cgi_table[] = {
    {"/getip.cgi", cgi_getip},
    {"/setip.cgi", cgi_setip},
    {"/getevenness.cgi", cgi_getevenness},
    {"/setevenness.cgi", cgi_setevenness},
    {"/getquality.cgi", cgi_getquality},
    {"/getruntime.cgi", cgi_getruntime},
    {"/setquality.cgi", cgi_setquality},
    {"/login.cgi", cgi_login},
    {"/logout.cgi", cgi_logout},
    {"/tgcali.cgi", cgi_tgcali},
    {"/gettg.cgi", cgi_gettg},
    {"/sensorcali.cgi", cgi_sensorcali},
    {"/setspeed.cgi", cgi_setspeed},
    {"/weightcal_start.cgi", cgi_weightcal_start},
    {"/weightcal_status.cgi", cgi_weightcal_status},
    {"/speedcal_start.cgi", cgi_rated_speedcal_start},
    {"/speedcal_status.cgi", cgi_speedcal_status},
    {"/rated_speedcal_start.cgi", cgi_rated_speedcal_start},
    {"/rated_speedcal_status.cgi", cgi_speedcal_status},
    {"/creep_speedcal_start.cgi", cgi_creep_speedcal_start},
    {"/creep_speedcal_status.cgi", cgi_speedcal_status},
    {"/inching_speedcal_start.cgi", cgi_inching_speedcal_start},
    {"/inching_speedcal_status.cgi", cgi_speedcal_status},
    {"/send_target_weight.cgi", cgi_send_target_weight},
    {"/send_measured_weight.cgi", cgi_send_measured_weight},
    {"/send_start_measured_weight.cgi", cgi_send_start_measured_weight},
    {"/send_stop_measured_weight.cgi", cgi_send_stop_measured_weight}};

/* ---------- 自定义文件系统 ---------- */
/* Application-owned data attached to one HTTP file handle. */
#define WEB_FS_OWNED_RESPONSE 0x20U

static void web_attach_response(struct fs_file *file, const char *data, size_t length)
{
  static const char unavailable[] =
      "HTTP/1.1 503 Service Unavailable\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
  char *response = pvPortMalloc(length);
  file->flags = FS_FILE_FLAGS_HEADER_INCLUDED;
  if (response != NULL) {
    memcpy(response, data, length);
    file->data = response;
    file->len = (int)length;
    file->flags |= WEB_FS_OWNED_RESPONSE;
  } else {
    file->data = unavailable;
    file->len = sizeof(unavailable) - 1;
  }
  /* HTTPD owns the cursor for data already in memory. */
  file->index = file->len;
}

int fs_open_custom(struct fs_file *file, const char *name) {
  if (name != NULL && strcmp(name, "/ip_saved.txt") == 0) {
    static const char redirect[] =
        "HTTP/1.0 303 See Other\r\nLocation: /\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
    file->data = redirect;
    file->len = sizeof(redirect) - 1;
    file->index = 0;
    file->flags = FS_FILE_FLAGS_HEADER_INCLUDED;
    return 1;
  }


  // 处理速度标定的独立响应
  if (name != NULL && strcmp(name, "/speed_cal_resp.txt") == 0) {
    if (xRespMutex != NULL)
      xSemaphoreTake(xRespMutex, portMAX_DELAY); // [MOD]
    if (g_speed_cal_resp_ready) {
      static char http_response[512];
      int content_len = strlen(g_speed_cal_resp_buf);

      // 速度标定始终返回 JSON 格式
      const char *content_type = "application/json; charset=utf-8";

      // 构造完整的HTTP响应
      int http_len = snprintf(http_response, sizeof(http_response),
                              "HTTP/1.1 200 OK\r\n"
                              "Content-Type: %s\r\n"
                              "Content-Length: %d\r\n"
                              "Connection: close\r\n"
                              "Cache-Control: no-cache\r\n"
                              "\r\n"
                              "%s",
                              content_type, content_len, g_speed_cal_resp_buf);

      // 安全检查
      if (http_len < 0 || http_len >= sizeof(http_response)) {
        snprintf(http_response, sizeof(http_response),
                 "HTTP/1.1 500 Internal Error\r\n"
                 "Content-Type: text/plain\r\n"
                 "Content-Length: 22\r\n"
                 "\r\n"
                 "Error: Buffer overflow");
      }

      g_speed_cal_resp_ready = 0;
      if (xRespMutex != NULL)
        xSemaphoreGive(xRespMutex); // [MOD]

      // 设置文件结构体
      web_attach_response(file, http_response, strlen(http_response));

      // // 重置独立响应标记
      // g_speed_cal_resp_ready = 0;

      xil_printf("[FS] 返回速度标定响应：%s\n", g_speed_cal_resp_buf);
      return 1;
    } else {
      if (xRespMutex != NULL)
        xSemaphoreGive(xRespMutex); // [MOD]
      xil_printf("[FS] 速度标定响应未准备好\n");
      return 0;
    }
  }

  // 处理重量校准的独立响应
  if (name != NULL && strcmp(name, "/weight_cal_resp.txt") == 0) {
    if (xRespMutex != NULL)
      xSemaphoreTake(xRespMutex, portMAX_DELAY); // [MOD]
    if (g_weight_cal_resp_ready) {
      static char http_response[512];
      int content_len = strlen(g_weight_cal_resp_buf);

      const char *content_type = "application/json; charset=utf-8";

      int http_len = snprintf(http_response, sizeof(http_response),
                              "HTTP/1.1 200 OK\r\n"
                              "Content-Type: %s\r\n"
                              "Content-Length: %d\r\n"
                              "Connection: close\r\n"
                              "Cache-Control: no-cache\r\n"
                              "\r\n"
                              "%s",
                              content_type, content_len, g_weight_cal_resp_buf);

      if (http_len < 0 || http_len >= sizeof(http_response)) {
        snprintf(http_response, sizeof(http_response),
                 "HTTP/1.1 500 Internal Error\r\n"
                 "Content-Type: text/plain\r\n"
                 "Content-Length: 22\r\n"
                 "\r\n"
                 "Error: Buffer overflow");
      }

      g_weight_cal_resp_ready = 0;
      if (xRespMutex != NULL)
        xSemaphoreGive(xRespMutex); // [MOD]

      web_attach_response(file, http_response, strlen(http_response));

      // g_weight_cal_resp_ready = 0;
      xil_printf("[FS] 返回重量校准响应：%s\n", g_weight_cal_resp_buf);
      return 1;
    } else {
      if (xRespMutex != NULL)
        xSemaphoreGive(xRespMutex); // [MOD]
      xil_printf("[FS] 重量校准响应未准备好\n");
      return 0;
    }
  }

  if (name != NULL && strcmp(name, "/web_resp.txt") == 0) {
    if (xRespMutex != NULL)
      xSemaphoreTake(xRespMutex, portMAX_DELAY); // [MOD]
    if (g_web_resp_ready) {
      static char http_response[2048];
      int content_len = strlen(g_web_resp_buf);
      const char *content_type = "text/plain; charset=utf-8";

      // 根据响应类型调整（可选：TG值可简化Content-Type）
      if (g_web_resp_type == 2 || g_web_resp_type == 3) {
        content_type = "text/plain"; // TG值/标定结果纯文本
      } else if (g_web_resp_type == 6) {
        content_type = "application/json; charset=utf-8";
      }

      // 构造完整的HTTP响应
      int http_len = snprintf(http_response, sizeof(http_response),
                              "HTTP/1.1 200 OK\r\n"
                              "Content-Type: %s\r\n"
                              "Content-Length: %d\r\n"
                              "Connection: close\r\n"
                              "Cache-Control: no-cache\r\n"
                              "\r\n" // 空行分隔头和体
                              "%s",
                              content_type, content_len, g_web_resp_buf);

      // 安全检查：防止缓冲区溢出
      if (http_len < 0 || http_len >= sizeof(http_response)) {
        snprintf(http_response, sizeof(http_response),
                 "HTTP/1.1 500 Internal Error\r\n"
                 "Content-Type: text/plain\r\n"
                 "Content-Length: 22\r\n"
                 "\r\n"
                 "Error: Buffer overflow");
      }

      g_web_resp_ready = 0;
      g_web_resp_type = 0;
      if (xRespMutex != NULL)
        xSemaphoreGive(xRespMutex); // [MOD]

      // 设置文件结构体
      web_attach_response(file, http_response, strlen(http_response));

      // // 重置通用响应标记
      // g_web_resp_ready = 0;
      // g_web_resp_type = 0;

      // // 调试日志
      // if (g_web_resp_type == 1) {
      //   xil_printf("[FS] 返回匀整参数响应：%s\n", g_web_resp_buf);
      // } else if (g_web_resp_type == 2) {
      //   xil_printf("[FS] 返回TG值响应：%s\n", g_web_resp_buf);
      // } else if (g_web_resp_type == 3) {
      //   xil_printf("[FS] 返回TG标定响应：%s\n", g_web_resp_buf);
      // } else if (g_web_resp_type == 4) {
      //   xil_printf("[FS] 返回网络参数响应：%s\n", g_web_resp_buf);
      // } else if (g_web_resp_type == 5) {
      //   xil_printf("[FS] 返回质量数据响应：%s\n", g_web_resp_buf);
      // } else if (g_web_resp_type == 6) {
      //   xil_printf("[FS] 返回登录响应：%s\n", g_web_resp_buf);
      // } else if (g_web_resp_type == 7) {
      //   xil_printf("[FS] 返回传感器校准响应：%s\n", g_web_resp_buf);
      // } else if (g_web_resp_type == 8) {
      //   xil_printf("[FS] 返回匀整参数设置响应：%s\n", g_web_resp_buf);
      // } else if (g_web_resp_type == 9) {
      //   xil_printf("[FS] 返回转速参数设置响应：%s\n", g_web_resp_buf);
      // }
      // xil_printf("[FS] 返回通用响应\n");
      return 1; // 返回1表示成功处理
    } else {
      ++g_web_resp_empty_count;
      xil_printf("[WEB RESP] empty count=%u seq=%u\r\n",
                 (unsigned)g_web_resp_empty_count,
                 (unsigned)g_web_resp_sequence);
      if (xRespMutex != NULL)
        xSemaphoreGive(xRespMutex); // [MOD]
      xil_printf("[FS] Web响应未准备好\n");
      return 0;
    }
  }

  /* 静态页面请求不逐次打印，避免 UART 输出阻塞 HTTP 发送。 */

  // /* 处理CGI请求 */
  // if (strstr(name, "setip.cgi") != NULL || strstr(name, "getip.cgi") != NULL
  // ||
  //     strstr(name, "setevenness.cgi") != NULL ||
  //     strstr(name, "getevenness.cgi") != NULL ||
  //     strstr(name, "getquality.cgi") != NULL ||
  //     strstr(name, "setquality.cgi") != NULL ||
  //     strstr(name, "login.cgi") != NULL || strstr(name, "logout.cgi") !=
  //     NULL) {
  //   xil_printf("[FS] CGI request detected: %s\n", name);

  //   // g_is_cgi_responding = 1;

  //   return 0; // 返回0表示让lwIP处理CGI
  // }

  // /* 处理登录页面 - 不需要认证 */
  // if (strcmp(name, "/login.html") == 0) {
  //   file->data = login_html;
  //   file->len = login_html_len;
  //   file->index = 0;
  //   file->flags = 0;
  //   // file->flags = FS_FILE_FLAGS_HEADER_INCLUDED;
  //   xil_printf("[FS] Serving login.html (no auth required)\n");
  //   return 1;
  // }

  // /* 认证检查 - 对其他所有页面 */
  // if (check_authentication(name) != AUTH_AUTHENTICATED) {
  //   xil_printf("[FS] Authentication required for: %s\n", name);
  //   /* 返回登录页面 */
  //   file->data = login_html;
  //   file->len = login_html_len;
  //   file->index = 0;
  //   file->flags = 0;
  //   // file->flags = FS_FILE_FLAGS_HEADER_INCLUDED;
  //   return 1;
  // }

  // /* 处理主页请求 */
  // if (strcmp(name, "/") == 0 || strcmp(name, "/index.shtml") == 0 ||
  //     strcmp(name, "/index.html") == 0) {
  //   // file->data = index_html;
  //   file->data = (const char *)index_html;
  //   file->len = index_html_len;
  //   file->index = 0;
  //   // file->flags = FS_FILE_FLAGS_SSI;
  //   file->flags = FS_FILE_FLAGS_HEADER_INCLUDED;
  //   // file->flags = 0;
  //   xil_printf("[FS] Serving index.html (authenticated)\n");
  //   return 1;
  // }

  // static const char not_found_html[] =
  //     "HTTP/1.0 404 Not Found\r\n"
  //     "Content-Type: text/html\r\n"
  //     "Content-Length: 120\r\n"
  //     "\r\n"
  //     "<html><body><h1>404 Not Found</h1><p>The requested resource %s was not
  //     " "found.</p></body></html>";
  // static char not_found_buf[512];

  // // 安全处理：截断过长的name，防止缓冲区溢出
  // char safe_name[128];
  // strncpy(safe_name, name, sizeof(safe_name) - 1);
  // safe_name[sizeof(safe_name) - 1] = '\0';

  // // 先计算响应体长度
  // int body_len = snprintf(NULL, 0,
  //                         "<html><body><h1>404 Not Found</h1><p>The requested
  //                         " "resource %s was not found.</p></body></html>",
  //                         safe_name);
  // // 格式化完整的404响应
  // int total_len = snprintf(not_found_buf, sizeof(not_found_buf),
  // not_found_html,
  //                          body_len, safe_name);

  // file->data = (void *)not_found_buf;
  // file->len = (total_len < sizeof(not_found_buf)) ? total_len
  //                                                 : sizeof(not_found_buf) -
  //                                                 1;
  // file->index = 0;
  // file->flags = FS_FILE_FLAGS_HEADER_INCLUDED;
  // xil_printf("[FS] 404 Not Found: %s\n", safe_name);
  // return 1;

  // ========== 4. CGI 请求（.cgi）交给 lwIP 的 CGI 机制 ==========
  if (strstr(name, ".cgi") != NULL) {
    xil_printf("[FS] CGI request: %s\n", name);
    return 0; // 返回 0 让 lwIP 调用 CGI 处理器
  }

  const char *protected_paths[] = {"/", "/index.html", "/index.shtml",
                                   "/index.htm", NULL};
  int need_auth = 0;
  for (int i = 0; protected_paths[i] != NULL; i++) {
    if (strcmp(name, protected_paths[i]) == 0) {
      need_auth = 1;
      break;
    }
  }

  if (need_auth) {
    // 检查认证状态
    if (check_authentication(name) != AUTH_AUTHENTICATED) {
      // 未认证，构造一个 303 重定向到 /login.html
      static char auth_redirect[256];
      int len = snprintf(auth_redirect, sizeof(auth_redirect),
                         "HTTP/1.1 303 See Other\r\n"
                         "Location: /login.html\r\n"
                         "Content-Length: 0\r\n"
                         "Connection: close\r\n"
                         "\r\n");
      if (len > 0 && len < sizeof(auth_redirect)) {
        file->data = auth_redirect;
        file->len = len;
        file->index = 0;
        file->flags = FS_FILE_FLAGS_HEADER_INCLUDED;
        xil_printf(
            "[FS] Authentication required for %s, redirecting to /login.html\n",
            name);
        return 1;
      } else {
        // 如果缓冲区不足，返回 500
        static char err_500[] =
            "HTTP/1.1 500 Internal Error\r\nContent-Length: 0\r\n\r\n";
        file->data = err_500;
        file->len = strlen(err_500);
        file->index = 0;
        file->flags = FS_FILE_FLAGS_HEADER_INCLUDED;
        return 1;
      }
    }
    // 已认证，继续交给默认 fsdata 处理（返回 0）
  }

  // ========== 5. 所有其他请求（静态文件）交由默认 fsdata 处理 ==========
  return 0;
}

void fs_close_custom(struct fs_file *file)
{
  if ((file->flags & WEB_FS_OWNED_RESPONSE) != 0U)
    vPortFree((void *)file->data);
}

/* ---------- Web 服务器任务 ---------- */
static void vWebServerTask(void *pv) {
  (void)pv;

  xil_printf("[Web] Waiting for lwIP to be ready...\n");

  /* 等待 lwIP 完全就绪 */
  xEventGroupWaitBits(xLWIP_EventGroup, 1 << 0, pdFALSE, pdTRUE, portMAX_DELAY);
  xil_printf("[Web] lwIP is ready, initializing HTTP server...\n");

  /* 初始化 HTTP 服务器 */
  httpd_init();

  http_set_ssi_handler(ssi_handler, ssi_tags, LWIP_ARRAYSIZE(ssi_tags));
  xil_printf("[Web] SSI handler registered with %d tags\n",
             LWIP_ARRAYSIZE(ssi_tags));

  http_set_cgi_handlers(cgi_table, sizeof(cgi_table) / sizeof(cgi_table[0]));
  xil_printf("[Web] CGI handlers registered with %d entries\n",
             sizeof(cgi_table) / sizeof(cgi_table[0]));

  const char *ip_str = ip4addr_ntoa(netif_ip4_addr(&server_netif));
  xil_printf("[Web] HTTP server ready on port 80\n");
  if (ip_str) {
    xil_printf("[Web] Access http://%s to configure parameters\n", ip_str);
  }
  // 初始化重量校准互斥锁
  xWeightCalMutex = xSemaphoreCreateMutex();
  if (xWeightCalMutex == NULL) {
    xil_printf("[Web] Failed to create weight cal mutex\n");
  }

  // 初始化额定速度标定互斥锁
  xSpeedCalMutex = xSemaphoreCreateMutex();
  if (xSpeedCalMutex == NULL) {
    xil_printf("[Web] Failed to create speed cal mutex\n");
  }

  /* 主循环 */
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(10000));
  }
}

/* 对外接口：创建 Web 服务器任务 */
void web_ip_cfg_init(void) {
  BaseType_t xResult;

  xRespMutex = xSemaphoreCreateMutex();
  if (xRespMutex == NULL) {
    xil_printf("[Web] Failed to create response mutex\n");
  }

  xResult = xTaskCreate(vWebServerTask, "WebServer",
                        4096, /* 16 KB，避免占满 CPU0 FreeRTOS heap */
                        NULL, tskIDLE_PRIORITY + 1, NULL);

  if (xResult == pdPASS) {
    xil_printf("[Web] Web server task created successfully\n");
  } else {
    xil_printf("[Web] Failed to create web server task\n");
  }
}
