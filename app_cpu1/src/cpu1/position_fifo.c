/*
 * position_fifo.c - 2ms输入 + 1ms输出版本（修复版）
 */

#include "position_fifo.h"
#include "amp_shared.h"
#include "cpu1_appl_io.h"
#include "cpu1_realtime_input.h"
#include "xil_io.h"
#include "FreeRTOS.h"
#include "task.h"
#include "xil_types.h"
#define ENC_POSITION CPU1_ENCODER_POSITION
typedef Cpu1AlarmState AlarmStatus_t;
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PRINT_CALIB_WARN 0

#define ENC_PPR 1024 // 编码器线数
// #define ENC_MM_PER_PULSE (ROLLER_CIRCUMFERENCE / (ENC_PPR * 2.0f))
// TM13A T3编码器安装位置在传动轴上
#define ENC_MM_PER_PULSE (ROLLER_CIRCUMFERENCE * 0.8 / ENC_PPR)

// 三罗拉低速启动时，编码器可能1-2个脉冲抖动
#define ENC_MIN_VALID_PULSE 1 // 最小有效脉冲数

#define MM_PER_DMA_FRAME_MAX 20.0f // 假设最大速度下2ms走20mm

#define MAX_ACCUMULATOR_MM 50.0f

#define SPEED_CONSISTENCY_THRESHOLD                                            \
  0.15f // 编码器瞬时速度与伺服反馈速度偏差15%视为异常

extern u16 BackRollerRatedSpeed, BackRollerCreepSpeed, BackRollerInchingSpeed;
extern u16 BackRollerRatedSpeedCal, BackRollerCreepSpeedCal,
    BackRollerInchingSpeedCal;

extern AlarmStatus_t g_alarm_status;

typedef struct {
  double position_mm; // 该采样点对应的位置
  int16_t voltage;   // 该采样点的电压
} SamplePoint_t;

typedef struct {
  uint8_t valid;

  float v0, v1, v2;
  float u0, u1, u2;

  float k1, b1; // 寸行 -> 蠕行
  float k2, b2; // 蠕行 -> 额定

  float v_min, v_max;
  float volt_min_safe, volt_max_safe;

  // 用于脏检查
  u16 last_v0, last_v1, last_v2;
  u16 last_u0, last_u1, last_u2;
} CalibCache_t;

static CalibCache_t g_calib = {0};

// static PositionDataPoint g_static_buffer[STATIC_QUEUE_CAPACITY];
// static PositionFIFO g_static_queue;

// 改为：强制分配到 DDR 内存（不使用 OCM）
static PositionDataPoint g_static_buffer[STATIC_QUEUE_CAPACITY]
    __attribute__((section(".ddr_data")));
static PositionFIFO g_static_queue __attribute__((section(".ddr_data")));

static uint8_t g_fifo_initialized = 0;

// 四舍五入到整数 (替代 round)
static inline int32_t float_round(float x) {
  if (x >= 0) {
    return (int32_t)(x + 0.5f);
  } else {
    return (int32_t)(x - 0.5f);
  }
}

PositionFIFO *initPositionFIFO(int capacity, float deadzoneLength_mm,
                               float targetInterval_mm) {
  if (g_fifo_initialized) {
    return &g_static_queue;
  }

  if (capacity <= 0 || !isfinite(deadzoneLength_mm) || deadzoneLength_mm <= 0.0f)
    return NULL;
  if (capacity > STATIC_QUEUE_CAPACITY) {
    capacity = STATIC_QUEUE_CAPACITY;
  }

  if (!isfinite(targetInterval_mm) || targetInterval_mm <= 0.0f) {
    targetInterval_mm = TARGET_POSITION_INTERVAL_MM;
  }
  if (deadzoneLength_mm / targetInterval_mm > capacity ||
      deadzoneLength_mm / targetInterval_mm < 0.5f)
    return NULL;

  memset(&g_static_queue, 0, sizeof(PositionFIFO));
  memset(g_static_buffer, 0, sizeof(g_static_buffer));

  g_static_queue.buffer = g_static_buffer;
  g_static_queue.capacity = capacity;
  g_static_queue.deadzoneLength_mm = deadzoneLength_mm;
  g_static_queue.targetInterval_mm = targetInterval_mm;

  if (!setDeadzoneLength(&g_static_queue, deadzoneLength_mm)) return NULL;
  g_static_queue.targetQueueLength = (int)g_static_queue.requestedPoints;

  g_static_queue.inputAccumulator = 0.0f;
  g_static_queue.cumulativePos_mm = 0.0f;

  g_static_queue.outputAccumulator = 0.0f;
  g_static_queue.dmaInterval_us = 2000;

  g_static_queue.deadzonePassed = false;
  g_static_queue.deadzoneStartPos_mm = 0.0f;

  g_static_queue.totalRawSamples = 0;
  g_static_queue.totalPositionSamples = 0;
  g_static_queue.totalOutputs = 0;
  g_static_queue.overflowCount = 0;
  g_static_queue.underflowCount = 0;
  g_static_queue.totalLagSum = 0;
  g_static_queue.maxLag_mm = 0;

  g_static_queue.intervalBuffer.active = false;
  g_static_queue.intervalBuffer.sum = 0;
  g_static_queue.intervalBuffer.count = 0;

  g_static_queue.enc_last_pulse = Xil_In32(ENC_POSITION);
  g_static_queue.total_accumulated_pulses = 0;
  g_static_queue.logical_origin_mm = 0.0f; // 逻辑原点偏移，初始为0

  g_static_queue.total_accumulated_mm = 0.0f;

  g_fifo_initialized = 1;

  return &g_static_queue;
}

static void fifo_record_rejection(uint32_t kind, uint32_t pulses, uint32_t dt_us) {
  volatile AmpSlot *slot = &amp_shared()->cpu[1];
  uint32_t next = amp_next_publish_seq(slot->fifo_diag_seq);
  slot->fifo_diag_seq = next - 1U;
  amp_barrier();
  slot->fifo_diag_kind = kind;
  slot->fifo_diag_pulses = pulses;
  slot->fifo_diag_dt_us = dt_us;
  amp_barrier();
  slot->fifo_diag_seq = next;
}

static double getEncoderDeltaMm(volatile PositionFIFO *queue, uint32_t curr_pulse,
                               uint32_t delta_raw, uint32_t dt_us) {

  //   static uint32_t last_print_us = 0;
  // static uint32_t print_count = 0;
  int32_t delta = 0;
  if (delta_raw <= 512U)
    delta = (int32_t)delta_raw;
  else if (delta_raw >= UINT32_MAX - 511U)
    delta = -(int32_t)(0U - delta_raw);
  else
    fifo_record_rejection(1U, delta_raw, dt_us);
  // // 限制单次最大位移（例如 35mm）
  // if (abs(delta) > 512) { // 512 脉冲 ≈ 35mm
  //   delta = 0;
  // }
  double delta_mm = (double)delta * ENC_MM_PER_PULSE;
  queue->total_accumulated_mm += delta_mm;
  queue->enc_last_pulse = curr_pulse;

  // uint32_t now_us = getSystemTime_us();   // 需要包含 time_utils.h
  //   if (now_us - last_print_us >= 1000000) {  // 1秒
  //       last_print_us = now_us;
  //       print_count++;

  //       // 将 delta_mm 拆分为整数和小数部分，便于打印（xil_printf 不支持 %f）
  //       int32_t delta_mm_int = (int32_t)delta_mm;
  //       int32_t delta_mm_frac = (int32_t)((delta_mm - delta_mm_int) * 1000);
  //       if (delta_mm_frac < 0) delta_mm_frac = -delta_mm_frac;

  //       xil_printf("[ENC_PRINT #%u] curr_pulse=0x%X, last_pulse=0x%X, "
  //                  "delta_raw=%d, delta=%d, delta_mm=%d.%03d mm, "
  //                  "total_accum=%.3f\n",
  //                  print_count,
  //                  curr_pulse,
  //                  queue->enc_last_pulse,
  //                  delta_raw,
  //                  delta,
  //                  delta_mm_int, delta_mm_frac,
  //                  queue->total_accumulated_mm);
  //   }

  // float ret = (float)queue->total_accumulated_mm;
  return queue->total_accumulated_mm; // 不转 float;
}
//=============================================================================
// 其他辅助函数（保持不变）
//=============================================================================
void getQueueStats(volatile PositionFIFO *queue, QueueStats *stats) {
  if (!queue || !stats)
    return;

  stats->currentCount = queue->count;
  stats->targetCount = queue->targetQueueLength;
  stats->capacity = queue->capacity;
  stats->totalOutputs = queue->totalOutputs;
  stats->totalPositionSamples = queue->totalPositionSamples;
  stats->overflowCount = queue->overflowCount;
  stats->underflowCount = queue->underflowCount;
  stats->avgLag_mm = (queue->totalOutputs > 0)
                         ? (queue->totalLagSum / queue->totalOutputs)
                         : 0;
  stats->maxLag_mm = queue->maxLag_mm;

  if (queue->count > 0) {
    stats->minPos_mm = queue->buffer[queue->tail].position_mm;
    int lastIdx = (queue->tail + queue->count - 1) % queue->capacity;
    stats->maxPos_mm = queue->buffer[lastIdx].position_mm;
    stats->queueSpan_mm = stats->maxPos_mm - stats->minPos_mm;
  } else {
    stats->minPos_mm = stats->maxPos_mm = 0;
    stats->queueSpan_mm = 0;
  }
}

void printQueueStatus(volatile PositionFIFO *queue) {
  if (!queue)
    return;

  static int printCount = 0;
  if (++printCount % 100 == 0) {
    QueueStats stats;
    getQueueStats(queue, &stats);

    int pos_int = (int)fmin(queue->cumulativePos_mm * 10.0, 2147483647.0);
    int speed_int = (int)(queue->currentSpeed_mm_s);
    int avgLag_int = (int)(stats.avgLag_mm * 10);
    int maxLag_int = (int)(stats.maxLag_mm * 10);

    xil_printf("\n=== FIFO Status ===\n");
    xil_printf("Pos: %d.%d mm, Speed: %d mm/s\n", pos_int / 10, pos_int % 10,
               speed_int);
    xil_printf("Queue: %d/%d (target=%d)\n", stats.currentCount, stats.capacity,
               stats.targetCount);
    xil_printf("Points: in=%u, out=%u\n", stats.totalPositionSamples,
               stats.totalOutputs);
    xil_printf("Lag: avg=%d.%d mm, max=%d.%d mm\n", avgLag_int / 10,
               avgLag_int % 10, maxLag_int / 10, maxLag_int % 10);
    xil_printf("Overflow: %u, Underflow: %u\n", stats.overflowCount,
               stats.underflowCount);
    xil_printf("==================\n");
  }
}

double getCurrentPosition(volatile PositionFIFO *queue) {
  return queue ? queue->cumulativePos_mm : 0;
}
float getCurrentSpeed(volatile PositionFIFO *queue) {
  return queue ? queue->currentSpeed_rpm : 0;
}
double getRemainingDeadzone(volatile PositionFIFO *queue) {
  if (!queue) return 0;
  int diff = (int)queue->requestedPoints - queue->count;
  return (diff < 0 ? -diff : diff) * queue->targetInterval_mm;
}
bool isDeadzonePassed(volatile PositionFIFO *queue) {
  return queue && queue->requestedPoints == (uint32_t)queue->targetQueueLength &&
         queue->deadzonePassed;
}
double getAverageLag(volatile PositionFIFO *queue) {
  if (!queue || queue->totalOutputs == 0)
    return 0;
  return queue->totalLagSum / queue->totalOutputs;
}

DeadzoneStatus getDeadzoneStatus(volatile PositionFIFO *queue) {
  DeadzoneStatus status = {0};
  if (!queue)
    return status;
  status.passed = isDeadzonePassed(queue);
  status.startPos_mm = queue->deadzoneStartPos_mm;
  status.endPos_mm = queue->deadzoneStartPos_mm + queue->deadzoneLength_mm;
  status.moved_mm = queue->cumulativePos_mm - queue->deadzoneStartPos_mm;
  status.remaining_mm = getRemainingDeadzone(queue);
  status.currentPoints = queue->totalPositionSamples;
  status.targetPoints = queue->targetQueueLength;
  return status;
}

void resetDeadzone(volatile PositionFIFO *queue) {
  if (!queue)
    return;
  taskENTER_CRITICAL(); // 加锁保护

  uint32_t curr_pulse = Xil_In32(ENC_POSITION);
  // 重新计算绝对位置：使用当前累积脉冲减去原点脉冲（这里简化，直接使用本次脉冲值）
  // 注意：如果之前从未校准原点，需要有一个基准。这里假设 total_accumulated_mm
  // 是可信的， 但我们要复位，所以简单做法：
  // float abs_pos =
  //     (float)curr_pulse * ENC_MM_PER_PULSE; // 或使用更精确的原点计算
  // 更可靠的：如果之前有累积值，可以用累积值，但复位需要重设零点。

  // queue->logical_origin_mm = abs_pos; // 新零点偏移
  queue->total_accumulated_mm = 0.0f; // 从此绝对位置开始累积
  queue->enc_last_pulse = curr_pulse; // 记录当前脉冲
  // queue->last_frame_abs = abs_pos;    // 保证下一帧不产生跳跃
  // 关键：与下一次 frame_end_abs 保持同一坐标系
  queue->last_frame_abs = 0.0f;
  queue->logical_origin_mm = 0.0f;

  // 核心死区状态
  queue->deadzonePassed = false;
  queue->deadzoneStartPos_mm = 0.0f; // 从头开始

  // 位置与累积器
  queue->cumulativePos_mm = 0.0f; // 【必须加】全局位置清零
  queue->inputAccumulator = 0.0f;
  queue->outputAccumulator = 0.0f;

  // 采样与输出计数
  queue->totalPositionSamples = 0;
  queue->totalOutputs = 0;

  // 滞后统计
  queue->totalLagSum = 0.0f;
  queue->maxLag_mm = 0.0f;

  // 速度状态
  queue->currentSpeed_rpm = 0;
  queue->currentSpeed_mm_s = 0.0f;

  queue->targetQueueLength = (int)queue->requestedPoints;
  queue->deadzoneLength_mm = queue->targetQueueLength * queue->targetInterval_mm;

  clearQueue(queue);
  taskEXIT_CRITICAL();
}

void clearQueue(volatile PositionFIFO *queue) {
  if (!queue)
    return;
  queue->head = 0;
  queue->tail = 0;
  queue->count = 0;
  queue->deadzonePassed = false;
  queue->settledPoints = 0U;
  queue->growHold = false;
  queue->output_window_next = 0U;
  queue->output_window_count = 0U;
  queue->intervalBuffer.active = false;
  queue->intervalBuffer.sum = 0;
  queue->intervalBuffer.count = 0;
}

void syncPositionWithEncoder(volatile PositionFIFO *queue,
                             double encoderPosition_mm) {
  if (!queue)
    return;
  double error = encoderPosition_mm - queue->cumulativePos_mm;
  if (fabs(error) > 1.0f) {
    xil_printf("Position sync: error=%.1f mm\n", error);
    queue->cumulativePos_mm = encoderPosition_mm;
  }
}

void freePositionFIFO(volatile PositionFIFO *queue) {
  (void)queue;
  g_fifo_initialized = 0;
}
int getTargetQueueLength(volatile PositionFIFO *queue) {
  return queue ? queue->targetQueueLength : 0;
}
bool isQueueHealthy(volatile PositionFIFO *queue) {
  if (!queue)
    return false;
  int diff = queue->count - queue->targetQueueLength;
  return (diff >= -50 && diff <= 50);
}
float getQueueFillRate(volatile PositionFIFO *queue) {
  if (!queue || queue->targetQueueLength == 0)
    return 0;
  return (queue->count * 100.0f) / queue->targetQueueLength;
}

static void update_calib_cache(void) {
  u16 v0 = BackRollerInchingSpeed;
  u16 v1 = BackRollerCreepSpeed;
  u16 v2 = BackRollerRatedSpeed;
  u16 u0 = BackRollerInchingSpeedCal;
  u16 u1 = BackRollerCreepSpeedCal;
  u16 u2 = BackRollerRatedSpeedCal;

  // 参数没变，直接返回
  if (g_calib.valid && g_calib.last_v0 == v0 && g_calib.last_v1 == v1 &&
      g_calib.last_v2 == v2 && g_calib.last_u0 == u0 && g_calib.last_u1 == u1 &&
      g_calib.last_u2 == u2) {
    return;
  }

  // 记录当前值
  g_calib.last_v0 = v0;
  g_calib.last_v1 = v1;
  g_calib.last_v2 = v2;
  g_calib.last_u0 = u0;
  g_calib.last_u1 = u1;
  g_calib.last_u2 = u2;

  // 有效性检查
  if (v0 == 0 || v1 == 0 || v2 == 0 || u0 == 0 || u1 == 0 || u2 == 0 ||
      !(v0 < v1 && v1 < v2) ||
      !(u0 < u1 && u1 < u2)) {
    g_calib.valid = 0;
    return;
  }

  g_calib.valid = 1;

  g_calib.v0 = (float)v0;
  g_calib.v1 = (float)v1;
  g_calib.v2 = (float)v2;
  g_calib.u0 = (float)u0;
  g_calib.u1 = (float)u1;
  g_calib.u2 = (float)u2;

  // 预计算两段斜率和截距
  float denom1 = g_calib.v1 - g_calib.v0;
  float denom2 = g_calib.v2 - g_calib.v1;

  g_calib.k1 = (g_calib.u1 - g_calib.u0) / denom1;
  g_calib.b1 = g_calib.u0 - g_calib.k1 * g_calib.v0;

  g_calib.k2 = (g_calib.u2 - g_calib.u1) / denom2;
  g_calib.b2 = g_calib.u1 - g_calib.k2 * g_calib.v1;

  // 预计算限幅
  g_calib.v_min = g_calib.v0 * 0.02f;
  g_calib.v_max = g_calib.v2 * 1.25f;

  g_calib.volt_min_safe = g_calib.u0 * 0.75f;
  g_calib.volt_max_safe = g_calib.u2 * 1.25f;
}

static float get_calib_voltage_by_speed_projection(float cur_speed) {
  update_calib_cache();

  if (!g_calib.valid) {
#if PRINT_CALIB_WARN
    static bool warned = false;
    if (!warned) {
      xil_printf("WARN: Calibration parameters invalid\n");
      warned = true;
    }
#endif
    return -1.0f;
  }

  // 速度限幅
  if (cur_speed < g_calib.v_min)
    cur_speed = g_calib.v_min;
  if (cur_speed > g_calib.v_max)
    cur_speed = g_calib.v_max;

  // 分段线性插值，直接用预计算斜率/截距
  float u_cur;
  if (cur_speed <= g_calib.v1) {
    u_cur = g_calib.k1 * cur_speed + g_calib.b1;
  } else {
    u_cur = g_calib.k2 * cur_speed + g_calib.b2;
  }

  // 安全限幅
  if (u_cur < g_calib.volt_min_safe)
    u_cur = g_calib.volt_min_safe;
  if (u_cur > g_calib.volt_max_safe)
    u_cur = g_calib.volt_max_safe;

  return u_cur;
}

static int16_t correct_voltage_by_speed(int16_t raw_voltage, float cur_speed) {
  if (cur_speed <= 0)
    return raw_voltage;

  float ref_voltage = get_calib_voltage_by_speed_projection(cur_speed);
  if (ref_voltage <= 0)
    return raw_voltage;

  // 直接使用缓存中的额定标定电压
  if (!g_calib.valid || g_calib.u2 <= 0)
    return raw_voltage;

  float factor = g_calib.u2 / ref_voltage;
  // int16_t corrected = (int16_t)((float)raw_voltage * factor);

  // if (corrected > 16383)
  //   corrected = 16383;
  // if (corrected < 0)
  //   corrected = 0;

  float v = (float)raw_voltage * factor;
  if (v > 16383.0f)
    v = 16383.0f;
  if (v < 0.0f)
    v = 0.0f;
  int16_t corrected = (int16_t)v;
  return corrected;
}

static inline void fifo_take_point(volatile PositionFIFO *queue, double true_logical) {
  queue->output_window[queue->output_window_next] =
      queue->buffer[queue->tail].voltage;
  queue->output_window_next =
      (queue->output_window_next + 1U) % FIFO_OUTPUT_WINDOW_POINTS;
  if (queue->output_window_count < FIFO_OUTPUT_WINDOW_POINTS)
    queue->output_window_count++;
  double point_pos = queue->buffer[queue->tail].position_mm;
  double lag = true_logical - point_pos;
  queue->totalLagSum += lag;
  if (fabs(lag) > queue->maxLag_mm)
    queue->maxLag_mm = fabs(lag);
  queue->tail = (queue->tail + 1) % queue->capacity;
  queue->count--;
  queue->totalOutputs++;
}

bool process1msAndOutput(volatile PositionFIFO *queue, int16_t current_voltage,
                         uint32_t dt_us, float servo_speed_rpm,
                         int16_t *output_voltage, uint32_t elapsed_us) {
  if (!queue || !output_voltage)
    return false;

  // ========== 1. 位移计算 ==========
  uint32_t curr_pulse = Xil_In32(ENC_POSITION);
  uint32_t delta_raw = curr_pulse - queue->enc_last_pulse;
  double frame_end_abs = getEncoderDeltaMm(queue, curr_pulse, delta_raw, elapsed_us);

  // /* Test input: 3385 mm/s. Use the same double accumulator as the encoder. */
  // queue->total_accumulated_mm += 3385.0 * dt_us / 1000000.0;
  // double frame_end_abs = queue->total_accumulated_mm;

  /* The encoder baseline and both position counters start together at reset. */
  double frame_delta_mm = frame_end_abs - queue->last_frame_abs;
  queue->last_frame_abs = frame_end_abs;

  // 位移保护
  // int32_t delta_mm_int = (int32_t)(frame_delta_mm * 1000);
  // if (delta_mm_int > 50 * 1000 || delta_mm_int < -50 * 1000) {
  //   xil_printf("WARN: delta too big! %d.%03d mm\n", delta_mm_int / 1000,
  //              abs(delta_mm_int) % 1000);
  //   return true;
  // }
  if (frame_delta_mm > 50.0 || frame_delta_mm < -50.0) {
    fifo_record_rejection(2U, delta_raw, elapsed_us);
    return false;
  }
  // int32_t delta_mm_int = (int32_t)(frame_delta_mm * 1000.0);
  // if (fabsf(frame_delta_mm) < 0.001f) return false;

  // ========== 2. 更新速度 ==========
  if (dt_us > 0)
    queue->currentSpeed_mm_s = frame_delta_mm * 1000000.0f / dt_us;

    // ========== 新增：20ms 窗口平均速度检测（独立变量） ==========
#define SPEED_WINDOW_US (50 * 1000) // 50 ms
  static double window_accum_mm = 0.0;
  static float window_servo_sum_rpm = 0.0f; // 累积伺服转速 (rpm)
  static uint32_t window_time_us = 0;
  static uint32_t window_frame_cnt = 0; // 累积帧数，用于伺服平均
  static uint32_t enc_error_count = 0;

  // 累积
  window_accum_mm += frame_delta_mm;
  window_servo_sum_rpm += servo_speed_rpm; // 注意：servo_speed_rpm 是当前传入值
  window_time_us += dt_us;
  window_frame_cnt++;

  // 当累积时间达到窗口大小时，计算平均速度并判断
  if (window_time_us >= SPEED_WINDOW_US) {
    double avg_encoder_speed = window_accum_mm * 1000000.0f / window_time_us;
    float avg_servo_speed_rpm = window_servo_sum_rpm / window_frame_cnt;
    float avg_servo_speed_mm_s =
        avg_servo_speed_rpm * EFFECTIVE_CIRCUMFERENCE / 60.0f;

    float speed_error = 0.0f;
    if (avg_servo_speed_mm_s > 200.0f) {
      speed_error =
          (avg_encoder_speed - avg_servo_speed_mm_s) / avg_servo_speed_mm_s;
      if (speed_error < 0)
        speed_error = -speed_error;
    }

    // 更新错误计数
    if (avg_servo_speed_mm_s > 200.0f &&
        speed_error > SPEED_CONSISTENCY_THRESHOLD) {
      if (enc_error_count < 40U)
        ++enc_error_count;
    } else {
      enc_error_count = 0;
    }

    // 报警触发（持续 40 个窗口异常，即 2 秒）
    if (enc_error_count >= 40) {
      g_alarm_status.enc_alarm = 1;
      // 可选打印日志
      // xil_printf("ENC ALARM: avg=%.1f mm/s, servo=%.1f mm/s, err=%.1f%%\n",
      //            avg_encoder_speed, servo_speed_mm_s, speed_error*100);
    }
    // 复位窗口
    window_accum_mm = 0.0f;
    window_servo_sum_rpm = 0.0f;
    window_time_us = 0;
    window_frame_cnt = 0;
  }

  int16_t corrected_voltage =
      correct_voltage_by_speed(current_voltage, queue->currentSpeed_mm_s);

  // ========== 3. 输入：生成 1mm 点 ==========
  queue->inputAccumulator += frame_delta_mm;
  if (queue->inputAccumulator > 100.0f)
    queue->inputAccumulator = 100.0f;
  if (queue->inputAccumulator < 0.0f)
    queue->inputAccumulator = 0.0f;
  int points_to_input = (int)queue->inputAccumulator;
  queue->inputAccumulator -= points_to_input;

  if (points_to_input <= 0)
    return false;

  // Only the control cycle changes ring indices. Sample one request per frame.
  const int target = (int)queue->requestedPoints;
  if (target != queue->targetQueueLength) {
    queue->targetQueueLength = target;
    queue->deadzonePassed = false;
    queue->settledPoints = 0U;
    queue->growHold = false;
  }
  const double true_logical = frame_end_abs - queue->logical_origin_mm;
  int keep = target;
  int emitted = 0;
  if (queue->count > target) {
    // Shorten by one extra point per moving frame, never discard history.
    fifo_take_point(queue, true_logical);
    ++emitted;
    keep = queue->count;
  } else if (queue->count < target && queue->output_window_count != 0U) {
    // Alternate hold and delivery when only one point arrives per frame.
    bool grow = points_to_input > 1 || !queue->growHold;
    queue->growHold = grow;
    keep = queue->count + (grow ? 1 : 0);
  }

  for (int i = 0; i < points_to_input; i++) {
    // Consume before overwrite even at a delay of exactly 2000 points.
    if (queue->count >= keep) {
      fifo_take_point(queue, true_logical);
      ++emitted;
      if (keep == target && queue->settledPoints < FIFO_OUTPUT_WINDOW_POINTS)
        ++queue->settledPoints;
    }
    queue->cumulativePos_mm += 1.0;
    int idx = queue->head;
    queue->buffer[idx].voltage = corrected_voltage;
    queue->buffer[idx].voltage_raw = current_voltage;
    queue->buffer[idx].speed_mm_s = queue->currentSpeed_mm_s; // 记录速度
    queue->buffer[idx].position_mm = queue->cumulativePos_mm;
    queue->head = (queue->head + 1) % queue->capacity;
    queue->count++;
    queue->totalPositionSamples++;
  }

  queue->deadzoneLength_mm =
      (queue->output_window_count ? queue->count : target) * queue->targetInterval_mm;
  if (!emitted)
    return false;
  unsigned count = queue->output_window_count;
  unsigned oldest = (queue->output_window_next + FIFO_OUTPUT_WINDOW_POINTS -
                     count) % FIFO_OUTPUT_WINDOW_POINTS;
  int32_t weighted_sum = 0;
  int32_t weight_sum = 0;
  for (unsigned i = 0; i < count; i++) {
    int32_t weight = (int32_t)i + 1;
    unsigned index = (oldest + i) % FIFO_OUTPUT_WINDOW_POINTS;
    weighted_sum += weight * queue->output_window[index];
    weight_sum += weight;
  }
  *output_voltage = (int16_t)(weighted_sum / weight_sum);
  // Only a complete window at the requested delay may start CV measurement.
  queue->deadzonePassed = queue->settledPoints == FIFO_OUTPUT_WINDOW_POINTS;
  return true;
}

bool setDeadzoneLength(volatile PositionFIFO *queue, float new_length_mm) {
  if (!queue || !(queue->targetInterval_mm > 0.0f))
    return false;
  float points = new_length_mm / queue->targetInterval_mm;
  if (!(points >= 0.5f && points <= queue->capacity))
    return false;
  queue->requestedPoints = (uint32_t)(points + 0.5f);
  return true;
}
