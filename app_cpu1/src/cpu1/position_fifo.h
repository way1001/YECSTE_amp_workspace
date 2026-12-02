/*
 * position_fifo.h - 基于时间戳同步的静态分配版本
 */

#ifndef POSITION_FIFO_H_
#define POSITION_FIFO_H_

#include <stdbool.h>
#include <stdint.h>


//=============================================================================
// 机械参数配置
//=============================================================================
#define ROLLER_DIAMETER_MM 30.0f
#define ROLLER_CIRCUMFERENCE (ROLLER_DIAMETER_MM * 3.1415926535f)
#define PROLLER_DIAMETER_MM 40.0f
#define PROLLER_CIRCUMFERENCE (PROLLER_DIAMETER_MM * 3.1415926535f)

extern const float GearRatio;

#define EFFECTIVE_CIRCUMFERENCE (ROLLER_CIRCUMFERENCE * GearRatio)

#define DEADZONE_LENGTH_MM 950.0f

//=============================================================================
// 采样系统参数
//=============================================================================
#define DMA_SAMPLES_PER_2MS 20           // 每2ms 20个采样点
#define TARGET_POSITION_INTERVAL_MM 1.0f // 每1mm一个控制点

//=============================================================================
// 队列配置（静态分配）
//=============================================================================
#define STATIC_QUEUE_CAPACITY 2000 // 静态分配2000个点

//=============================================================================
// 辅助宏
//=============================================================================
#define FLOAT_TO_INT(f, scale) ((int)((f) * (scale) + 0.5f))

//=============================================================================
// 数据结构
//=============================================================================
typedef struct {
  int16_t voltage;     // 补偿后电压（用于控制输出）
  int16_t voltage_raw; // 原始未补偿电压（用于标定）
  float position_mm;
  float speed_mm_s;
  uint32_t sample_index;
  uint8_t raw_count;
} PositionDataPoint;

typedef struct {
  bool passed;
  float startPos_mm;
  float endPos_mm;
  float moved_mm;
  float remaining_mm;
  int currentPoints;
  int targetPoints;
} DeadzoneStatus;

typedef struct {
  int currentCount;
  int targetCount;
  int capacity;
  uint32_t totalOutputs;
  uint32_t totalPositionSamples;
  uint32_t overflowCount;
  uint32_t underflowCount;
  float avgLag_mm;
  float maxLag_mm;
  float minPos_mm;
  float maxPos_mm;
  float queueSpan_mm;
} QueueStats;

typedef struct {
  PositionDataPoint *buffer;
  int capacity;
  int head;
  int tail;
  int count;

  float lastOutputPos_mm;

  volatile float cumulativePos_mm;
  float deadzoneLength_mm;

  float currentSpeed_rpm;
  volatile float currentSpeed_mm_s;

  float targetInterval_mm;

  volatile float inputAccumulator;
  volatile float outputAccumulator;

  uint32_t dmaInterval_us;

  struct {
    int32_t sum;
    int count;
    bool active;
  } intervalBuffer;

  bool deadzonePassed;
  float deadzoneStartPos_mm;

  uint32_t totalRawSamples;
  volatile uint32_t totalPositionSamples;
  uint32_t totalOutputs;
  uint32_t overflowCount;
  uint32_t underflowCount;

  float maxLag_mm;
  float totalLagSum;

  int targetQueueLength;

  volatile uint32_t enc_last_pulse;           // 必须 volatile
  volatile uint64_t total_accumulated_pulses; // 必须 64位 + volatile

  float logical_origin_mm;

  volatile double total_accumulated_mm;

  double last_frame_abs;

} PositionFIFO;

// API 函数
PositionFIFO *initPositionFIFO(int capacity, float deadzoneLength_mm,
                               float targetInterval_mm);
DeadzoneStatus getDeadzoneStatus(volatile PositionFIFO *queue);
float getCurrentPosition(volatile PositionFIFO *queue);
float getCurrentSpeed(volatile PositionFIFO *queue);
float getRemainingDeadzone(volatile PositionFIFO *queue);
bool isDeadzonePassed(volatile PositionFIFO *queue);
float getAverageLag(volatile PositionFIFO *queue);
void resetDeadzone(volatile PositionFIFO *queue);
void clearQueue(volatile PositionFIFO *queue);
void printQueueStatus(volatile PositionFIFO *queue);
void freePositionFIFO(volatile PositionFIFO *queue);
void syncPositionWithEncoder(volatile PositionFIFO *queue,
                             float encoderPosition_mm);
void getQueueStats(volatile PositionFIFO *queue, QueueStats *stats);
int getTargetQueueLength(volatile PositionFIFO *queue);
bool isQueueHealthy(volatile PositionFIFO *queue);
float getQueueFillRate(volatile PositionFIFO *queue);
bool process1msAndOutput(volatile PositionFIFO *queue, int16_t current_voltage,
                         uint32_t dt_us, float servo_speed_rpm,
                         int16_t *output_voltage);
void setDeadzoneLength(volatile PositionFIFO *queue, float new_length_mm);
#endif