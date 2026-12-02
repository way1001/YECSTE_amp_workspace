#ifndef CPU0_QUALITY_SNAPSHOT_H
#define CPU0_QUALITY_SNAPSHOT_H

#include <stdint.h>

#define CPU0_QUALITY_HISTORY_SIZE 100U

/* CPU0 质量计算到 Modbus/网页的稳定数据边界。内部 DMA 缓冲不跨模块暴露。 */
typedef struct {
    uint32_t sequence;
    uint32_t valid;
    uint32_t sample_sequence;
    uint32_t position_mm;
    uint32_t speed_milli;
    uint32_t velocity_rpm_milli;
    uint32_t line_speed_milli;
    uint32_t frame_distance_milli;
    uint32_t sample_count;
    int32_t sample_average;
    int32_t sample_minimum;
    int32_t sample_maximum;
    int32_t thickness_raw;
    int32_t thickness_deviation;
    int64_t window_1m_sum;
    int64_t window_1m_raw_sum;
    int64_t window_1m_raw_sum_sq;
    int64_t window_5m_raw_sum;
    int64_t window_5m_raw_sum_sq;
    uint32_t window_5m_count;
    uint32_t window_5m_ready;
    int64_t window_10m_raw_sum;
    int64_t window_10m_raw_sum_sq;
    uint32_t window_10m_count;
    uint32_t window_10m_ready;
    uint32_t window_1m_count;
    int32_t window_1m_average;
    uint32_t window_1m_ready;
    int32_t cv_1m_raw;
    int32_t cv_5m_raw;
    int32_t cv_10m_raw;
    int32_t cv_full_raw;
    uint16_t cv_history[CPU0_QUALITY_HISTORY_SIZE];
    int16_t a_history[CPU0_QUALITY_HISTORY_SIZE];
    int16_t a_history_1m[CPU0_QUALITY_HISTORY_SIZE];
    int16_t a_history_5m[CPU0_QUALITY_HISTORY_SIZE];
    int16_t a_history_10m[CPU0_QUALITY_HISTORY_SIZE];
    uint16_t cv_history_1m[CPU0_QUALITY_HISTORY_SIZE];
    uint16_t cv_history_5m[CPU0_QUALITY_HISTORY_SIZE];
    uint16_t cv_history_10m[CPU0_QUALITY_HISTORY_SIZE];
    uint8_t history_index;
    uint8_t history_index_1m;
    uint8_t history_index_5m;
    uint8_t history_index_10m;
    int32_t cv_1m;
    int32_t cv_5m;
    int32_t cv_10m;
    int32_t cv_full;
    int32_t a_1m;
    int32_t a_5m;
    int32_t a_10m;
    int32_t a_full;
    uint32_t defect_count;
    uint32_t defect_history[6];
    uint32_t alarm_bits;
    int32_t cv_alarm_value;
    int32_t as_alarm_value;
    int32_t tp2_alarm_value;
    int32_t d_alarm_value;
    uint32_t calibration_status;
    int32_t calibration_progress;
    int32_t calibration_result;
    uint32_t dma_ioc_count;
    uint32_t dma_error_count;
    uint32_t dma_restart_count;
} Cpu0QualitySnapshot;

void cpu0_quality_snapshot_publish(const Cpu0QualitySnapshot *value);
int cpu0_quality_snapshot_read(Cpu0QualitySnapshot *out);

#endif
