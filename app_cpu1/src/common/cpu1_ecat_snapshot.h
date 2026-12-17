#ifndef CPU1_ECAT_SNAPSHOT_H
#define CPU1_ECAT_SNAPSHOT_H
#include <stdint.h>
#include "amp_shared.h"

#define CPU1_SNAPSHOT_VERSION 9U
#define CPU1_AUTO_DZ_MAX_MM 2000U
#define CPU1_SNAPSHOT_MAGIC 0x43503153U
#define CPU1_COMMAND_BASE (AMP_SHARED_BASE + 0x80U)
#define CPU1_STATUS_BASE  (AMP_SHARED_BASE + 0x180U)
#define CPU1_COMMAND_GUARD_BASE (AMP_SHARED_BASE + 0x140U)
#define CPU1_STATUS_GUARD_BASE  (AMP_SHARED_BASE + 0x144U)

typedef struct {
    uint32_t version;
    uint32_t sequence;
    uint32_t speed_cal_request;
    uint32_t speed_cal_options;
    uint32_t deadzone_mm;
    uint32_t magnification_permille;
    uint32_t t1_diameter;
    uint32_t back_roller_rated_speed;
    uint32_t back_roller_creep_speed;
    uint32_t back_roller_inching_speed;
    uint32_t back_roller_rated_speed_cal;
    uint32_t back_roller_creep_speed_cal;
    uint32_t back_roller_inching_speed_cal;
    uint32_t rear_draft;
    uint32_t total_draft_multiple;
    uint32_t state_quantity;
    uint32_t rollers_tratio;
    uint32_t rollers_diameter;
    uint32_t inching_speed;
    uint32_t convex_calibration_zero;
    uint32_t convex_calibration_ceiling;
    uint32_t convex_calibration_floor;
    uint32_t tg_calibration_zero;
    uint32_t tg_calibration_ceiling;
    uint32_t tg_calibration_floor;
    uint32_t t2_diameter;
    uint32_t weight_adjustment_coefficient;
    uint32_t rated_speed_calibration;
    uint32_t creep_speed_calibration;
    uint32_t inching_speed_calibration;
    uint32_t rated_speed;
    uint32_t creep_speed;
    uint32_t front_tens_fixed_gear;
    uint32_t front_tens_change_gear_a;
    uint32_t trial_deadzone_mm;
    uint32_t start_comp_coeff;
    uint32_t stop_comp_coeff;
    uint32_t first_stage_start_comp_coeff;
    uint32_t inching_comp_coeff;
    uint32_t creep_comp_coeff;
    uint32_t tg_min_speed;
    uint32_t d_value;
    uint32_t quality_alarm_bits;

} Cpu1ControlCommand;

typedef struct {
    uint32_t version;
    uint32_t sequence;
    uint32_t ecat_state;
    uint32_t alarm_bits;
    uint32_t speed_milli;
    uint32_t output_thickness_um;
    uint32_t ecat_cycles;
    uint32_t ecat_max_us;
    uint32_t primary_speed_milli;
    uint32_t secondary_speed_milli;
    uint32_t thickness_raw;
    uint32_t position_mm;
    uint32_t sample_sequence;
    uint32_t pdo_valid;
    uint32_t calibration_position_mm;
    uint32_t calibration_sample_sequence;
    int32_t d_alarm_value;
    uint32_t speed_cal_request;
    uint32_t speed_cal_status;
    int32_t speed_cal_length_mm;
    int32_t speed_cal_progress;
    int32_t speed_cal_result;
    int32_t speed_cal_speed;
    int32_t speed_cal_voltage;
    uint32_t active_deadzone_mm;
    uint32_t fifo_deadzone_passed;
    int32_t realtime_d_value;
    uint32_t realtime_draft_ratio;
    uint32_t tg_measured_um;
    float ecat_compensated_thickness_um;
    uint32_t applied_state_quantity;
} Cpu1ControlStatus;

_Static_assert(sizeof(Cpu1ControlCommand) == 172, "command ABI");
_Static_assert(CPU1_COMMAND_BASE + sizeof(Cpu1ControlCommand) <= CPU1_COMMAND_GUARD_BASE,
               "command fits before guard");
_Static_assert(sizeof(Cpu1ControlStatus) == 124, "status ABI");

typedef struct {
    volatile uint32_t command_guard;
    Cpu1ControlCommand command;
    volatile uint32_t status_guard;
    Cpu1ControlStatus status;
} Cpu1EcatSnapshot;

_Static_assert(sizeof(Cpu1EcatSnapshot) == 304, "snapshot ABI");

/* CPU1 writes under the existing status guard. Keep the control ABI unchanged. */
#define CPU1_AL_HISTORY 8U
#define CPU1_AL_BASE (AMP_SHARED_BASE + 0x200U)
typedef struct {
    uint32_t session, count, events[CPU1_AL_HISTORY];
} Cpu1AlHistory;
_Static_assert(CPU1_STATUS_BASE + sizeof(Cpu1ControlStatus) <= CPU1_AL_BASE &&
               CPU1_AL_BASE + sizeof(Cpu1AlHistory) <= AMP_SHARED_BASE + 0x300U,
               "AL history overlaps AMP data");
static inline volatile Cpu1AlHistory *cpu1_al_history(void)
{
    return (volatile Cpu1AlHistory *)(uintptr_t)CPU1_AL_BASE;
}

static inline void cpu1_snapshot_write_begin(volatile uint32_t *guard, uint32_t sequence)
{
    *guard = (sequence << 1U) | 1U;
    amp_barrier();
}

static inline void cpu1_snapshot_write_end(volatile uint32_t *guard, uint32_t sequence)
{
    amp_barrier();
    *guard = sequence << 1U;
}

static inline int cpu1_snapshot_guard_valid(uint32_t before, uint32_t after)
{
    return before == after && (after & 1U) == 0U;
}

static inline volatile Cpu1ControlCommand *cpu1_command_snapshot(void)
{
    return (volatile Cpu1ControlCommand *)(uintptr_t)CPU1_COMMAND_BASE;
}

static inline volatile uint32_t *cpu1_command_guard(void)
{
    return (volatile uint32_t *)(uintptr_t)CPU1_COMMAND_GUARD_BASE;
}

static inline volatile Cpu1ControlStatus *cpu1_status_snapshot(void)
{
    return (volatile Cpu1ControlStatus *)(uintptr_t)CPU1_STATUS_BASE;
}

static inline volatile uint32_t *cpu1_status_guard(void)
{
    return (volatile uint32_t *)(uintptr_t)CPU1_STATUS_GUARD_BASE;
}

/* Copy the command without waiting. A torn or in-progress snapshot is rejected. */
static inline int cpu1_command_snapshot_read(Cpu1ControlCommand *out)
{
    volatile Cpu1ControlCommand *command = cpu1_command_snapshot();
    volatile uint32_t *guard = cpu1_command_guard();
    uint32_t before = *guard;
    if (out == 0 || (before & 1U) != 0U) return 0;
    amp_barrier();
    for (unsigned i = 0U; i < sizeof(*out) / sizeof(uint32_t); ++i)
        ((uint32_t *)out)[i] = ((volatile uint32_t *)command)[i];
    amp_barrier();
    return cpu1_snapshot_guard_valid(before, *guard) &&
           out->version == CPU1_SNAPSHOT_VERSION &&
           (out->sequence & 1U) == 0U;
}
#endif


