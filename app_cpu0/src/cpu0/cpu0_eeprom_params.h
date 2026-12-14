#ifndef CPU0_EEPROM_PARAMS_H
#define CPU0_EEPROM_PARAMS_H

/* EEPROM address mapping for these mechanical parameters is pending. */
#define CPU0_FIXED_ROLLERS_TRATIO 0U
#define CPU0_FIXED_ROLLERS_DIAMETER 0U
#define CPU0_FIXED_CONVEX_CALIBRATION_ZERO 4000U
#define CPU0_FIXED_CONVEX_CALIBRATION_CEILING 3000U
#define CPU0_FIXED_CONVEX_CALIBRATION_FLOOR 5000U

int cpu0_eeprom_load(void);
typedef struct { unsigned short index, value; } Cpu0ParamWrite;
int cpu0_commit_calibration(Cpu0ParamWrite *fields, unsigned count);
/* Word indices in targetVariables, not EEPROM byte addresses. */
enum { PARAM_ZERO_VOLTAGE = 15, PARAM_TG_ZERO = 32,
       PARAM_TG_CEILING = 33, PARAM_TG_FLOOR = 34 };
int cpu0_write_params(unsigned first, const unsigned short *values, unsigned count);
static inline int cpu0_write_param(unsigned index, unsigned short value)
{
    return cpu0_write_params(index, &value, 1U);
}
void cpu0_publish_command(void);
extern unsigned short cpu0_rear_draft, cpu0_total_draft_multiple;
extern unsigned short cpu0_deadzone_length, cpu0_magnification_ratio;
extern unsigned short cpu0_state_quantity;
extern unsigned short cpu0_tg_calibration_zero;
extern unsigned short cpu0_tg_calibration_ceiling;
extern unsigned short cpu0_tg_calibration_floor;
#endif
