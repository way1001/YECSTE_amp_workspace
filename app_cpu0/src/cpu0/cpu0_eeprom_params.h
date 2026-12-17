#ifndef CPU0_EEPROM_PARAMS_H
#define CPU0_EEPROM_PARAMS_H

/* Enable for the entire CPU0 target only after reserving 0x1e00..0x1fff. */
#ifndef CPU0_EEPROM_JOURNAL
#define CPU0_EEPROM_JOURNAL 1
#endif

/* Factory use only. 1 replaces all 72 words and both slots on EVERY boot. */
#ifndef CPU0_EEPROM_FORCE_DEFAULTS
#define CPU0_EEPROM_FORCE_DEFAULTS 0
#endif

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
#endif
