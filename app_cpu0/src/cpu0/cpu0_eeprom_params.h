#ifndef CPU0_EEPROM_PARAMS_H
#define CPU0_EEPROM_PARAMS_H

/* EEPROM address mapping for these mechanical parameters is pending. */
#define CPU0_FIXED_ROLLERS_TRATIO 0U
#define CPU0_FIXED_ROLLERS_DIAMETER 0U
#define CPU0_FIXED_CONVEX_CALIBRATION_ZERO 4000U
#define CPU0_FIXED_CONVEX_CALIBRATION_CEILING 3000U
#define CPU0_FIXED_CONVEX_CALIBRATION_FLOOR 5000U

int cpu0_eeprom_load(void);
void cpu0_publish_command(void);
extern unsigned short cpu0_rear_draft, cpu0_total_draft_multiple;
extern unsigned short cpu0_deadzone_length, cpu0_magnification_ratio;
extern unsigned short cpu0_state_quantity;
extern unsigned short cpu0_tg_calibration_zero;
extern unsigned short cpu0_tg_calibration_ceiling;
extern unsigned short cpu0_tg_calibration_floor;
#endif
