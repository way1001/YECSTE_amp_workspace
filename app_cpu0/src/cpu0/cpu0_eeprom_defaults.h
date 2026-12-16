#ifndef CPU0_EEPROM_DEFAULTS_H
#define CPU0_EEPROM_DEFAULTS_H

#include <stdint.h>

/* Initial values for erased devices only. Never reset legacy data.
 * Indexed like targetVariables. Values are raw register words, not bytes.
 * See docs/2026-12-16-EEPROM出厂默认值.md for units and unresolved settings.
 */
static const uint16_t cpu0_factory_defaults[] = {
    [ 0] =    0U, /* 4096 StateQuantity */
    [ 1] =    0U, /* 4097 Reserve */
    [ 2] =  150U, /* 4098 RearDraft */
    [ 3] =  800U, /* 4099 TotalDraftMultiple */
    [ 4] = 1000U, /* 4100 DeadZoneLength */
    [ 5] =  100U, /* 4101 MagnificationRatio (ratio x100 assumed) */
    [ 6] =   20U, /* 4102 DValue (ratio x100 assumed) */
    [ 7] =    0U, /* 4103 SpeedRefType */
    [ 8] =  100U, /* 4104 ServoSpeedRatio */
    [ 9] =    0U, /* 4105 WorkingMode */
    [10] =  100U, /* 4106 CalibrationLength */
    [11] =   20U, /* 4107 SampleLength */
    [12] =  600U, /* 4108 RatedSpeed */
    [13] =  120U, /* 4109 CreepSpeed */
    [14] =   60U, /* 4110 InchingSpeed */
    [15] =    0U, /* 4111 ZeroVoltage */
    [16] = 1024U, /* 4112 T1Gear */
    [17] =  100U, /* 4113 T1ReductionRatio */
    [18] = 4000U, /* 4114 T1Diameter */
    [19] = 1024U, /* 4115 T2Gear */
    [20] =  100U, /* 4116 T2ReductionRatio */
    [21] = 3000U, /* 4117 T2Diameter */
    [22] = 1024U, /* 4118 T3Gear */
    [23] =  100U, /* 4119 T3ReductionRatio */
    [24] = 3000U, /* 4120 T3Diameter */
    [25] =  100U, /* 4121 MainServoReductionRatio */
    [26] = 4000U, /* 4122 MainServoDiameter */
    [27] =  100U, /* 4123 EvennessServoReductionRatio */
    [28] = 3000U, /* 4124 EvennessServoDiameter */
    [29] = 4000U, /* 4125 RatedSpeedCalibration */
    [30] = 1000U, /* 4126 StartCompCoeff */
    [31] = 1000U, /* 4127 StopCompCoeff */
    [32] = 4000U, /* 4128 TGCalibrationZero */
    [33] = 3000U, /* 4129 TGCalibrationCeiling */
    [34] = 6000U, /* 4130 TGCalibrationFloor */
    [35] = 2580U, /* 4131 PresetWeight (25.80 g/5m x 100) */
    [36] = 1000U, /* 4132 WeightAdjustmentCoefficient (legacy fallback) */
    [37] =    0U, /* 4133 FrontCalibration (uncalibrated) */
    [38] =  120U, /* 4134 BackRollerRatedSpeed (legacy fallback) */
    [39] =   96U, /* 4135 BackRollerHighSpeed (legacy fallback) */
    [40] =   48U, /* 4136 BackRollerMediumSpeed (legacy fallback) */
    [41] =   24U, /* 4137 BackRollerCreepSpeed (legacy fallback) */
    [42] =   12U, /* 4138 BackRollerInchingSpeed (legacy fallback) */
    [43] = 1000U, /* 4139 BackRollerRatedSpeedCal (legacy fallback) */
    [44] = 1000U, /* 4140 BackRollerHighSpeedCal (legacy fallback) */
    [45] = 1000U, /* 4141 BackRollerMediumSpeedCal (legacy fallback) */
    [46] = 1000U, /* 4142 BackRollerCreepSpeedCal (legacy fallback) */
    [47] = 1000U, /* 4143 BackRollerInchingSpeedCal (legacy fallback) */
    [48] =    0U, /* 4144 TGMonitorSwitch */
    [49] = 2000U, /* 4145 TGMinDistance */
    [50] = 6000U, /* 4146 TGMaxDistance */
    [51] =  100U, /* 4147 TGMinSpeed */
    [52] =    0U, /* 4148 TotalMonitorSwitch */
    [53] =    0U, /* 4149 ASMonitorSwitch */
    [54] =  500U, /* 4150 ASStopLimit (legacy fallback) */
    [55] =  100U, /* 4151 ASStopLength */
    [56] =    1U, /* 4152 CVMonitorSwitch (legacy fallback) */
    [57] =  800U, /* 4153 CVStopLimit (legacy fallback) */
    [58] =  100U, /* 4154 CVStopLength (legacy fallback) */
    [59] = 1500U, /* 4155 TP1CountLimit (legacy fallback) */
    [60] =    1U, /* 4156 TP2MonitorSwitch (legacy fallback) */
    [61] = 3500U, /* 4157 TP2StopLimit (legacy fallback) */
    [62] = 1000U, /* 4158 CVDisplayAdjustmentFactor */
    [63] =  100U, /* 4159 CVCalibrationReferenceValue */
    [64] = 1000U, /* 4160 FirstStageStartCompCoeff */
    [65] = 1000U, /* 4161 AutoDeadzoneBase */
    [66] =    5U, /* 4162 AutoDeadzoneStep */
    [67] =   30U, /* 4163 AutoDeadzoneRange */
    [68] = 1000U, /* 4164 InchingCompCoeff */
    [69] = 1000U, /* 4165 CreepCompCoeff */
    [70] =   54U, /* 4166 FrontTensFixedGear */
    [71] =   53U, /* 4167 FrontTensChangeGearA */
};

_Static_assert(sizeof(cpu0_factory_defaults) / sizeof(uint16_t) == 72U,
               "EEPROM factory table must cover registers 4096 through 4167");

#endif
