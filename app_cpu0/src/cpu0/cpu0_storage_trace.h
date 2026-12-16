#ifndef CPU0_STORAGE_TRACE_H
#define CPU0_STORAGE_TRACE_H

#include <stdint.h>
/* Set to 1 for board validation. Keep errors enabled in normal builds. */
#ifndef CPU0_STORAGE_VERBOSE
#define CPU0_STORAGE_VERBOSE 0
#endif
#ifndef CPU0_EEPROM_LOG
#define CPU0_EEPROM_LOG 1
#endif
#ifndef CPU0_EEPROM_TIMING
#define CPU0_EEPROM_TIMING CPU0_STORAGE_VERBOSE
#endif
#if CPU0_EEPROM_LOG && CPU0_EEPROM_TIMING
enum { EE_CACHE, EE_PREP, EE_INVALIDATE, EE_SLOT, EE_SLOT_VERIFY, EE_COMMIT,
       EE_RECORD_CHECK, EE_PRIMARY, EE_PRIMARY_VERIFY, EE_DONE, EE_PHASE_COUNT };
typedef struct {
    uint16_t reads, writes, skipped, retries;
} Cpu0EepromIo;
/* Accessed by the serialized parameter writer only. IP traffic is excluded. */
extern Cpu0EepromIo cpu0_param_io;
#endif
#ifndef CPU0_MODBUS_TIMING
#define CPU0_MODBUS_TIMING 1
#endif
#ifndef CPU0_MB_SLOW_MS
#define CPU0_MB_SLOW_MS (CPU0_STORAGE_VERBOSE ? 100U : 250U)
#endif
#ifndef CPU0_MB_STARTUP_TRACE
#define CPU0_MB_STARTUP_TRACE CPU0_STORAGE_VERBOSE
#endif
#if CPU0_MB_STARTUP_TRACE
void cpu0_mb_startup_report(void);
#endif

/* Producers run in CPU0 task context only. No UART or blocking operations. */
typedef struct {
    const char *status;
    uint32_t ms, wait_ms, seq, crc;
    uint16_t index, count, before, after;
    uint8_t fc, slot;
#if CPU0_EEPROM_LOG && CPU0_EEPROM_TIMING
    uint32_t phase_ms[EE_PHASE_COUNT];
    Cpu0EepromIo io;
    uint8_t phase_count;
#endif
} Cpu0Trace;

#if CPU0_EEPROM_LOG || CPU0_MODBUS_TIMING
void cpu0_trace_push(const Cpu0Trace *event);
void cpu0_trace_drain(void);
#else
static inline void cpu0_trace_drain(void) {}
#endif
#endif
