#ifndef CPU1_FPU_IRQ_H
#define CPU1_FPU_IRQ_H

/* The Zynq GIC dispatcher calls these as ordinary callbacks on the SVC
 * stack. Keep r0 (driver instance) and 8-byte alignment across the BL.
 * Save before any C prologue: the interrupted code may have live values
 * even in caller-saved D registers. No RTOS calls or IRQ masking here.
 * A static handler referenced only by basic asm must be marked used. */
#define CPU1_FPU_IRQ_ENTRY(entry, handler)                               \
    static void __attribute__((naked, noinline))                         \
    entry(void *instance __attribute__((unused)))                        \
    {                                                                    \
        __asm__ volatile (                                               \
            "vmrs r1, fpscr\n"                                           \
            "push {r1, lr}\n"                                            \
            "vpush {d0-d15}\n"                                           \
            "vpush {d16-d31}\n"                                          \
            "bl " #handler "\n"                                          \
            "vpop {d16-d31}\n"                                           \
            "vpop {d0-d15}\n"                                            \
            "pop {r1, lr}\n"                                             \
            "vmsr fpscr, r1\n"                                           \
            "bx lr\n");                                                  \
    }

#endif
