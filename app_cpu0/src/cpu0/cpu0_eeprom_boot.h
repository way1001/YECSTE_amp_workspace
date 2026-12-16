#ifndef CPU0_EEPROM_BOOT_H
#define CPU0_EEPROM_BOOT_H

#include <string.h>
#include "cpu0_eeprom_defaults.h"

/* CPU0 startup only, before any parameter writer or command publisher exists.
 * EepromWriteData takes a two-byte big-endian address followed by data. */
enum { BOOT_FLAG_ADDR = 2, BOOT_EMPTY = 0xff, BOOT_PENDING = 0xf5,
       BOOT_READY = 0xf4, BOOT_BASE = 0x1000, BOOT_BYTES = 144 };
_Static_assert(PAGE_SIZE == 32 && sizeof(cpu0_factory_defaults) == BOOT_BYTES,
               "Unexpected EEPROM layout");

static int boot_read(uint8_t *flag, uint8_t *image)
{
    uint8_t pair[2];
    if (EepromReadData(BOOT_FLAG_ADDR, pair, 2) != XST_SUCCESS) return 0;
    *flag = pair[0];
    for (unsigned pos = 0; pos < BOOT_BYTES; pos += PAGE_SIZE) {
        unsigned n = BOOT_BYTES - pos;
        if (n > PAGE_SIZE) n = PAGE_SIZE;
        if (EepromReadData(BOOT_BASE + pos, image + pos, n) != XST_SUCCESS)
            return 0;
    }
    return 1;
}

static int boot_mark(uint8_t flag)
{
    uint8_t packet[] = {0, BOOT_FLAG_ADDR, flag};
    return EepromWriteData(packet, sizeof(packet)) == XST_SUCCESS;
}

static uint8_t boot_default_byte(unsigned pos)
{
    return (uint8_t)(cpu0_factory_defaults[pos / 2] >> (8 * (pos % 2)));
}

static uint8_t boot_initial_flag, boot_provisioned;
static const char *boot_load_image(uint8_t *image)
{
    uint8_t flag, check, second[BOOT_BYTES];
    boot_provisioned = 0;
    if (!boot_read(&flag, image) || !boot_read(&check, second))
        return "read failed";
    if (flag != check || memcmp(image, second, BOOT_BYTES))
        return "unstable reads";
    boot_initial_flag = flag;

    unsigned prefix = 0;
    while (prefix < BOOT_BYTES && image[prefix] == boot_default_byte(prefix))
        ++prefix;
    unsigned end = prefix;
    while (end < BOOT_BYTES && image[end] == 0xff) ++end;
    int blank = prefix == 0 && end == BOOT_BYTES;
    if (flag == BOOT_PENDING || (flag == BOOT_EMPTY && blank)) {
        if (end != BOOT_BYTES) return "partial image differs from defaults";
        if (flag == BOOT_EMPTY && !boot_mark(BOOT_PENDING))
            return "cannot mark pending";
        for (unsigned pos = 0; pos < BOOT_BYTES; pos += PAGE_SIZE) {
            unsigned n = BOOT_BYTES - pos;
            if (n > PAGE_SIZE) n = PAGE_SIZE;
            if (pos + n <= prefix) continue;
            unsigned address = BOOT_BASE + pos;
            uint8_t packet[2 + PAGE_SIZE] = {address >> 8, (uint8_t)address};
            for (unsigned i = 0; i < n; ++i)
                packet[2 + i] = boot_default_byte(pos + i);
            if (EepromWriteData(packet, n + 2) != XST_SUCCESS)
                return "default write failed";
        }
        if (!boot_read(&check, image) || check != BOOT_PENDING)
            return "pending readback failed";
        for (unsigned i = 0; i < BOOT_BYTES; ++i)
            if (image[i] != boot_default_byte(i)) return "default mismatch";
        if (!boot_mark(BOOT_READY) || !boot_read(&check, second) ||
            check != BOOT_READY || memcmp(image, second, BOOT_BYTES))
            return "commit verification failed";
        boot_provisioned = 1;
        return NULL;
    }

    /* Older AMP firmware may have populated all words without setting F4. */
    if (flag != BOOT_READY && flag != BOOT_EMPTY) return "unknown flag";
    for (unsigned i = 0; i < BOOT_BYTES; i += 2) {
        if (image[i] == 0xff && image[i + 1] == 0xff) {
            if (i == 2 || i == 2 * 69) continue; /* reserved, legacy creep */
            return "erased parameter";
        }
    }
    if (!(image[4] | image[5]) || !(image[6] | image[7]) ||
        !(image[24] | image[25])) return "zero draft or rated speed";
    return NULL;
}
#endif
