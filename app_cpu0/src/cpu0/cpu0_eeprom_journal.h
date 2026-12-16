#ifndef CPU0_EEPROM_JOURNAL_H
#define CPU0_EEPROM_JOURNAL_H

/* Private to cpu0_eeprom_params.c. Startup or param_mutex owns this workspace.
 * AT24C64D: two 8-page slots. Never interpret stored bytes as addresses. */
#include <stdint.h>
#include <string.h>
#ifndef J_PHASE
#define J_PHASE(phase) ((void)0)
#endif
#ifndef J_SKIP_PAGE
#define J_SKIP_PAGE() ((void)0)
#endif

enum { J_A = 0x1e00, J_B = 0x1f00, J_SLOT = 256, J_COMMIT = 192,
       J_DONE = 224, J_DATA = 32, J_LEN = 144, J_MAIN = 0x1000 };
_Static_assert(PAGE_SIZE == 32 && J_B + J_SLOT == 8192 &&
               J_DATA + J_LEN <= J_COMMIT, "AT24C64D layout");
static struct {
    uint8_t slots[2][J_SLOT], primary[J_LEN], target[J_LEN];
    /* Readback must never overwrite the last verified slot or primary. */
    uint8_t check[J_DATA + J_LEN];
    uint32_t cache_crc;
    int ready, fast_write;
    int latest, blocked;
    unsigned scanned;
} journal;

static uint32_t j_get(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}

static void j_put(uint8_t *p, uint32_t n)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = n >> (8*i);
}

static uint32_t j_crc(uint32_t crc, const uint8_t *p, unsigned n)
{
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8; ++i)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320U : 0U);
    }
    return ~crc;
}

static int j_read(unsigned addr, uint8_t *out, unsigned n)
{
    uint8_t check[PAGE_SIZE];
    while (n) {
        unsigned size = n > PAGE_SIZE ? PAGE_SIZE : n;
        if (EepromReadData(addr, out, size) != XST_SUCCESS ||
            EepromReadData(addr, check, size) != XST_SUCCESS ||
            memcmp(out, check, size)) return 0;
        addr += size;
        out += size;
        n -= size;
    }
    return 1;
}

static int j_write(unsigned addr, const uint8_t *src, unsigned n)
{
    uint8_t packet[2 + PAGE_SIZE] = {addr >> 8, (uint8_t)addr};
    if (!n || addr % PAGE_SIZE + n > PAGE_SIZE || addr + n > 8192) return 0;
    memcpy(packet + 2, src, n);
    if (journal.fast_write)
        return EepromWriteChanged(packet, n + 2) == XST_SUCCESS;
    return EepromWriteData(packet, n + 2) == XST_SUCCESS;
}

/* AT24C64D sequential READ crosses page boundaries. Compare both independent
 * reads with the expected bytes. Boot/recovery keeps its 32-byte reads. */
static int j_verify_image(unsigned addr, const uint8_t *expected, unsigned n)
{
    if (n > sizeof journal.check) return 0;
    if (!journal.fast_write)
        return j_read(addr, journal.check, n) && !memcmp(journal.check, expected, n);
    for (unsigned pass = 0; pass < 2; ++pass)
        if (EepromReadData(addr, journal.check, n) != XST_SUCCESS ||
            memcmp(journal.check, expected, n)) return 0;
    return 1;
}

static int j_pages(unsigned addr, const uint8_t *src, const uint8_t *prior, unsigned n)
{
    for (unsigned pos = 0; pos < n; pos += PAGE_SIZE) {
        unsigned len = n - pos > PAGE_SIZE ? PAGE_SIZE : n - pos;
        unsigned first = 0;
        if (journal.fast_write) {
            /* The inactive slot can be two versions behind. Compare against
             * that slot's own bytes, not the current primary or the request. */
            while (first < len && prior[pos+first] == src[pos+first]) ++first;
            if (first == len) {
                J_SKIP_PAGE();
                continue;
            }
            while (len > first && prior[pos+len-1] == src[pos+len-1]) --len;
        }
        if (!j_write(addr+pos+first, src+pos+first, len-first)) return 0;
    }
    return 1;
}

static int j_empty(const uint8_t *p, unsigned n)
{
    while (n--) if (*p++ != 0xff) return 0;
    return 1;
}

static uint32_t j_checksum(const uint8_t *r)
{
    return j_crc(j_crc(0, r, 28), r + J_DATA, J_LEN);
}

/* A committed image must pass the same erased-word and zero checks as boot. */
static int j_loadable(const uint8_t *p)
{
    for (unsigned i = 0; i < J_LEN; i += 2) {
        if (i != 2 && i != 138 && p[i] == 255 && p[i+1] == 255) return 0;
        if ((i == 4 || i == 6 || i == 24) && !(p[i] | p[i+1])) return 0;
    }
    return 1;
}

static void j_marker(uint8_t *dst, const uint8_t *r, unsigned at)
{
    memcpy(dst, at == J_COMMIT ? "CMIT" : "DONE", 4);
    memcpy(dst + 4, r + 8, 4);
    memcpy(dst + 8, r + 28, 4);
    j_put(dst + 12, j_crc(0, dst, 12));
}

/* Invalidate the old seal and stage the next body in the same page write.
 * j_write verifies the entire 16-byte result before we touch the record.
 * Only used when a separate finished slot still protects the original. */
static int j_prepare_marker(unsigned base, uint8_t *r, unsigned at)
{
    j_marker(r+at, r, at);
    r[at] = 0;
    return j_write(base+at, r+at, 16);
}

static int j_seal(unsigned base, const uint8_t *r, unsigned at)
{
    uint8_t tag[16], check[16];
    j_marker(tag, r, at);
    /* First transaction and old PENDING records can lack the staged body.
     * At boot, r is the double-read physical slot, not a live parameter. */
    if (r[at] != 0 || memcmp(r+at+1, tag+1, 15)) {
        if (!j_write(base + at + 1, tag + 1, 15)) return 0;
    }
    return j_write(base + at, tag, 1) &&
           j_read(base + at, check, 16) && !memcmp(tag, check, 16);
}

enum { J_BAD = -1, J_EMPTY, J_PREPARING, J_PENDING, J_FINISHED };

static int j_inspect(const uint8_t *r)
{
    uint8_t tag[16];
    if (j_empty(r, J_SLOT)) return J_EMPTY;
    if (!j_empty(r + 176, 16) || !j_empty(r + 208, 16) ||
        !j_empty(r + 240, 16)) return J_BAD;
    if (!r[J_COMMIT]) {
        if (r[J_DONE] != 0 && r[J_DONE] != 255 && r[J_DONE] != 'D') return J_BAD;
        return J_PREPARING;
    }
    if (memcmp(r, "EPJ1", 4) || j_get(r+4) != 0x00010001U ||
        r[12] != J_LEN || r[13] || !r[14] || r[14] > 5 || r[15] ||
        j_checksum(r) != j_get(r+28) || !j_loadable(r+J_DATA)) return J_BAD;
    j_marker(tag, r, J_COMMIT);
    if (memcmp(tag, r+J_COMMIT, 16)) return J_BAD;
    if (!r[J_DONE]) return J_PENDING;
    j_marker(tag, r, J_DONE);
    return memcmp(tag, r+J_DONE, 16) ? J_BAD : J_FINISHED;
}

/* Both boot replay and runtime apply require a verified commit marker. */
static int j_apply(int i)
{
    const uint8_t *r = journal.slots[i];
    J_PHASE(EE_PRIMARY);
    if (!j_pages(J_MAIN, r+J_DATA, journal.primary, J_LEN)) return 0;
    J_PHASE(EE_PRIMARY_VERIFY);
    if (!j_verify_image(J_MAIN, r+J_DATA, J_LEN)) return 0;
    J_PHASE(EE_DONE);
    return j_seal(i ? J_B : J_A, r, J_DONE);
}

/* Only startup scans both slots. Retain pre-replay markers for the boot log. */
static int j_boot_scan(void)
{
    int state[2];
    journal.ready = 0;
    journal.fast_write = 0;
    journal.blocked = 1;
    journal.latest = -1;
    journal.scanned = 0;
    if (!j_read(J_MAIN, journal.primary, J_LEN)) return 0;
    for (int i = 0; i < 2; ++i) {
        uint8_t *r = journal.slots[i];
        if (!j_read(i ? J_B : J_A, r, J_SLOT)) return 0;
        journal.scanned |= 1U << i;
        state[i] = j_inspect(r);
        if (state[i] == J_BAD) return 0;
        if (state[i] >= J_PENDING) journal.latest = i;
    }
    if (journal.latest < 0) {
        /* A first save can only prepare A. Reject an unexplained second slot. */
        const uint8_t *a = journal.slots[0];
        if (state[1] != J_EMPTY || a[J_DONE] == 'D') return 0;
        if (state[0] == J_PREPARING && !j_empty(a+J_COMMIT+1, 15) &&
            (j_checksum(a) != j_get(a+28) ||
             j_get(a+16) != j_crc(0, journal.primary, J_LEN))) return 0;
        return 1;
    }
    if (state[0] >= J_PENDING && state[1] >= J_PENDING) {
        uint32_t diff = j_get(journal.slots[0]+8) - j_get(journal.slots[1]+8);
        if (diff != 1 && diff != UINT32_MAX) return 0;
        journal.latest = diff == 1 ? 0 : 1;
        if (state[1-journal.latest] != J_FINISHED) return 0;
    }
    int i = journal.latest;
    const uint8_t *r = journal.slots[i];
    if (state[i] == J_FINISHED)
        return !memcmp(r+J_DATA, journal.primary, J_LEN);
    if (!j_apply(i)) return 0;
    memcpy(journal.primary, journal.check, J_LEN);
    return 1;
}

/* Bind slot selection as well as the image, even if two slots have identical data. */
static uint32_t j_cache_checksum(void)
{
    return j_crc((uint32_t)journal.latest, journal.primary, J_LEN);
}

/* Seed from boot_load_image AFTER possible provisioning. Never seed from
 * live variables: calibration inhibits and legacy fixups are RAM-only. */
static int j_cache_boot(const uint8_t *image)
{
    if (journal.scanned != 3U || !j_loadable(image)) return 0;
    if (journal.latest >= 0) {
        uint8_t *r = journal.slots[journal.latest];
        if (memcmp(image, r+J_DATA, J_LEN)) return 0;
        j_marker(r+J_DONE, r, J_DONE);
    }
    memcpy(journal.primary, image, J_LEN);
    journal.cache_crc = j_cache_checksum();
    journal.ready = 1;
    journal.blocked = 0;
    return 1;
}

static int j_begin(void)
{
    if (!journal.ready || journal.blocked) return 0;
    journal.blocked = 1;
    if (journal.latest < -1 || journal.latest > 1 ||
        j_cache_checksum() != journal.cache_crc) return 0;
    if (journal.latest >= 0) {
        const uint8_t *r = journal.slots[journal.latest];
        if (j_inspect(r) != J_FINISHED ||
            memcmp(r+J_DATA, journal.primary, J_LEN)) return 0;
    }
    J_PHASE(EE_PREP);
    memcpy(journal.target, journal.primary, J_LEN);
    return 1;
}

static int j_commit(unsigned kind)
{
    if (memcmp(journal.primary, journal.target, J_LEN)) {
        int last = journal.latest;
        int i = last == 0 ? 1 : 0;
        unsigned base = i ? J_B : J_A;
        uint32_t seq = last < 0 ? 1 : j_get(journal.slots[last]+8) + 1U;
        uint8_t *r = journal.slots[i], zero = 0;
        int prior_state = j_inspect(r);
        if (prior_state == J_BAD || prior_state == J_PENDING) return 0;
        /* PREPARING can contain a torn image. Use the original device
         * compare path until the slot has been completely rewritten. */
        journal.fast_write = prior_state == J_FINISHED || prior_state == J_EMPTY;
        memcpy(journal.check, r, J_DATA+J_LEN);
        /* Build only in RAM. No slot data may be written until both old
         * markers have been invalidated and read back successfully. */
        memset(r, 0, J_DATA);
        memcpy(r, "EPJ1", 4);
        j_put(r+4, 0x00010001U);
        j_put(r+8, seq);
        r[12] = J_LEN;
        r[14] = kind;
        j_put(r+16, j_crc(0, journal.primary, J_LEN));
        memcpy(r+J_DATA, journal.target, J_LEN);
        j_put(r+28, j_checksum(r));
        J_PHASE(EE_INVALIDATE);
        if (last >= 0) {
            if (!j_prepare_marker(base, r, J_COMMIT) ||
                !j_prepare_marker(base, r, J_DONE)) return 0;
        } else {
            /* With no peer, boot uses the previous-image CRC to distinguish
             * a damaged first commit. Keep its body erased until slot verify. */
            if (!j_write(base+J_COMMIT, &zero, 1) ||
                !j_write(base+J_DONE, &zero, 1)) return 0;
            r[J_COMMIT] = r[J_DONE] = 0;
            if (!j_empty(r+J_COMMIT+1, 15)) {
                memset(r+J_COMMIT+1, 255, 15);
                if (!j_write(base+J_COMMIT+1, r+J_COMMIT+1, 15)) return 0;
            }
        }
        J_PHASE(EE_SLOT);
        uint8_t *check = journal.check;
        if (!j_pages(base, r, check, J_DATA+J_LEN)) return 0;
        J_PHASE(EE_SLOT_VERIFY);
        if (!j_verify_image(base, r, J_DATA+J_LEN) ||
            j_checksum(check) != j_get(check+28)) return 0;
        J_PHASE(EE_COMMIT);
        if (!j_seal(base, r, J_COMMIT)) return 0;
        J_PHASE(EE_RECORD_CHECK);
        j_marker(r+J_COMMIT, r, J_COMMIT);
        r[J_DONE] = 0;
        if (j_inspect(r) != J_PENDING || memcmp(r+J_DATA, journal.target, J_LEN) ||
            !j_apply(i)) return 0;
        /* Publish only after primary readback and the final seal both pass. */
        j_marker(r+J_DONE, r, J_DONE);
        memcpy(journal.primary, check, J_LEN);
        journal.latest = i;
        journal.cache_crc = j_cache_checksum();
        journal.fast_write = 0;
    }
    journal.blocked = 0;
    return 1;
}
#endif
