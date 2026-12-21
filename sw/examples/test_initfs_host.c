/* test_initfs_host.c — Host unit tests for initfs_core.h invariants */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "initfs_core.h"

typedef struct {
    const char    *name;
    const uint8_t *data;
    uint32_t       size;
    uint32_t       flags;
} spec_file_t;

static uint32_t build_image(uint8_t *buf, uint32_t cap,
                            const spec_file_t *files, uint32_t count) {
    memset(buf, 0, cap);
    uint32_t data_off = INITFS_SUPER_BYTES + count * INITFS_ENTRY_BYTES;
    assert((data_off & 3u) == 0u);

    uint32_t cur = data_off;
    for (uint32_t i = 0; i < count; i++) {
        uint8_t *ep = buf + INITFS_SUPER_BYTES + i * INITFS_ENTRY_BYTES;
        size_t nlen = strlen(files[i].name);
        assert(nlen < INITFS_NAME_MAX);
        memcpy(ep, files[i].name, nlen);
        memcpy(buf + cur, files[i].data, files[i].size);

        initfs_wr_u32(ep + 16u, cur);
        initfs_wr_u32(ep + 20u, files[i].size);
        initfs_wr_u32(ep + 24u, initfs_fnv1a(files[i].data, files[i].size));
        initfs_wr_u32(ep + 28u, files[i].flags);

        uint32_t padded = (files[i].size + 3u) & ~3u;
        cur += padded;
    }

    initfs_wr_u32(buf + 0u,  INITFS_MAGIC);
    initfs_wr_u32(buf + 4u,  INITFS_VERSION);
    initfs_wr_u32(buf + 8u,  count);
    initfs_wr_u32(buf + 12u, data_off);
    initfs_wr_u32(buf + 16u, cur);
    initfs_wr_u32(buf + 20u, initfs_header_crc(buf, count));
    assert(cur <= cap);
    return cur;
}

static void reseal_header(uint8_t *buf) {
    uint32_t count = initfs_rd_u32(buf + 8u);
    initfs_wr_u32(buf + 20u, initfs_header_crc(buf, count));
}

static void test_valid_and_lookup(void) {
    static const uint8_t d0[] = { 0x13, 0x00, 0x00, 0x00, 0x73, 0x00, 0x00, 0x00 };
    static const uint8_t d1[] = "nand2ai!";
    spec_file_t files[2] = {
        { "hello",  d0, (uint32_t)sizeof(d0), INITFS_FLAG_EXEC },
        { "banner", d1, 8u,                   INITFS_FLAG_DATA },
    };
    uint8_t img[512];
    uint32_t sz = build_image(img, sizeof(img), files, 2u);

    assert(initfs_validate(img, sz) == INITFS_OK);

    initfs_file_t f;
    assert(initfs_find(img, sz, "hello", &f) == INITFS_OK);
    assert(f.size == sizeof(d0));
    assert(f.flags == INITFS_FLAG_EXEC);
    assert(memcmp(f.data, d0, sizeof(d0)) == 0);

    assert(initfs_find(img, sz, "banner", &f) == INITFS_OK);
    assert(f.size == 8u);
    assert(f.flags == INITFS_FLAG_DATA);
    assert(memcmp(f.data, d1, 8u) == 0);

    assert(initfs_find(img, sz, "missing", &f) == INITFS_ERR_NOT_FOUND);
}

static void test_null_and_short_image(void) {
    uint8_t img[8] = { 0 };
    initfs_file_t f;
    assert(initfs_validate(NULL, 64u) == INITFS_ERR_NULL);
    assert(initfs_validate(img, 8u) == INITFS_ERR_BOUNDS);
    assert(initfs_find(NULL, 64u, "a", &f) == INITFS_ERR_NULL);
}

static void test_bad_magic_and_version(void) {
    uint8_t img[256];
    uint32_t sz = build_image(img, sizeof(img), NULL, 0u);
    img[0] ^= 0xFFu;
    assert(initfs_validate(img, sz) == INITFS_ERR_MAGIC);
    img[0] ^= 0xFFu;

    initfs_wr_u32(img + 4u, 2u);
    reseal_header(img);
    assert(initfs_validate(img, sz) == INITFS_ERR_VERSION);
}

static void test_too_many_entries(void) {
    uint8_t img[256];
    uint32_t sz = build_image(img, sizeof(img), NULL, 0u);
    initfs_wr_u32(img + 8u, INITFS_MAX_ENTRIES + 1u);
    assert(initfs_validate(img, sz) == INITFS_ERR_TOO_MANY);
}

static void test_alignment_error(void) {
    static const uint8_t d0[] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    spec_file_t files[1] = { { "app", d0, 4u, INITFS_FLAG_EXEC } };
    uint8_t img[256];
    uint32_t sz = build_image(img, sizeof(img), files, 1u);

    uint8_t *ep = img + INITFS_SUPER_BYTES;
    initfs_wr_u32(ep + 16u, initfs_rd_u32(ep + 16u) + 2u);
    reseal_header(img);
    assert(initfs_validate(img, sz) == INITFS_ERR_ALIGN);
}

static void test_bounds_overflow_rejected(void) {
    static const uint8_t d0[] = { 1, 2, 3, 4 };
    spec_file_t files[1] = { { "app", d0, 4u, INITFS_FLAG_EXEC } };
    uint8_t img[256];
    uint32_t sz = build_image(img, sizeof(img), files, 1u);

    uint8_t *ep = img + INITFS_SUPER_BYTES;
    initfs_wr_u32(ep + 20u, 0xFFFFFFF0u); /* huge size to test wrap */
    reseal_header(img);
    assert(initfs_validate(img, sz) == INITFS_ERR_BOUNDS);
}

static void test_overlap_rejected(void) {
    static const uint8_t d0[] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    static const uint8_t d1[] = { 9, 8, 7, 6 };
    spec_file_t files[2] = {
        { "a", d0, 8u, INITFS_FLAG_EXEC },
        { "b", d1, 4u, INITFS_FLAG_EXEC },
    };
    uint8_t img[256];
    uint32_t sz = build_image(img, sizeof(img), files, 2u);

    uint8_t *ep0 = img + INITFS_SUPER_BYTES;
    uint8_t *ep1 = ep0 + INITFS_ENTRY_BYTES;
    uint32_t off0 = initfs_rd_u32(ep0 + 16u);
    initfs_wr_u32(ep1 + 16u, off0 + 4u); /* overlaps second half of "a" */
    reseal_header(img);
    assert(initfs_validate(img, sz) == INITFS_ERR_OVERLAP);
}

static void test_crc_mismatch_header_and_payload(void) {
    static const uint8_t d0[] = { 0xAA, 0xBB, 0xCC, 0xDD };
    spec_file_t files[1] = { { "tetris", d0, 4u, INITFS_FLAG_EXEC } };
    uint8_t img[256];
    uint32_t sz = build_image(img, sizeof(img), files, 1u);

    uint32_t off0 = initfs_rd_u32(img + INITFS_SUPER_BYTES + 16u);
    img[off0] ^= 0x01u; /* flip 1 bit in payload */
    assert(initfs_validate(img, sz) == INITFS_ERR_CRC);
    img[off0] ^= 0x01u;

    img[INITFS_SUPER_BYTES] ^= 0x01u; /* flip 1 bit in header table */
    assert(initfs_validate(img, sz) == INITFS_ERR_CRC);
}

static void test_duplicate_name_rejected(void) {
    static const uint8_t d0[] = { 1, 2, 3, 4 };
    static const uint8_t d1[] = { 5, 6, 7, 8 };
    spec_file_t files[2] = {
        { "dup", d0, 4u, INITFS_FLAG_EXEC },
        { "dup", d1, 4u, INITFS_FLAG_EXEC },
    };
    uint8_t img[256];
    uint32_t sz = build_image(img, sizeof(img), files, 2u);
    assert(initfs_validate(img, sz) == INITFS_ERR_NAME);
}

int main(void) {
    test_valid_and_lookup();
    test_null_and_short_image();
    test_bad_magic_and_version();
    test_too_many_entries();
    test_alignment_error();
    test_bounds_overflow_rejected();
    test_overlap_rejected();
    test_crc_mismatch_header_and_payload();
    test_duplicate_name_rejected();
    printf("ALL 9 INITFS HOST TESTS PASSED\n");
    return 0;
}
