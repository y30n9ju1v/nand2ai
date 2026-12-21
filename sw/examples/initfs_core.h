/* initfs_core.h — Pure C99 freestanding read-only RAMDisk ("N2FS") */
#ifndef INITFS_CORE_H
#define INITFS_CORE_H

#include <stddef.h>
#include <stdint.h>

#define INITFS_MAGIC        0x5346324Eu /* little-endian "N2FS" */
#define INITFS_VERSION      1u
#define INITFS_MAX_ENTRIES  16u
#define INITFS_NAME_MAX     16u
#define INITFS_SUPER_BYTES  24u
#define INITFS_ENTRY_BYTES  32u

#define INITFS_FLAG_EXEC    0x00000001u
#define INITFS_FLAG_DATA    0x00000002u

#define INITFS_OK             0
#define INITFS_ERR_NULL      -1
#define INITFS_ERR_MAGIC     -2
#define INITFS_ERR_VERSION   -3
#define INITFS_ERR_BOUNDS    -4
#define INITFS_ERR_ALIGN     -5
#define INITFS_ERR_OVERLAP   -6
#define INITFS_ERR_CRC       -7
#define INITFS_ERR_NAME      -8
#define INITFS_ERR_NOT_FOUND -9
#define INITFS_ERR_TOO_MANY  -10

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t entry_count;
    uint32_t data_offset;
    uint32_t total_size;
    uint32_t header_crc;
} initfs_super_t;

typedef struct {
    char     name[INITFS_NAME_MAX];
    uint32_t offset;
    uint32_t size;
    uint32_t crc32;
    uint32_t flags;
} initfs_entry_t;

typedef struct {
    const uint8_t *data;
    uint32_t       size;
    uint32_t       flags;
    uint32_t       crc32;
} initfs_file_t;

static inline uint32_t initfs_rd_u32(const uint8_t *p) {
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void initfs_wr_u32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline uint32_t initfs_fnv1a(const uint8_t *buf, uint32_t len) {
    uint32_t h = 0x811C9DC5u;
    for (uint32_t i = 0; i < len; i++) {
        h ^= (uint32_t)buf[i];
        h *= 0x01000193u;
    }
    return h;
}

static inline uint32_t initfs_header_crc(const uint8_t *img,
                                         uint32_t entry_count) {
    uint32_t h = 0x811C9DC5u;
    for (uint32_t i = 0; i < 20u; i++) {
        h ^= (uint32_t)img[i];
        h *= 0x01000193u;
    }
    uint32_t tbl = entry_count * INITFS_ENTRY_BYTES;
    for (uint32_t i = 0; i < tbl; i++) {
        h ^= (uint32_t)img[INITFS_SUPER_BYTES + i];
        h *= 0x01000193u;
    }
    return h;
}

static inline void initfs_read_super(const uint8_t *img, initfs_super_t *s) {
    s->magic       = initfs_rd_u32(img + 0u);
    s->version     = initfs_rd_u32(img + 4u);
    s->entry_count = initfs_rd_u32(img + 8u);
    s->data_offset = initfs_rd_u32(img + 12u);
    s->total_size  = initfs_rd_u32(img + 16u);
    s->header_crc  = initfs_rd_u32(img + 20u);
}

static inline void initfs_read_entry(const uint8_t *img, uint32_t idx,
                                     initfs_entry_t *e) {
    const uint8_t *p = img + INITFS_SUPER_BYTES + idx * INITFS_ENTRY_BYTES;
    for (uint32_t i = 0; i < INITFS_NAME_MAX; i++) {
        e->name[i] = (char)p[i];
    }
    e->offset = initfs_rd_u32(p + 16u);
    e->size   = initfs_rd_u32(p + 20u);
    e->crc32  = initfs_rd_u32(p + 24u);
    e->flags  = initfs_rd_u32(p + 28u);
}

static inline int initfs_name_valid(const char name[INITFS_NAME_MAX]) {
    if (name[0] == '\0') return 0;
    for (uint32_t i = 0; i < INITFS_NAME_MAX; i++) {
        if (name[i] == '\0') return 1;
        unsigned char c = (unsigned char)name[i];
        if (c < 0x21u || c > 0x7Eu) return 0;
    }
    return 0; /* missing NUL terminator */
}

static inline int initfs_name_eq(const char *a, const char *b) {
    for (uint32_t i = 0; i < INITFS_NAME_MAX; i++) {
        if (a[i] != b[i]) return 0;
        if (a[i] == '\0') return 1;
    }
    return 0;
}

static inline int initfs_ranges_disjoint(uint32_t off_a, uint32_t sz_a,
                                         uint32_t off_b, uint32_t sz_b) {
    if (off_a <= off_b) {
        return sz_a <= (off_b - off_a);
    }
    return sz_b <= (off_a - off_b);
}

static inline int initfs_validate(const uint8_t *img, uint32_t img_len) {
    if (img == NULL) return INITFS_ERR_NULL;
    if (img_len < INITFS_SUPER_BYTES) return INITFS_ERR_BOUNDS;

    initfs_super_t s;
    initfs_read_super(img, &s);

    if (s.magic != INITFS_MAGIC) return INITFS_ERR_MAGIC;
    if (s.version != INITFS_VERSION) return INITFS_ERR_VERSION;
    if (s.entry_count > INITFS_MAX_ENTRIES) return INITFS_ERR_TOO_MANY;

    if ((s.data_offset & 3u) != 0u || (s.total_size & 3u) != 0u) {
        return INITFS_ERR_ALIGN;
    }

    uint32_t tbl_end = INITFS_SUPER_BYTES + s.entry_count * INITFS_ENTRY_BYTES;
    if (s.total_size > img_len) return INITFS_ERR_BOUNDS;
    if (s.data_offset < tbl_end || s.data_offset > s.total_size) {
        return INITFS_ERR_BOUNDS;
    }

    if (initfs_header_crc(img, s.entry_count) != s.header_crc) {
        return INITFS_ERR_CRC;
    }

    initfs_entry_t seen[INITFS_MAX_ENTRIES];
    for (uint32_t i = 0; i < s.entry_count; i++) {
        initfs_entry_t e;
        initfs_read_entry(img, i, &e);

        if (!initfs_name_valid(e.name)) return INITFS_ERR_NAME;
        if ((e.offset & 3u) != 0u) return INITFS_ERR_ALIGN;
        if (e.offset < s.data_offset || e.offset > s.total_size) {
            return INITFS_ERR_BOUNDS;
        }
        if (e.size > s.total_size - e.offset) return INITFS_ERR_BOUNDS;

        for (uint32_t j = 0; j < i; j++) {
            if (initfs_name_eq(e.name, seen[j].name)) return INITFS_ERR_NAME;
            if (!initfs_ranges_disjoint(e.offset, e.size,
                                        seen[j].offset, seen[j].size)) {
                return INITFS_ERR_OVERLAP;
            }
        }

        if (initfs_fnv1a(img + e.offset, e.size) != e.crc32) {
            return INITFS_ERR_CRC;
        }
        seen[i] = e;
    }

    return INITFS_OK;
}

static inline int initfs_find(const uint8_t *img, uint32_t img_len,
                              const char *name, initfs_file_t *out) {
    if (img == NULL || name == NULL || out == NULL) return INITFS_ERR_NULL;
    int rc = initfs_validate(img, img_len);
    if (rc != INITFS_OK) return rc;

    initfs_super_t s;
    initfs_read_super(img, &s);

    for (uint32_t i = 0; i < s.entry_count; i++) {
        initfs_entry_t e;
        initfs_read_entry(img, i, &e);
        if (initfs_name_eq(e.name, name)) {
            out->data  = img + e.offset;
            out->size  = e.size;
            out->flags = e.flags;
            out->crc32 = e.crc32;
            return INITFS_OK;
        }
    }
    return INITFS_ERR_NOT_FOUND;
}

#endif /* INITFS_CORE_H */
