/* accel_fw.h — Freestanding C99 M-mode runtime/firmware for GPU/HDMI/NPU */
#ifndef ACCEL_FW_H
#define ACCEL_FW_H

#include <stddef.h>
#include <stdint.h>

/* 1. MMIO register map (matches sw/part3-drivers/07, 08, 09) */
#define ACCEL_FB_A_ADDR      0x00010000u
#define ACCEL_FB_B_ADDR      0x00030000u
#define ACCEL_FB_BYTES       0x00020000u  /* 128 KB each */

#define ACCEL_USER_RAM_BASE  0x00100000u
#define ACCEL_USER_RAM_END   0x00200000u  /* exclusive */

#define GPU_MMIO_BASE        0x00054000u
#define GPU_REG_CMD_BASE     (GPU_MMIO_BASE + 0x00u)
#define GPU_REG_CMD_HEAD     (GPU_MMIO_BASE + 0x04u)
#define GPU_REG_CMD_TAIL     (GPU_MMIO_BASE + 0x08u)
#define GPU_REG_CMD_CAP      (GPU_MMIO_BASE + 0x0Cu)
#define GPU_REG_STATUS       (GPU_MMIO_BASE + 0x10u)
#define GPU_REG_FENCE_DONE   (GPU_MMIO_BASE + 0x14u)
#define GPU_REG_DOORBELL     (GPU_MMIO_BASE + 0x18u)

#define DISP_MMIO_BASE       0x00054080u
#define DISP_REG_FRONT_ADDR  (DISP_MMIO_BASE + 0x00u)
#define DISP_REG_BACK_ADDR   (DISP_MMIO_BASE + 0x04u)
#define DISP_REG_SWAP_REQ    (DISP_MMIO_BASE + 0x08u)
#define DISP_REG_STATUS      (DISP_MMIO_BASE + 0x0Cu)
#define DISP_STAT_PENDING    (1u << 0)
#define DISP_STAT_VSYNC      (1u << 1)
#define DISP_STAT_DE         (1u << 2)

#define NPU_MMIO_BASE        0x00054100u
#define NPU_REG_A(i)         (NPU_MMIO_BASE + 0x00u + 4u * (uint32_t)(i))
#define NPU_REG_B(i)         (NPU_MMIO_BASE + 0x24u + 4u * (uint32_t)(i))
#define NPU_REG_START        (NPU_MMIO_BASE + 0x48u)
#define NPU_REG_STAT         (NPU_MMIO_BASE + 0x4Cu)
#define NPU_REG_C(i)         (NPU_MMIO_BASE + 0x50u + 4u * (uint32_t)(i))
/* Reserved slot inside 0x00054174..0x000541FF for hang recovery */
#define NPU_REG_SOFT_RESET   (NPU_MMIO_BASE + 0x74u)

#define NPU_STAT_IDLE        0u
#define NPU_STAT_BUSY        1u
#define NPU_STAT_DONE        2u

#define ACCEL_RING_CAP       8u

typedef enum {
    ACCEL_OK            =  0,
    ACCEL_ERR_INVALID   = -1,
    ACCEL_ERR_FULL      = -2,
    ACCEL_ERR_BUSY      = -3,
    ACCEL_ERR_ALIGNMENT = -4,
    ACCEL_ERR_RANGE     = -5,
    ACCEL_ERR_STALE_GEN = -6,
    ACCEL_ERR_IN_DOUBT  = -7,
    ACCEL_ERR_TIMEOUT   = -8
} accel_err_t;

/* Matches 09b common async state machine */
typedef enum {
    ACCEL_S_IDLE      = 0,
    ACCEL_S_SUBMITTED = 1,
    ACCEL_S_RUNNING   = 2,
    ACCEL_S_DONE      = 3,
    ACCEL_S_CANCELLED = 4,
    ACCEL_S_IN_DOUBT  = 5
} accel_slot_state_t;

typedef struct {
    uint32_t kernel_id;
    uint32_t src_addr;
    uint32_t dst_addr;
    uint32_t width;
    uint32_t height;
    uint32_t fence_id;
    uint32_t gen;
} accel_gpu_desc_t;

typedef struct {
    uint32_t (*read32)(void *ctx, uint32_t addr);
    void     (*write32)(void *ctx, uint32_t addr, uint32_t val);
    void     *ctx;
} accel_bus_t;

typedef struct {
    accel_slot_state_t state;
    uint32_t           gen;
    uint32_t           owner_pid;
    uint8_t            pinned;
} accel_slot_t;

typedef struct {
    accel_bus_t      bus;
    accel_gpu_desc_t ring[ACCEL_RING_CAP];
    uint32_t         ring_base_addr;
    uint32_t         next_fence;
    accel_slot_t     npu_slot;
    int32_t          npu_out[9];
} accel_fw_t;

/* Check [addr, addr + len) stays inside [base, end) without overflow */
static inline int accel_range_valid(uint32_t addr, uint32_t len,
                                    uint32_t base, uint32_t end) {
    if ((addr & 3u) != 0u) return 0;
    if (len == 0u || base > end) return 0;
    if (addr < base || addr >= end) return 0;
    return len <= (end - addr);
}

static inline int accel_dma_target_ok(uint32_t addr, uint32_t len) {
    if (accel_range_valid(addr, len, ACCEL_USER_RAM_BASE, ACCEL_USER_RAM_END)) {
        return 1;
    }
    if (accel_range_valid(addr, len, ACCEL_FB_A_ADDR,
                          ACCEL_FB_A_ADDR + ACCEL_FB_BYTES)) {
        return 1;
    }
    if (accel_range_valid(addr, len, ACCEL_FB_B_ADDR,
                          ACCEL_FB_B_ADDR + ACCEL_FB_BYTES)) {
        return 1;
    }
    return 0;
}

/* 2. Bring-up: reset GPU ring, check HDMI front != back, scrub NPU */
static inline int accel_bringup(accel_fw_t *fw, accel_bus_t bus,
                                uint32_t ring_phys_addr) {
    if (!fw || !bus.read32 || !bus.write32) return ACCEL_ERR_INVALID;
    if (!accel_range_valid(ring_phys_addr,
                           (uint32_t)sizeof(fw->ring),
                           ACCEL_USER_RAM_BASE,
                           ACCEL_USER_RAM_END)) {
        return ACCEL_ERR_RANGE;
    }

    fw->bus = bus;
    fw->ring_base_addr = ring_phys_addr;
    fw->next_fence = 1u;
    fw->npu_slot.state = ACCEL_S_IDLE;
    fw->npu_slot.gen = 1u;
    fw->npu_slot.owner_pid = 0u;
    fw->npu_slot.pinned = 0u;
    for (int i = 0; i < 9; i++) fw->npu_out[i] = 0;

    /* GPU ring init */
    fw->bus.write32(fw->bus.ctx, GPU_REG_CMD_BASE, ring_phys_addr);
    fw->bus.write32(fw->bus.ctx, GPU_REG_CMD_TAIL, 0u);
    fw->bus.write32(fw->bus.ctx, GPU_REG_CMD_CAP, ACCEL_RING_CAP);

    /* HDMI double-buffer contract check: front != back */
    uint32_t front = fw->bus.read32(fw->bus.ctx, DISP_REG_FRONT_ADDR);
    uint32_t back  = fw->bus.read32(fw->bus.ctx, DISP_REG_BACK_ADDR);
    if (front == back) return ACCEL_ERR_INVALID;

    /* NPU reset & scrub A/B registers */
    fw->bus.write32(fw->bus.ctx, NPU_REG_SOFT_RESET, 1u);
    for (int i = 0; i < 9; i++) {
        fw->bus.write32(fw->bus.ctx, NPU_REG_A(i), 0u);
        fw->bus.write32(fw->bus.ctx, NPU_REG_B(i), 0u);
    }
    return ACCEL_OK;
}

/* 3. GPU command ring submission & fence polling */
static inline int accel_gpu_submit(accel_fw_t *fw, const accel_gpu_desc_t *cmd,
                                   uint32_t *out_fence) {
    if (!fw || !cmd || !out_fence) return ACCEL_ERR_INVALID;
    if (cmd->width == 0u || cmd->height == 0u) return ACCEL_ERR_INVALID;
    if (!accel_dma_target_ok(cmd->src_addr, 4u) ||
        !accel_dma_target_ok(cmd->dst_addr, 4u)) {
        return ACCEL_ERR_RANGE;
    }

    uint32_t front = fw->bus.read32(fw->bus.ctx, DISP_REG_FRONT_ADDR);
    if (cmd->dst_addr >= front && cmd->dst_addr < front + ACCEL_FB_BYTES) {
        return ACCEL_ERR_RANGE;  /* Never let GPU overwrite frontBuf */
    }

    uint32_t head = fw->bus.read32(fw->bus.ctx, GPU_REG_CMD_HEAD) % ACCEL_RING_CAP;
    uint32_t tail = fw->bus.read32(fw->bus.ctx, GPU_REG_CMD_TAIL) % ACCEL_RING_CAP;
    uint32_t next_tail = (tail + 1u) % ACCEL_RING_CAP;
    if (next_tail == head) return ACCEL_ERR_FULL;

    uint32_t fence = fw->next_fence++;
    fw->ring[tail] = *cmd;
    fw->ring[tail].fence_id = fence;
    fw->ring[tail].gen = fw->npu_slot.gen;

    fw->bus.write32(fw->bus.ctx, GPU_REG_CMD_TAIL, next_tail);
    fw->bus.write32(fw->bus.ctx, GPU_REG_DOORBELL, 1u);
    *out_fence = fence;
    return ACCEL_OK;
}

static inline int accel_gpu_wait_fence(accel_fw_t *fw, uint32_t fence,
                                       uint32_t max_polls) {
    if (!fw || fence == 0u) return ACCEL_ERR_INVALID;
    for (uint32_t i = 0; i < max_polls; i++) {
        uint32_t done = fw->bus.read32(fw->bus.ctx, GPU_REG_FENCE_DONE);
        if (done >= fence) return ACCEL_OK;
    }
    return ACCEL_ERR_TIMEOUT;
}

/* 4. HDMI vsync-safe double-buffer swap */
static inline int accel_hdmi_request_swap(accel_fw_t *fw) {
    if (!fw) return ACCEL_ERR_INVALID;
    uint32_t front = fw->bus.read32(fw->bus.ctx, DISP_REG_FRONT_ADDR);
    uint32_t back  = fw->bus.read32(fw->bus.ctx, DISP_REG_BACK_ADDR);
    if (front == back) return ACCEL_ERR_INVALID;
    fw->bus.write32(fw->bus.ctx, DISP_REG_SWAP_REQ, 1u);
    return ACCEL_OK;
}

static inline int accel_hdmi_try_commit_swap(accel_fw_t *fw) {
    if (!fw) return ACCEL_ERR_INVALID;
    uint32_t stat = fw->bus.read32(fw->bus.ctx, DISP_REG_STATUS);
    if ((stat & DISP_STAT_DE) != 0u) return ACCEL_ERR_BUSY;     /* Active scanout */
    if ((stat & DISP_STAT_PENDING) == 0u) return ACCEL_OK;
    if ((stat & DISP_STAT_VSYNC) == 0u) return ACCEL_ERR_BUSY;  /* Wait for vsync */
    return ACCEL_OK;
}

/* 5. NPU 3x3 async submit, cancel/inDoubt drain, ABA gen guard, soft reset */
static inline int accel_npu_submit(accel_fw_t *fw, uint32_t pid,
                                   const int32_t a[9], const int32_t b[9],
                                   uint32_t *out_gen) {
    if (!fw || !a || !b || !out_gen) return ACCEL_ERR_INVALID;
    if (fw->npu_slot.state != ACCEL_S_IDLE) return ACCEL_ERR_BUSY;

    for (int i = 0; i < 9; i++) {
        fw->bus.write32(fw->bus.ctx, NPU_REG_A(i), (uint32_t)a[i]);
        fw->bus.write32(fw->bus.ctx, NPU_REG_B(i), (uint32_t)b[i]);
    }
    fw->npu_slot.owner_pid = pid;
    fw->npu_slot.pinned = 1u;
    fw->npu_slot.state = ACCEL_S_RUNNING;
    *out_gen = fw->npu_slot.gen;
    fw->bus.write32(fw->bus.ctx, NPU_REG_START, 1u);
    return ACCEL_OK;
}

static inline int accel_npu_cancel(accel_fw_t *fw, uint32_t pid) {
    if (!fw) return ACCEL_ERR_INVALID;
    if (fw->npu_slot.owner_pid != pid) return ACCEL_ERR_INVALID;
    if (fw->npu_slot.state == ACCEL_S_SUBMITTED) {
        fw->npu_slot.state = ACCEL_S_CANCELLED;
        return ACCEL_OK;
    }
    if (fw->npu_slot.state == ACCEL_S_RUNNING) {
        /* HW already started: keep pinned until completion/reset drains */
        fw->npu_slot.state = ACCEL_S_IN_DOUBT;
        return ACCEL_ERR_IN_DOUBT;
    }
    return ACCEL_OK;
}

static inline int accel_npu_on_irq(accel_fw_t *fw, uint32_t irq_gen) {
    if (!fw) return ACCEL_ERR_INVALID;
    if (irq_gen != fw->npu_slot.gen) return ACCEL_ERR_STALE_GEN;
    if (fw->npu_slot.state == ACCEL_S_RUNNING) {
        for (int i = 0; i < 9; i++) {
            fw->npu_out[i] = (int32_t)fw->bus.read32(fw->bus.ctx, NPU_REG_C(i));
        }
        fw->npu_slot.state = ACCEL_S_DONE;
        return ACCEL_OK;
    }
    if (fw->npu_slot.state == ACCEL_S_IN_DOUBT) {
        /* Drain complete: discard output, mark Cancelled so reap can scrub */
        fw->npu_slot.state = ACCEL_S_CANCELLED;
        return ACCEL_OK;
    }
    return ACCEL_ERR_STALE_GEN;
}

static inline int accel_npu_reap(accel_fw_t *fw) {
    if (!fw) return ACCEL_ERR_INVALID;
    if (fw->npu_slot.state != ACCEL_S_DONE &&
        fw->npu_slot.state != ACCEL_S_CANCELLED) {
        return ACCEL_ERR_BUSY;  /* Never unpin while Running or InDoubt */
    }
    for (int i = 0; i < 9; i++) {
        fw->bus.write32(fw->bus.ctx, NPU_REG_A(i), 0u);
        fw->bus.write32(fw->bus.ctx, NPU_REG_B(i), 0u);
    }
    fw->npu_slot.pinned = 0u;
    fw->npu_slot.owner_pid = 0u;
    fw->npu_slot.state = ACCEL_S_IDLE;
    fw->npu_slot.gen++;
    return ACCEL_OK;
}

static inline void accel_npu_soft_reset(accel_fw_t *fw) {
    if (!fw) return;
    fw->bus.write32(fw->bus.ctx, NPU_REG_SOFT_RESET, 1u);
    for (int i = 0; i < 9; i++) {
        fw->bus.write32(fw->bus.ctx, NPU_REG_A(i), 0u);
        fw->bus.write32(fw->bus.ctx, NPU_REG_B(i), 0u);
        fw->npu_out[i] = 0;
    }
    fw->npu_slot.pinned = 0u;
    fw->npu_slot.owner_pid = 0u;
    fw->npu_slot.state = ACCEL_S_IDLE;
    fw->npu_slot.gen++;
}

#endif
