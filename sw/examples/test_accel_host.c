/* test_accel_host.c — Host unit tests for accel_fw.h using mock MMIO */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "accel_fw.h"

typedef struct {
    uint32_t gpu_base, gpu_head, gpu_tail, gpu_cap, gpu_stat, gpu_fence, gpu_db;
    uint32_t disp_front, disp_back, disp_swap_req, disp_stat;
    uint32_t npu_a[9], npu_b[9], npu_c[9], npu_start, npu_stat, npu_reset;
    uint32_t resets;
    uint32_t doorbells;
} mock_mmio_t;

static uint32_t mock_read32(void *ctx, uint32_t addr) {
    mock_mmio_t *m = (mock_mmio_t *)ctx;
    if (addr == GPU_REG_CMD_BASE)    return m->gpu_base;
    if (addr == GPU_REG_CMD_HEAD)    return m->gpu_head;
    if (addr == GPU_REG_CMD_TAIL)    return m->gpu_tail;
    if (addr == GPU_REG_CMD_CAP)     return m->gpu_cap;
    if (addr == GPU_REG_STATUS)      return m->gpu_stat;
    if (addr == GPU_REG_FENCE_DONE)  return m->gpu_fence;
    if (addr == DISP_REG_FRONT_ADDR) return m->disp_front;
    if (addr == DISP_REG_BACK_ADDR)  return m->disp_back;
    if (addr == DISP_REG_SWAP_REQ)   return m->disp_swap_req;
    if (addr == DISP_REG_STATUS)     return m->disp_stat;
    if (addr == NPU_REG_STAT)        return m->npu_stat;
    for (int i = 0; i < 9; i++) {
        if (addr == NPU_REG_C(i)) return m->npu_c[i];
    }
    return 0u;
}

static void mock_write32(void *ctx, uint32_t addr, uint32_t val) {
    mock_mmio_t *m = (mock_mmio_t *)ctx;
    if (addr == GPU_REG_CMD_BASE)  { m->gpu_base = val; return; }
    if (addr == GPU_REG_CMD_TAIL)  { m->gpu_tail = val; return; }
    if (addr == GPU_REG_CMD_CAP)   { m->gpu_cap = val; return; }
    if (addr == GPU_REG_DOORBELL)  { m->gpu_db = val; m->doorbells++; return; }
    if (addr == DISP_REG_SWAP_REQ) {
        m->disp_swap_req = val;
        if (val) m->disp_stat |= DISP_STAT_PENDING;
        return;
    }
    if (addr == NPU_REG_START)      { m->npu_start = val; m->npu_stat = NPU_STAT_BUSY; return; }
    if (addr == NPU_REG_SOFT_RESET) { m->npu_reset = val; m->resets++; m->npu_stat = NPU_STAT_IDLE; return; }
    for (int i = 0; i < 9; i++) {
        if (addr == NPU_REG_A(i)) { m->npu_a[i] = val; return; }
        if (addr == NPU_REG_B(i)) { m->npu_b[i] = val; return; }
    }
}

static void init_mock(mock_mmio_t *m, accel_fw_t *fw) {
    memset(m, 0, sizeof(*m));
    m->disp_front = ACCEL_FB_A_ADDR;
    m->disp_back  = ACCEL_FB_B_ADDR;
    accel_bus_t bus = { mock_read32, mock_write32, m };
    assert(accel_bringup(fw, bus, 0x00120000u) == ACCEL_OK);
}

static void test_bringup_and_contract(void) {
    mock_mmio_t m;
    accel_fw_t fw;
    init_mock(&m, &fw);
    assert(m.gpu_base == 0x00120000u);
    assert(m.gpu_cap == ACCEL_RING_CAP);
    assert(m.resets == 1u);

    /* front == back must fail bring-up */
    m.disp_back = m.disp_front;
    accel_bus_t bus = { mock_read32, mock_write32, &m };
    assert(accel_bringup(&fw, bus, 0x00120000u) == ACCEL_ERR_INVALID);
    /* ring outside USER_RAM must fail */
    m.disp_back = ACCEL_FB_B_ADDR;
    assert(accel_bringup(&fw, bus, 0x00001000u) == ACCEL_ERR_RANGE);
}

static void test_gpu_ring_full_and_front_protection(void) {
    mock_mmio_t m;
    accel_fw_t fw;
    init_mock(&m, &fw);

    accel_gpu_desc_t bad = { 0, 0x00110000u, ACCEL_FB_A_ADDR, 160, 90, 0, 0 };
    uint32_t fence = 0;
    assert(accel_gpu_submit(&fw, &bad, &fence) == ACCEL_ERR_RANGE);

    accel_gpu_desc_t ok = { 0, 0x00110000u, ACCEL_FB_B_ADDR, 160, 90, 0, 0 };
    for (uint32_t i = 0; i < ACCEL_RING_CAP - 1u; i++) {
        assert(accel_gpu_submit(&fw, &ok, &fence) == ACCEL_OK);
        assert(fence == i + 1u);
    }
    /* One slot kept empty to distinguish full from empty */
    assert(accel_gpu_submit(&fw, &ok, &fence) == ACCEL_ERR_FULL);
    assert(accel_gpu_wait_fence(&fw, 3u, 4u) == ACCEL_ERR_TIMEOUT);
    m.gpu_fence = 3u;
    assert(accel_gpu_wait_fence(&fw, 3u, 4u) == ACCEL_OK);
}

static void test_hdmi_vsync_guard(void) {
    mock_mmio_t m;
    accel_fw_t fw;
    init_mock(&m, &fw);

    assert(accel_hdmi_request_swap(&fw) == ACCEL_OK);
    m.disp_stat = DISP_STAT_PENDING | DISP_STAT_DE;
    assert(accel_hdmi_try_commit_swap(&fw) == ACCEL_ERR_BUSY);

    m.disp_stat = DISP_STAT_PENDING;  /* blanking, not yet vsync */
    assert(accel_hdmi_try_commit_swap(&fw) == ACCEL_ERR_BUSY);

    m.disp_stat = DISP_STAT_PENDING | DISP_STAT_VSYNC;
    assert(accel_hdmi_try_commit_swap(&fw) == ACCEL_OK);
}

static void test_npu_normal_and_stale_gen_aba(void) {
    mock_mmio_t m;
    accel_fw_t fw;
    init_mock(&m, &fw);

    int32_t a[9] = { 1, 2, 3, 4, 5, 6, 7, 8, 9 };
    int32_t b[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    uint32_t gen = 0;
    assert(accel_npu_submit(&fw, 42u, a, b, &gen) == ACCEL_OK);
    assert(gen == 1u);
    assert(fw.npu_slot.pinned == 1u);
    /* Cannot reap while running */
    assert(accel_npu_reap(&fw) == ACCEL_ERR_BUSY);
    /* Wrong generation IRQ ignored */
    assert(accel_npu_on_irq(&fw, gen + 5u) == ACCEL_ERR_STALE_GEN);
    assert(fw.npu_slot.state == ACCEL_S_RUNNING);

    for (int i = 0; i < 9; i++) m.npu_c[i] = (uint32_t)a[i];
    assert(accel_npu_on_irq(&fw, gen) == ACCEL_OK);
    assert(fw.npu_out[8] == 9);
    assert(accel_npu_reap(&fw) == ACCEL_OK);
    assert(fw.npu_slot.state == ACCEL_S_IDLE);
    assert(fw.npu_slot.pinned == 0u);
    assert(fw.npu_slot.gen == 2u);
    assert(m.npu_a[0] == 0u && m.npu_b[8] == 0u);  /* scrubbed */
}

static void test_npu_cancel_indoubt_and_soft_reset(void) {
    mock_mmio_t m;
    accel_fw_t fw;
    init_mock(&m, &fw);

    int32_t a[9] = { 2, 0, 0, 0, 2, 0, 0, 0, 2 };
    int32_t b[9] = { 3, 0, 0, 0, 3, 0, 0, 0, 3 };
    uint32_t gen = 0;
    assert(accel_npu_submit(&fw, 7u, a, b, &gen) == ACCEL_OK);
    assert(accel_npu_cancel(&fw, 7u) == ACCEL_ERR_IN_DOUBT);
    assert(fw.npu_slot.state == ACCEL_S_IN_DOUBT);
    assert(fw.npu_slot.pinned == 1u);
    assert(accel_npu_reap(&fw) == ACCEL_ERR_BUSY);

    /* Completion drains InDoubt -> Cancelled (output discarded) */
    m.npu_c[0] = 999u;
    assert(accel_npu_on_irq(&fw, gen) == ACCEL_OK);
    assert(fw.npu_slot.state == ACCEL_S_CANCELLED);
    assert(fw.npu_out[0] == 0);
    assert(accel_npu_reap(&fw) == ACCEL_OK);

    /* Hang recovery via soft reset bumps generation */
    uint32_t gen2 = 0;
    assert(accel_npu_submit(&fw, 8u, a, b, &gen2) == ACCEL_OK);
    accel_npu_soft_reset(&fw);
    assert(fw.npu_slot.state == ACCEL_S_IDLE);
    assert(fw.npu_slot.pinned == 0u);
    assert(fw.npu_slot.gen == gen2 + 1u);
    assert(accel_npu_on_irq(&fw, gen2) == ACCEL_ERR_STALE_GEN);
}

static void test_range_overflow_guard(void) {
    assert(accel_range_valid(0x001FFFFCu, 4u, ACCEL_USER_RAM_BASE, ACCEL_USER_RAM_END) == 1);
    assert(accel_range_valid(0x001FFFFCu, 8u, ACCEL_USER_RAM_BASE, ACCEL_USER_RAM_END) == 0);
    assert(accel_range_valid(0x00100002u, 4u, ACCEL_USER_RAM_BASE, ACCEL_USER_RAM_END) == 0);
    assert(accel_range_valid(0xFFFFFFFCu, 16u, ACCEL_USER_RAM_BASE, ACCEL_USER_RAM_END) == 0);
}

int main(void) {
    test_bringup_and_contract();
    test_gpu_ring_full_and_front_protection();
    test_hdmi_vsync_guard();
    test_npu_normal_and_stale_gen_aba();
    test_npu_cancel_indoubt_and_soft_reset();
    test_range_overflow_guard();
    printf("ALL 6 ACCEL FIRMWARE HOST TESTS PASSED\n");
    return 0;
}
