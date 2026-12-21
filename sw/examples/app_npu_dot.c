/* app_npu_dot.c — Offloading 3x3 matmul to NPU and edge filter to GPU */
#include "libn2ai.h"

int main(void) {
    int32_t a[9] = { 1, 2, 3,  4, 5, 6,  7, 8, 9 };
    int32_t id[9] = { 1, 0, 0,  0, 1, 0,  0, 0, 1 };
    int32_t c[9] = { 0 };

    /* 1) Verify NPU matmul A * I == A through M-mode scheduler syscall */
    if (sys_npu_matmul3x3(a, id, c) != 0) {
        const char msg[] = "NPU busy or cancelled\n";
        sys_write(msg, sizeof(msg) - 1);
        return 1;
    }
    for (int i = 0; i < 9; i++) {
        if (c[i] != a[i]) {
            const char msg[] = "NPU MISMATCH\n";
            sys_write(msg, sizeof(msg) - 1);
            return 2;
        }
    }

    /* 2) Submit GPU edge-detection job targeting current backBuf */
    uint32_t back = sys_vsync_swap();
    n2ai_gpu_cmd_t cmd = {
        .kernel_id = 0,       /* edgeDetect */
        .src_addr  = 0x00180000u,
        .dst_addr  = back,
        .width     = 160,
        .height    = 120,
    };
    int32_t fence = sys_gpu_submit(&cmd);
    if (fence < 0) return 3;
    sys_gpu_wait(fence);
    (void)sys_vsync_swap();

    const char ok[] = "NPU+GPU APP OK\n";
    sys_write(ok, sizeof(ok) - 1);
    return 0;
}
