/* libn2ai.h — Minimal U-mode syscall SDK for nand2ai OS (RV32I ilp32) */
#ifndef LIBN2AI_H
#define LIBN2AI_H

#include <stdint.h>

#define SYS_WRITE       1
#define SYS_GETC        2
#define SYS_PS          3
#define SYS_MEMINFO     4
#define SYS_SPAWN_EDGE  5
#define SYS_SPAWN_LLM   6
#define SYS_CLEAR       7
#define SYS_CANCEL      8
#define SYS_ALLOC      10
#define SYS_FREE       11
#define SYS_EXIT       12
#define SYS_GPU_SUBMIT 20
#define SYS_GPU_WAIT   21
#define SYS_VSYNC_SWAP 22
#define SYS_NPU_MATMUL 30

typedef struct {
    uint32_t kernel_id;  /* 0=edgeDetect, 1=blitCopy, 2=clearBuf */
    uint32_t src_addr;
    uint32_t dst_addr;   /* Must point to current backBuf (MPU-checked) */
    uint32_t width;
    uint32_t height;
} n2ai_gpu_cmd_t;

static inline int32_t n2ai_ecall3(int32_t num, int32_t a0, int32_t a1, int32_t a2) {
    register int32_t r_a0 __asm__("a0") = a0;
    register int32_t r_a1 __asm__("a1") = a1;
    register int32_t r_a2 __asm__("a2") = a2;
    register int32_t r_a7 __asm__("a7") = num;
    __asm__ volatile("ecall"
                     : "+r"(r_a0)
                     : "r"(r_a1), "r"(r_a2), "r"(r_a7)
                     : "memory");
    return r_a0;
}

static inline int32_t sys_write(const char *s, uint32_t len) {
    return n2ai_ecall3(SYS_WRITE, (int32_t)(uintptr_t)s, (int32_t)len, 0);
}

static inline int32_t sys_getc(void) {
    return n2ai_ecall3(SYS_GETC, 0, 0, 0);
}

static inline int32_t sys_clear(void) {
    return n2ai_ecall3(SYS_CLEAR, 0, 0, 0);
}

static inline void *sys_alloc(uint32_t bytes) {
    int32_t p = n2ai_ecall3(SYS_ALLOC, (int32_t)bytes, 0, 0);
    return (p <= 0) ? (void *)0 : (void *)(uintptr_t)p;
}

static inline int32_t sys_free(void *ptr) {
    return n2ai_ecall3(SYS_FREE, (int32_t)(uintptr_t)ptr, 0, 0);
}

static inline void sys_exit(int32_t code) {
    (void)n2ai_ecall3(SYS_EXIT, code, 0, 0);
    for (;;) {}
}

static inline int32_t sys_gpu_submit(const n2ai_gpu_cmd_t *cmd) {
    return n2ai_ecall3(SYS_GPU_SUBMIT, (int32_t)(uintptr_t)cmd, 0, 0);
}

static inline int32_t sys_gpu_wait(int32_t fence_id) {
    return n2ai_ecall3(SYS_GPU_WAIT, fence_id, 0, 0);
}

static inline uint32_t sys_vsync_swap(void) {
    return (uint32_t)n2ai_ecall3(SYS_VSYNC_SWAP, 0, 0, 0);
}

static inline int32_t sys_npu_matmul3x3(const int32_t *a, const int32_t *b, int32_t *c) {
    return n2ai_ecall3(SYS_NPU_MATMUL,
                       (int32_t)(uintptr_t)a,
                       (int32_t)(uintptr_t)b,
                       (int32_t)(uintptr_t)c);
}

#endif
