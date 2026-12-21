# crt0.s — Minimal RV32I U-mode startup stub for nand2ai OS
    .section .text.start
    .globl _start
_start:
    # 1) Initialize 16-byte aligned stack pointer (matches linker.ld)
    la    sp, _stack_top

    # 2) Zero-initialize .bss segment word by word (4-byte aligned)
    la    t0, __bss_start
    la    t1, __bss_end
.Lbss_loop:
    beq   t0, t1, .Lbss_done
    sw    x0, 0(t0)
    addi  t0, t0, 4
    jal   x0, .Lbss_loop
.Lbss_done:

    # 3) Jump into user C main() and pass its return code to SYS_EXIT(12)
    jal   ra, main
    li    a7, 12          # SYS_EXIT (a0 already holds main return code)
    ecall

.Lhalt:
    jal   x0, .Lhalt      # Should never return after SYS_EXIT
