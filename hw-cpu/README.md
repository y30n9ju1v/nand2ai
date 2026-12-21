# NAND에서 AI까지 1 — RV32I CPU · 컴파일러 편 (`nand2ai/hw-cpu`)

5부작 중 제1권입니다. NAND 게이트에서 오픈 표준 **RISC-V(`RV32I` 핵심 17종 + `custom-0`)** CPU, 어셈블러, VM, 컴파일러, 최소 OS까지 Lean 4 형식 검증 → MLIR/CIRCT → SystemVerilog/Verilator 파이프라인으로 쌓아 올립니다.

## 구성

- **서문** (`00-preface.adoc`): 5부작 전체 지도, 코드·증명 표기 기준
- **1부: RISC-V(RV32I) CPU와 운영체제** (`part1-cpu/`, 16장 — `PicoRV32` 스타일 멀티사이클 `RV32IM`+`Zicsr` FSM 및 경량 PMP/MPU 포함)
- **부록** (`appendix-rv32i-and-exercises.adoc`): RV32I 치트시트, ABI 레지스터 별칭, `spike`/`riscv-tests` 교차검증, 제1·2권 `sorry` 인덱스

## 빌드

- 워크스페이스 루트에서 `make render-one BOOK=nand2ai_hw_cpu`
