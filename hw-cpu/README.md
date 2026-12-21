# NAND에서 AI까지 1 — RV32I CPU · 컴파일러 편 (`nand2ai/hw-cpu`)

5부작 중 제1권입니다. NAND 게이트에서 표준 RISC-V 인코딩을 따르는 **교육용 `RV32I` 17명령 부분집합 + `custom-0`** CPU를 시작으로, 멀티사이클 `RV32IM`+`Zicsr` 코어, 어셈블러, VM, 컴파일러, 최소 OS까지 Lean 4 형식 검증 → MLIR/CIRCT → SystemVerilog/Verilator 파이프라인으로 쌓아 올립니다.

## 구성

- **서문** (`00-preface.adoc`): 5부작 전체 지도, 코드·증명 표기 기준
- **1부: RISC-V(RV32I) CPU와 운영체제** (`part1-cpu/`, 17장 — `PicoRV32` 스타일 멀티사이클 `RV32IM`+`Zicsr` FSM, 경량 PMP/MPU, `Verilator` 입문 포함)
- **예제** (`examples/verilator_demo/`): `alu32_smoke.sv`, `tb_alu32.cpp`, `Makefile` (`Verilator` 설치 환경용)
- **부록** (`appendix-rv32i-and-exercises.adoc`): RV32I 치트시트, ABI 레지스터 별칭, `spike`/`riscv-tests` 교차검증, 제1·2권 `sorry` 인덱스

## 빌드

- 워크스페이스 루트에서 `make render-one BOOK=nand2ai_hw_cpu`
