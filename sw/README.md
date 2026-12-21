# NAND에서 AI까지 — OS · 소프트웨어 편 (`nand2ai/sw`)

`hw/`에서 Lean 4로 명세·검증한 RISC-V(`RV32I` + `custom-0`) CPU, GPU(+DVI/HDMI), NPU 하드웨어 계약을 그대로 받아 **증명된 미니 커널, 이종 가속기 드라이버, 시스템 소프트웨어**를 쌓아 올리는 제2권입니다.

## 구성

- **서문** (`00-preface.adoc`): `hw/`와의 하드웨어 계약 경계, 검증 전략(`seL4`/`CompCert` 경량판), 전체 아키텍처
- **1부: 하드웨어 계약과 트랩/특권 모드** (`part1-trap/`, 3장)
- **2부: 증명된 미니 커널** (`part2-kernel/`, 3장)
- **3부: 이종 가속기 드라이버와 런타임** (`part3-drivers/`, 3장)
- **4부: 시스템 소프트웨어와 통합 데모** (`part4-sys/`, 4장 — 로더 · 콘솔/셸 · **사용자 공간 SDK/앱 예제** · 캡스톤)
- **사용자 공간 SDK 및 앱 예제** (`examples/`): `linker.ld`, `crt0.s`, `libn2ai.h`, `app_hello.c`, `app_bounce.c`, `app_npu_dot.c`, `Makefile`
