# NAND에서 AI까지 — OS · 소프트웨어 편 (`nand2ai/sw`)

`hw/`에서 Lean 4로 명세·검증한 RISC-V(`RV32I` + `custom-0`) CPU, GPU(+DVI/HDMI), NPU 하드웨어 계약을 그대로 받아 **증명된 미니 커널, 이종 가속기 드라이버, 시스템 소프트웨어**를 쌓아 올리는 제2권입니다.

## 구성

- **서문** (`00-preface.adoc`): `hw/`와의 하드웨어 계약 경계, 검증 전략(`seL4`/`CompCert` 경량판), 전체 아키텍처
- **1부: 하드웨어 계약과 트랩/특권 모드** (`part1-trap/`, 4장 — 리셋에서 첫 사용자 태스크까지의 부팅 경로 포함)
- **2부: 증명된 미니 커널** (`part2-kernel/`, 5장 — 태스크 생명주기·전역 큐 유일성·DMA 포인터 검증 포함)
- **3부: 이종 가속기 드라이버와 런타임** (`part3-drivers/`, 4장 — GPU/HDMI/NPU 공통 비동기 프로토콜 포함)
- **4부: 시스템 소프트웨어와 통합 데모** (`part4-sys/`, 6장 — 로더·바이너리 검증·콘솔/셸·SDK·HDMI 테트리스·캡스톤)
- **사용자 공간 SDK 및 앱 예제** (`examples/`): `linker.ld`, `crt0.s`, `libn2ai.h`, `app_hello.c`, `app_bounce.c`, `app_npu_dot.c`, `tetris_core.h`, `app_tetris.c`, `test_tetris_host.c`, `Makefile`
