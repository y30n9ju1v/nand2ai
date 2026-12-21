# NAND에서 AI까지 — OS · 소프트웨어 편 (`nand2ai/sw`)

`hw-cpu/`·`hw-accel/`에서 Lean 4로 명세·검증한 RISC-V(`RV32I` + `custom-0`) CPU, GPU(+DVI/HDMI), NPU 하드웨어 계약을 그대로 받아 **증명된 미니 커널, 이종 가속기 드라이버, 시스템 소프트웨어**를 쌓아 올리는 제3권입니다.

## 구성 (총 21장 + 서문)

- **서문** (`00-preface.adoc`): `hw-cpu/`·`hw-accel/`와의 하드웨어 계약 경계, 검증 전략(`seL4`/`CompCert` 경량판), 전체 아키텍처
- **1부: 하드웨어 계약과 트랩/특권 모드** (`part1-trap/`, 4장 — 리셋에서 첫 사용자 태스크까지의 부팅 경로 포함)
- **2부: 증명된 미니 커널** (`part2-kernel/`, 6장 — 태스크 생명주기·전역 큐 유일성·DMA 포인터 검증·스택 가드/WCIL 포함)
- **3부: 이종 가속기 드라이버와 런타임** (`part3-drivers/`, 5장 — GPU/HDMI/NPU 공통 비동기 프로토콜·`accel_fw.h` 런타임 포함)
- **4부: 시스템 소프트웨어와 통합 데모** (`part4-sys/`, 7장 — 로더·바이너리 검증·읽기 전용 `initfs`/`RAMDisk`·콘솔/셸·SDK·HDMI 테트리스·캡스톤)
- **사용자 공간 SDK 및 앱/드라이버 예제** (`examples/`): `linker.ld`, `crt0.s`, `libn2ai.h`, `accel_fw.h`, `test_accel_host.c`, `app_hello.c`, `app_bounce.c`, `app_npu_dot.c`, `tetris_core.h`, `app_tetris.c`, `test_tetris_host.c`, `initfs_core.h`, `test_initfs_host.c`, `Makefile`

## 빌드 및 테스트

- PDF 빌드: 워크스페이스 루트에서 `make render-one BOOK=nand2ai_sw`
- 테트리스 호스트 테스트: `make -C books/nand2ai/sw/examples test-host`
- initfs 호스트 테스트: `make -C books/nand2ai/sw/examples test-initfs`
- 가속기 펌웨어 호스트 테스트: `make -C books/nand2ai/sw/examples test-accel`
