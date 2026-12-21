# NAND에서 AI까지 (`nand2ai`)

Lean 4 형식 검증으로 **하드웨어 편(`hw/`)**, **OS · 소프트웨어 편(`sw/`)**, **자율 로봇 제어 편(`robotics/`)** 세 권을 하나의 하드웨어 계약으로 잇는 시리즈 저장소입니다.

## 세 권의 구성

| 폴더 | 도서 | 내용 | 빌드 타깃 |
| --- | --- | --- | --- |
| **`hw/`** | **제1권: NAND에서 AI까지 — 하드웨어 편** | NAND → RV32I CPU → GPU(+DVI/HDMI) → NPU → Transformer 추론 (4부 46장 + 부록) | `make render-one BOOK=nand2ai_hw` |
| **`sw/`** | **제2권: NAND에서 AI까지 — OS · 소프트웨어 편** | 트랩/CSR/부팅 → 태스크 생명주기·메모리 검증 → GPU/HDMI/NPU 비동기 런타임 → 로더·도구체인·HDMI 테트리스·통합 데모 (4부 19장) | `make render-one BOOK=nand2ai_sw` |
| **`robotics/`** | **제3권: NAND에서 AI까지 — 자율 로봇 제어 편** | PWM/WDT/센서 오차 → RTA·PID·Fail-safe → 오도메트리·IMU 융합·인지 → SIL/HIL·고장 주입 캡스톤 (4부 17장 + `examples/`) | `make render-one BOOK=nand2ai_robotics` |

## 공통 하드웨어 계약

세 권은 **`Nand2AI` 네임스페이스**와 아래 하드웨어 인터페이스를 공유합니다.
- 오픈 표준 **RISC-V `RV32I` 핵심 17종 + `custom-0` (`0b0001011`)**
- `x0 = 0` 불변식, 32비트 바이트 주소 지정, 4바이트 정렬 워드 접근(`addr % 4 == 0`)
- GPU(SIMT 커널 큐) · DVI/HDMI(`VideoTiming` / TMDS 더블 버퍼링) · NPU(MMIO `0x14004`~ / `custom-0`)
