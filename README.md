# NAND에서 AI까지 (`nand2ai`)

Lean 4 형식 검증으로 **하드웨어 편(`hw/`)**, **OS · 소프트웨어 편(`sw/`)**, **자율 로봇 제어 편(`robotics/`)** 세 권을 하나의 하드웨어 계약으로 잇는 시리즈 저장소입니다.

## 세 권의 구성

| 폴더 | 도서 | 내용 | 빌드 타깃 |
| --- | --- | --- | --- |
| **`hw/`** | **제1권: NAND에서 AI까지 — 하드웨어 편** | NAND → RV32I CPU → GPU(+DVI/HDMI) → NPU → Transformer 추론 (4부 46장 + 부록) | `make render-one BOOK=nand2ai_hw` |
| **`sw/`** | **제2권: NAND에서 AI까지 — OS · 소프트웨어 편** | 트랩/CSR/특권 모드 → 증명된 미니 커널 → GPU/HDMI/NPU 드라이버 → 시스템 SW·셸·이종 가속기 통합 데모 (4부 12장) | `make render-one BOOK=nand2ai_sw` |
| **`robotics/`** | **제3권: NAND에서 AI까지 — 자율 로봇 제어 편** | PWM/WDT/센서 → 실시간 제어·Fail-safe → SE(2) 오도메트리·인지·마진 → HDMI HUD·Python/`viser` SIL 캡스톤 (4부 12장 + `examples/`) | `make render-one BOOK=nand2ai_robotics` |

## 공통 하드웨어 계약

두 권은 **`Nand2AI` 네임스페이스**와 아래 하드웨어 인터페이스를 공유합니다.
- 오픈 표준 **RISC-V `RV32I` 핵심 17종 + `custom-0` (`0b0001011`)**
- `x0 = 0` 불변식, 32비트 바이트 주소 지정, 4바이트 정렬 워드 접근(`addr % 4 == 0`)
- GPU(SIMT 커널 큐) · DVI/HDMI(`VideoTiming` / TMDS 더블 버퍼링) · NPU(MMIO `0x14004`~ / `custom-0`)
