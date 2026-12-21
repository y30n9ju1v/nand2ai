# NAND에서 AI까지 (`nand2ai`)

Lean 4 형식 검증으로 **RV32I CPU(`hw-cpu/`)**, **GPU · NPU · Transformer 가속기(`hw-accel/`)**, **OS · 소프트웨어(`sw/`)**, **자율 로봇 제어(`robotics/`)**, **2D 고정소수점 SLAM(`slam/`)** 다섯 권을 하나의 하드웨어 계약으로 잇는 5부작 시리즈 저장소입니다.

## 다섯 권의 구성

| 폴더 | 도서 | 내용 | 빌드 타깃 |
| --- | --- | --- | --- |
| **`hw-cpu/`** | **제1권: RV32I CPU · 컴파일러 편** | NAND → 32비트 ALU → RV32I/IM 멀티사이클 FSM(`Zicsr`·`PMP`) → 어셈블러 · VM · 컴파일러 · 기초 OS (16장 + 부록) | `make render-one BOOK=nand2ai_hw_cpu` |
| **`hw-accel/`** | **제2권: GPU · NPU · Transformer 편** | SIMT GPU(+DVI/HDMI) → 시스톨릭 NPU · 비전 추론 → 미니 트랜스포머 추론 (32장 + 부록) | `make render-one BOOK=nand2ai_hw_accel` |
| **`sw/`** | **제3권: OS · 소프트웨어 편** | 트랩/CSR/부팅 → 스케줄러·힙·스택 가드/WCIL → 가속기 프로토콜 → `initfs`/로더·셸·SDK·HDMI 테트리스 (4부 21장) | `make render-one BOOK=nand2ai_sw` |
| **`robotics/`** | **제4권: 자율 로봇 제어 편** | PWM/WDT/센서 → RTA·PID·Fail-safe → 오도메트리·IMU·비전·경로추종 → 블랙박스/CRC·SIL/HIL 캡스톤 (4부 19장 + `examples/`) | `make render-one BOOK=nand2ai_robotics` |
| **`slam/`** | **제5권: 검증된 2D 고정소수점 SLAM 편** | LiDAR MMIO·`SE(2)` → 점유 격자·GPU 레이캐스팅 → CSM/ICP·NPU 루프 클로저 → 포즈 그래프·HDMI·`viser` 캡스톤 (4부 16장 + `examples/`) | `make render-one BOOK=nand2ai_slam` |

## 공통 하드웨어 계약

다섯 권은 **`Nand2AI` 네임스페이스**와 아래 하드웨어 인터페이스를 공유합니다.
- 오픈 표준 **RISC-V `RV32I` 핵심 17종 + `custom-0` (`0b0001011`)**
- `x0 = 0` 불변식, 32비트 바이트 주소 지정, 4바이트 정렬 워드 접근(`addr % 4 == 0`)
- GPU(SIMT 커널 큐) · DVI/HDMI(`VideoTiming` / TMDS 더블 버퍼링) · NPU(MMIO `0x14004`~ / `custom-0`)
- 로봇 MMIO(`0x00054200`–`0x000542BF`: PWM/Enc+IMU/WDT) + 2D 스캔 MMIO(`0x000542C0`–`0x000542FF`)