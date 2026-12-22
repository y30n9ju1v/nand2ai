# NAND에서 AI까지 (`nand2ai`)

Lean 4 형식 검증으로 **RV32I CPU(`hw-cpu/`)**, **GPU · NPU · Transformer 가속기(`hw-accel/`)**, **OS · 소프트웨어(`sw/`)**, **자율 로봇 제어(`robotics/`)**, **2D 고정소수점 SLAM(`slam/`)** 다섯 권을 하나의 하드웨어 계약으로 잇는 5부작 시리즈 저장소입니다.

## 다섯 권의 구성

| 폴더 | 도서 | 내용 | 빌드 타깃 |
| --- | --- | --- | --- |
| **`hw-cpu/`** | **제1권: RV32I CPU · 컴파일러 편** | NAND → 32비트 ALU → RV32I/IM 멀티사이클 FSM(`Zicsr`·`PMP`) → 어셈블러 · VM · 컴파일러 · 기초 OS · `Verilator` 입문 (17장 + 부록) | `make render-one BOOK=nand2ai_hw_cpu` |
| **`hw-accel/`** | **제2권: GPU · NPU 가속기 편** | SIMT GPU(+DVI/HDMI) → 시스톨릭 NPU · 비전/정책 추론 (22장 + 부록) | `make render-one BOOK=nand2ai_hw_accel` |
| **`sw/`** | **제3권: OS · 소프트웨어 편** | 트랩/CSR/부팅 → 스케줄러·힙·스택 가드/WCIL → 가속기 프로토콜·`accel_fw.h` → `initfs`/로더·셸·SDK·HDMI 테트리스 (4부 22장) | `make render-one BOOK=nand2ai_sw` |
| **`robotics/`** | **제4권: 자율 로봇 제어 편** | PWM/WDT/센서 → RTA·PID·Fail-safe → 오도메트리·IMU·비전·경로추종 → 블랙박스/CRC·SIL/HIL 캡스톤 (4부 19장 + `examples/`) | `make render-one BOOK=nand2ai_robotics` |
| **`slam/`** | **제5권: 검증된 2D 고정소수점 SLAM 편** | LiDAR MMIO·`SE(2)` → 점유 격자·GPU 레이캐스팅 → CSM/ICP·NPU 루프 클로저 → 포즈 그래프·HDMI·`viser` 캡스톤 (4부 16장 + `examples/`) | `make render-one BOOK=nand2ai_slam` |
| **`bonus-transformer/`** | **별책(선택 부록): 미니 트랜스포머 추론 편** | 구 제2권 4부 — 어텐션·Softmax/LayerNorm·KV 캐시·오차 예산 (10장 + 부록) | `make render-one BOOK=nand2ai_bonus_transformer` |

## 공통 하드웨어 계약

다섯 권은 **`Nand2AI` 네임스페이스**와 아래 하드웨어 인터페이스를 공유합니다.
- 오픈 표준 RISC-V 인코딩을 따르는 **교육용 `RV32I` 17명령 부분집합 + `custom-0` (`0b0001011`)**. 표준 RV32I 전체 구현은 아니며, 제1권 5b장에서 `RV32IM`·`Zicsr`·특권 명령을 포함한 멀티사이클 코어로 확장합니다.
- `x0 = 0` 불변식, 32비트 바이트 주소 지정, 4바이트 정렬 워드 접근(`addr % 4 == 0`)
- GPU(SIMT 커널 큐) · DVI/HDMI(`VideoTiming` / TMDS 더블 버퍼링) · NPU(MMIO `0x14004`~ / `custom-0`)
- 로봇 MMIO(`0x00054200`–`0x000542BF`: PWM/Enc+IMU/WDT) + 2D 스캔 MMIO(`0x000542C0`–`0x000542FF`)

## 재현 가능한 검증 범위

이 저장소에 포함된 실행 가능한 동반 코드는 `sw/examples/`, `robotics/examples/`, `slam/examples/`의 C99/Python 예제와 테스트입니다. 본문에 실린 Lean 4·MLIR/CIRCT·SystemVerilog·C++ 코드는 설명용 리터러트 프로그램 조각이며, 현재 저장소에는 해당 소스 트리와 고정된 Lean/CIRCT/Verilator 도구체인이 포함되어 있지 않습니다. 따라서 본문의 `axiom=0`, `sorry=0`, `lake env lean ...` 표기는 **제시된 명세의 목표와 장별 코드 조각의 상태**를 뜻하며, 이 저장소에서 그대로 재실행되는 전권 기계 검증 인증으로 해석하면 안 됩니다.

현재 체크아웃에서 바로 재현할 수 있는 검증은 다음과 같습니다.

```sh
make -C books/nand2ai/sw/examples test-host
make -C books/nand2ai/sw/examples test-initfs
make -C books/nand2ai/robotics/examples test-host
python3 -m unittest discover -s books/nand2ai/robotics/examples -p 'test_*.py'
make -C books/nand2ai/slam/examples test-host
python3 -m unittest discover -s books/nand2ai/slam/examples -p 'test_*.py'
```
