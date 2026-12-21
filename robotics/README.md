# NAND에서 AI까지 — 자율 로봇 제어 편 (`nand2ai/robotics`)

제1권(`hw-cpu/`) · 제2권(`hw-accel/`)의 검증된 `RV32I` · GPU(+HDMI) · NPU 실리콘과 제3권(`sw/`)의 미니 커널 · 드라이버 위에 **탁상용 2륜 차동구동 소형 자율 주행 로버**를 올리는 **제4권**입니다(총 19장 + 서문).

## 구성

- **서문** (`00-preface.adoc`): 2륜 자율 로버 사양, 4부작 아키텍처, 범위 경계
- **1부: 로봇 주변장치와 안전 계약** (`part1-peripherals/`, 4장 — `03b` 센서 노이즈·캘리브레이션·타임스탬프 포함)
- **2부: 실시간 제어와 Fail-safe 커널** (`part2-control/`, 5장 — `04b` 고정 우선순위 RTA, `05b` PID 튜닝·지터·액추에이터 비선형 포함)
- **3부: 인지 · 오도메트리 · 플래닝** (`part3-perception/`, 5장 — `07b` 오도메트리 오차·IMU 융합, `09b` Pure Pursuit·장애물 제동 포락선 포함)
- **4부: SIL/HIL 시뮬레이션과 캡스톤** (`part4-capstone/`, 5장 — `11b` 고장 주입 매트릭스·HIL 경계, `11c` 블랙박스 링 버퍼·CRC-16 포함)
- **실행 예제** (`examples/`):
  - `rover_control.h` — 동적 할당 없는 C99 펌웨어 코어(Anti-windup PID, E-stop, WDT, Pure Pursuit, 안전 정지 포락선, 블랙박스 링 버퍼, CRC-16-CCITT)
  - `test_rover_host.c` — C99 호스트 단위 테스트 (`assert` 6종 스위트)
  - `Makefile` — `make test-host`, `make clean` 지원
  - `robot_sim.py` — 순수 Python 2륜 차동구동 로버 · Anti-windup PID · WDT/E-stop · 장애물 회피 폐루프 시뮬레이터
  - `test_robot_sim.py` — `unittest` 기반 안전·제어 불변식 자동 테스트
  - `viser_rover_demo.py` — 선택적 `viser` 3D 로버·궤적 실시간 시각화
