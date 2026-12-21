# NAND에서 AI까지 — 자율 로봇 제어 편 (`nand2ai/robotics`)

제1권(`hw/`)의 검증된 `RV32I` · GPU(+HDMI) · NPU 실리콘과 제2권(`sw/`)의 미니 커널 · 드라이버 위에 **탁상용 2륜 차동구동 소형 자율 주행 로버**를 올리는 제3권입니다.

## 구성

- **서문** (`00-preface.adoc`): 2륜 자율 로버 사양, 3부작 아키텍처, 범위 경계
- **1부: 로봇 주변장치와 안전 계약** (`part1-peripherals/`, 3장)
- **2부: 실시간 제어와 Fail-safe 커널** (`part2-control/`, 3장)
- **3부: 인지 · 오도메트리 · 플래닝** (`part3-perception/`, 3장)
- **4부: SIL/HIL 시뮬레이션과 캡스톤** (`part4-capstone/`, 3장)
- **실행 예제** (`examples/`):
  - `robot_sim.py` — 순수 Python 2륜 차동구동 로버 · Anti-windup PID · WDT/E-stop · 장애물 회피 폐루프 시뮬레이터
  - `test_robot_sim.py` — `unittest` 기반 안전·제어 불변식 자동 테스트
  - `viser_rover_demo.py` — 선택적 `viser` 3D 로버·궤적 실시간 시각화
