# NAND에서 AI까지 5 — 검증된 2D 고정소수점 SLAM 편 (`nand2ai/slam`)

5부작 중 제5권입니다. 제1~4권의 `RV32I` · GPU(+HDMI) · NPU · 미니 OS · 2륜 자율 로버 계약 위에 **2D 고정소수점 점유 격자 SLAM, 스캔 매칭(CSM/ICP), NPU 루프 클로저, 유계 포즈 그래프 완화**를 쌓아 올립니다.

## 구성

- **서문** (`00-preface.adoc`): 5부작 최종 스택, 기존 3D SLAM 교재와의 차별점, 검증 범위
- **1부: 2D 스캔 계약과 고정소수점 `SE(2)`** (`part1-se2/`, 4장)
- **2부: 점유 격자와 GPU 레이캐스팅** (`part2-mapping/`, 4장)
- **3부: 스캔 매칭과 루프 클로저** (`part3-matching/`, 4장)
- **4부: 포즈 그래프 · 실시간 통합 · 캡스톤** (`part4-graph-capstone/`, 4장)
- **예제 및 테스트** (`examples/`): `slam_core.h`, `test_slam_host.c`, `Makefile`, `slam_sim.py`, `test_slam_sim.py`, `viser_slam_demo.py`

## 빌드 및 테스트

- PDF 빌드: 워크스페이스 루트에서 `make render-one BOOK=nand2ai_slam`
- C99 호스트 테스트: `make -C books/nand2ai/slam/examples test-host`
- Python 시뮬레이터 테스트: `python3 -m unittest discover -s books/nand2ai/slam/examples -p "test_*.py"`
