# NAND에서 AI까지 2 — GPU · NPU · Transformer 가속기 편 (`nand2ai/hw-accel`)

4부작 중 제2권입니다. 제1권 `hw-cpu/`(1부)의 `RV32I` + `custom-0` 하드웨어 계약 위에 **SIMT GPU(+DVI/HDMI)**, **시스톨릭 어레이 NPU**, **미니 트랜스포머 추론**을 쌓아 올립니다.

## 구성

- **서문** (`00-preface.adoc`): 제1권(`hw-cpu/`)과의 계약 경계, 부 번호 안내(`2부·3부·4부`)
- **2부: 프로그램 가능한 병렬 코어(GPU)** (`part2-gpu/`, 11장)
- **3부: NPU와 비전 추론** (`part3-npu/`, 11장)
- **4부: 트랜스포머 추론** (`part4-transformer/`, 10장)
- **부록** (`appendix-accel-exercises.adoc`): 2~4부 `sorry` 연습 문제 16건 인덱스

## 빌드

- 워크스페이스 루트에서 `make render-one BOOK=nand2ai_hw_accel`
