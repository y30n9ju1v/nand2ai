# NAND에서 AI까지 (`nand2ai`)

Lean 4 형식 검증과 MLIR/CIRCT 코드 생성을 통해 NAND 게이트에서 시작해 오픈 표준 **RISC-V(RV32I 핵심 서브셋)** CPU·운영체제, GPU(SIMT), NPU(시스톨릭 어레이·비전 추론), 트랜스포머 추론까지 상향식으로 쌓아 올리는 통합 기술서입니다.

## 구성

- **서문** (`00-preface.adoc`): 전체 로드맵, 코드·증명 표기 기준, 툴체인 구성
- **1부: RISC-V(RV32I) CPU와 운영체제** (`part1-cpu/`, 14장): 불 논리·32비트 ALU·`x0=0` 레지스터 파일·RV32I 핵심 ISA(R/I/S/B/U/J + `custom-0`)·CPU·어셈블러·VM·컴파일러·OS·회고
- **2부: 프로그램 가능한 병렬 코어(GPU)** (`part2-gpu/`, 11장): SIMT 레인·분기 발산·워프 스케줄러·공유 메모리·타일링·멀티코어·커널 컴파일러·에지 검출·DVI/HDMI(TMDS) 디스플레이 출력
- **3부: NPU와 비전 추론** (`part3-npu/`, 11장): MAC·시스톨릭 어레이·NPU ISA·INT8 양자화·컴파일러 확장·이미지 처리·마리오 정책망 추론·오차 전파
- **4부: 트랜스포머 추론** (`part4-transformer/`, 10장): 어텐션·Softmax 근사·LayerNorm·가변 길이 시퀀스·KV 캐시·깊은 오차 전파·컴파일러 결합·미니 트랜스포머 수치 워크스루·1~4부 종합 회고
- **부록** (`appendix-rv32i-and-exercises.adoc`): RV32I 17종 + `custom-0` 치트시트, ABI 레지스터 별칭, `spike`/`riscv-tests` 교차검증, 전권 `sorry` 연습 문제 17건 인덱스

## 빌드 및 검증 상태 안내

- PDF 빌드는 워크스페이스 루트에서 `make render-one BOOK=nand2ai_hw`로 실행합니다.
- 본 원고는 `Lean 4`, `MLIR/CIRCT`, `Verilator`를 사용하는 실습·증명 설계를 다룹니다. 일부 조합·산술 보조 정리는 연습 문제(`sorry`)로 의도적으로 남겨두었습니다.
- 원본 초고: `nand2npu-series` (4부 통합 단행본으로 재구성 및 다이어그램 추가)
