# 헬스 머신 무게추 반복 횟수 카운터 (Basys 3 FPGA + ADXL345)

**무게추에 얹은 가속도 센서 하나로, FPGA가 운동 횟수를 실시간으로 셉니다. 연속 28회 왕복 중 23회를 맞게 셌고, 꼭대기에서 잘못 센 경우는 0회입니다.**

> Rep counter for a gym weight stack on a Basys 3 (Artix-7) FPGA. The ADXL345 Z-axis acceleration is double-integrated in fixed-point RTL with zero-velocity updates (ZUPT), and a state machine counts one rep per lift-and-return. Tuned over five versions with real sensor logs from a custom UART logger.

기초전자회로실험2 팀 프로젝트 · 2026.09–2026.11 · Verilog · Vivado · Python

<!-- 시연 영상: 10초 영상을 찍은 뒤 아래 줄의 주석을 풀고 링크를 넣으세요
[![시연 영상](figures/demo_thumbnail.jpg)](https://youtu.be/영상주소)
-->

## 시스템 구조

무게추는 레일을 따라 수직으로만 움직여 기울기 신호가 없습니다. 그래서 Z축 가속도를 두 번 적분해 높이를 추정하고, "충분히 올라갔다가 내려왔는가"로 1회를 판정합니다. 센서 읽기부터 판정까지 모두 FPGA 안에서 돌아갑니다.

```mermaid
flowchart LR
    A["ADXL345<br/>Z축 100 Hz<br/>SPI (Pmod JA)"] --> B["4샘플<br/>이동 평균"]
    B --> C["기준값 제거<br/>정지 128샘플 평균 (1 g)"]
    C --> D["이중 적분 + ZUPT<br/>가속도 → 속도 → 높이"]
    D --> E["1회 판정<br/>상태기계"]
    E --> F["7세그먼트 · LED"]
    A -. "UART 115200 bps<br/>(측정용 로거)" .-> G["PC<br/>실시간 그래프 · CSV"]
```

## 신호: 원신호 → 필터

![원신호와 필터 후 신호](figures/signal_raw_filtered.png)

- **원신호**: 가만히 있어도 중력 때문에 약 −262 LSB(1 LSB ≈ 3.9 mg)가 나오고, 1회 동작은 그 위에 들 때 한 번, 내릴 때 한 번 출렁임으로 나타납니다.
- **필터**: 4샘플 이동 평균(지연 약 15 ms)으로 정지 잡음이 표준편차 2.6 → 1.1 LSB로 줄어듭니다(로그 전체 정지 구간 기준, 그래프는 2초 구간).
- **적분**: 가속도를 그냥 두 번 적분하면 53초 만에 −26 m로 흘러갑니다. 멈출 때마다 속도를 0으로 되돌리는 ZUPT를 넣으면 0–57 cm 안에 머뭅니다.

![그냥 적분과 ZUPT 비교](figures/zupt_vs_naive.png)

**1회 판정 조건 (v5)** — 세 가지를 차례로 만족하면 1회:
1. 바닥 대비 최소 높이(기본 12 cm, 스위치로 8/15/20 cm) 이상 상승
2. 올라간 높이의 60 % 이상 하강 + 하강 속도 0.08 m/s 도달
3. 정지, 방향 전환, 또는 완충 지대(바닥에서 위쪽 제동 ≥ 6 LSB + 0.2 s 조용함) 중 하나

## 결과

![v4와 v5의 카운트 시점 비교](figures/v4_vs_v5_count_timing.png)

| 시험 | 실제 | 센 횟수 | 오검출 | 놓침 | 근거 |
|---|---|---|---|---|---|
| v4 손 시험 (꼭대기에서 3–4 s 정지) | 12 | 11 | 9 (꼭대기에서 셈) | 1 | `data/adxl_log_20261106_210344.csv` |
| **v5 연속 왕복 (높이·속도 변화)** | **28** | **23** | **0** | 5 | `data/adxl_log_20261111_124844.csv` |

| 검증 항목 | 값 | 근거 |
|---|---|---|
| RTL ↔ Python 기준 모델 | 69,187샘플 전부 비트 단위 일치 | `sim/results/simulate.log` |
| 시뮬레이션 시나리오 정답 | 16개 중 12개 | `sim/results/simulate.log` |
| 타이밍 (100 MHz) | WNS +2.911 ns, 실패 경로 0 | `reports/timing_summary_routed.rpt` |
| 자원 사용 | LUT 1,744 (8.4 %) · FF 610 (1.5 %) · DSP 0 · BRAM 0 | `reports/utilization_placed.rpt` |

높이는 모두 가속도를 적분해 계산한 추정값이며, 자로 직접 재지는 않았습니다. 놓친 5회는 모두 추정 높이 11–17 cm, 최고 속도 0.29–0.39 m/s인 낮고 느린 동작이었습니다. 가속도만으로는 아주 느린 등속 운동과 정지를 구분할 수 없어서, 근본 해결책은 초음파·ToF 거리 센서를 함께 쓰는 것입니다.

## 내 역할

- **GyuHwan Sim**: 적분 로직(가속도 → 속도 → 높이, ZUPT·누설 적분)과 FSM 구현, 유선 v1–v5(`weight_stack_counter`)의 1회 판정 조건 개선, 타이밍 제약, UART 로거와 PC 분석 도구 제작, 실측 기반 검증, 발표에서 이중 적분 파트 설명
- **팀**: SPI 리더·필터·7세그먼트 원본 모듈(`rtl/fpga_teset.v`). 최종보고서 역할 분담: 박규민 — 최종본의 학습형 카운팅 로직·FSM, 김성욱 — ESP32 무선통신 (최종본은 이 저장소에 포함하지 않음)

### 가장 어려웠던 문제: 꼭대기 오카운트
- v4 손 시험에서 11회 중 9회가 무게추를 내리기 전에 카운트됐습니다.
- 감으로 상수를 바꾸는 대신 UART 로거를 만들어 실측 로그를 받았고, 같은 로그를 Python 기준 모델에 재생해 하드웨어와 100 % 일치함을 확인했습니다. RTL이 아니라 **알고리즘 문제**로 좁혔습니다.
- 원인: 들어 올린 뒤 감속 구간의 적분 오차로 속도가 약 −0.1 m/s에 머물러 정지 문턱(0.04 m/s)을 못 넘었고, 높이가 꼭대기에서 흘러내리며 판정이 발동했습니다. 정지 잡음(표준편차 약 2.6 LSB)에 비해 정지 폭 ±4 LSB가 너무 좁았습니다.

![정지 중 잡음 분포](figures/rest_noise_histogram.png)

- 해결(v5): 정지 폭 ±8 LSB, 0.25 s 조용하면 어디서나 강제 정지, 완충 경로에도 높이 하강 필수 → 꼭대기 카운트 0회.
- 그 밖에: 타이밍 위반은 8클럭 지연 + multicycle 제약(setup 8 / hold 7)으로, 로그의 0/−1 고정 구간(1,062샘플)으로 점퍼선 접촉 불량(MISO/CS)을 찾아냈습니다.

## 개선 과정

| 날짜 | 버전 | 내용 |
|---|---|---|
| 11.04 | v1 | RTL 작성, 시뮬레이션 PASS |
| 11.06 | — | 타이밍 실패 → 8클럭 지연 + multicycle |
| 11.06 | v2–v4 | 책상 시험 반복: 꼭대기 카운트 → 너무 엄격 → 완화 → 완충 지대 추가 |
| 11.06 | 로거 | UART 로거 제작, 실측 로그로 원인 규명 |
| 11.06 | v5 | 실측 기반 수정 (정지 폭 ±4 → ±8 LSB, 0.25 s 강제 정지, 완충 경로에 높이 하강 필수) |
| 11.11 | v5 | 2차 실측: 연속 28회 왕복 중 23회 검출 |

## 폴더 구성

| 폴더 | 내용 |
|---|---|
| `rtl/weight_stack_counter.v` | 카운터 알고리즘 (`weight_stack_counter`) + 탑 모듈 (`weight_stack_top`) — v5 |
| `rtl/fpga_teset.v` | 팀 원본 모듈: `adxl345_spi_reader`, `z_filter`, `seven_segment_display` 등 |
| `constr/` | Basys 3 핀 배치 + multicycle 타이밍 제약 |
| `sim/` | 테스트벤치, Python 기준 모델이 만든 입력·기대값 벡터, 시뮬레이션 결과 |
| `logger/` | UART 로거 (FPGA 쪽 `adxl_logger_top` + PC 쪽 실시간 그래프·CSV 저장) |
| `data/` | 실측 로그 3개 (CSV) |
| `analysis/` | 로그로 높이를 재구성하고 README 그래프를 만드는 스크립트 |
| `reports/` | Vivado 배치·배선 후 타이밍·자원 보고서 |

## 재현 방법

**보드 (Vivado 2025.2, xc7a35tcpg236-1)**
1. Design Sources: `rtl/weight_stack_counter.v`, `rtl/fpga_teset.v` → Top = `weight_stack_top`
2. Constraints: `constr/weight_stack_top.xdc`
3. Generate Bitstream → Program Device

**시뮬레이션**
1. Simulation Sources: `sim/tb_weight_stack.sv`, `sim/stack_vectors.mem`, `sim/stack_truth.mem` → Sim Top = `tb_weight_stack`
2. Run Behavioral Simulation → `run all`

**그래프 다시 만들기**
```
pip install numpy pandas scipy matplotlib
```
```
python analysis/make_figs.py
```

## 보드 조작

| 입력·출력 | 기능 |
|---|---|
| btnC | 전체 리셋 |
| btnL | 기준값 다시 측정 (횟수 유지) |
| SW1–0 | 최소 높이 12 / 8 / 15 / 20 cm |
| SW15 | 7세그먼트에 마지막 1회 높이(cm) 표시 |
| LD0–7 | 횟수 (2진수) |
| LD8 / LD9 / LD10 / LD15 | 보정 중 / 정지 / 상승 상태 / 센서 수신 |
| Pmod JA | JA1 CS · JA2 SDA(MOSI) · JA3 SDO(MISO) · JA4 SCL · GND · 3V3 |
