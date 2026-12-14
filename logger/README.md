# UART 로거

카운터와 똑같이 동작하면서(횟수·LED·7세그먼트 동일), 100 Hz마다 센서값과 카운터 상태를 Basys 3 USB 케이블(UART, 115200 bps)로 PC에 보냅니다. PC에서는 실시간 그래프를 보고 CSV로 저장합니다.

## FPGA
1. 별도 Vivado 프로젝트를 만들고 Design Sources에 `../rtl/fpga_teset.v`, `../rtl/weight_stack_counter.v`, `rtl/adxl_logger.v` 추가
2. Constraints: `constr/adxl_logger_top.xdc` (카운터 핀 + `uart_txd` = A18)
3. Top = `adxl_logger_top` → Generate Bitstream → Program Device

`data/`의 11월 6일 로그는 v4 카운터, 11월 11일 로그는 v5 카운터로 기록했습니다.

## PC
```
pip install pyserial matplotlib numpy
```
```
python pc/adxl_plot.py
```
- 포트는 자동으로 고릅니다. 안 되면 `python pc/adxl_plot.py COM5`처럼 직접 지정
- 그래프 3개: ① Z 원시값/평균값 ② 운동 가속도(m/s², 위 +) ③ 횟수·상승·정지 상태
- 창을 닫으면 `adxl_log_날짜_시간.csv`로 저장
- 저장한 파일 분석: `python pc/adxl_plot.py --csv adxl_log_....csv`

## 전송 형식
한 줄에 `SSSS,RRRR,FFFF,CC,F` (16진수) = 샘플 번호, Z 원시값, 4샘플 평균, 횟수, 상태 {보정 중, 정지, 상승, 0}
