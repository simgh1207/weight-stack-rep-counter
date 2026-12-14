## adxl_logger_top.xdc  --  Basys3 (측정용: weight_stack_top.xdc + USB-UART) (xc7a35tcpg236-1)
## ADXL345: Pmod JA 위 줄  JA1=CS, JA2=SDA(MOSI), JA3=SDO(MISO), JA4=SCL(SCLK), GND, 3V3
## btnC = reset, btnL = 기준값 재측정, SW0~1 = 최소 높이, SW15 = 높이(cm) 표시

set_property -dict { PACKAGE_PIN W5  IOSTANDARD LVCMOS33 } [get_ports clk_100MHz]
create_clock -add -name sys_clk_pin -period 10.00 -waveform {0 5} [get_ports clk_100MHz]

set_property -dict { PACKAGE_PIN U18 IOSTANDARD LVCMOS33 } [get_ports reset]
set_property -dict { PACKAGE_PIN W19 IOSTANDARD LVCMOS33 } [get_ports btn_recal]
set_property -dict { PACKAGE_PIN V17 IOSTANDARD LVCMOS33 } [get_ports {sw_hsel[0]}]
set_property -dict { PACKAGE_PIN V16 IOSTANDARD LVCMOS33 } [get_ports {sw_hsel[1]}]
set_property -dict { PACKAGE_PIN R2  IOSTANDARD LVCMOS33 } [get_ports sw_show_cm]

set_property -dict { PACKAGE_PIN J1  IOSTANDARD LVCMOS33 } [get_ports cs]
set_property -dict { PACKAGE_PIN L2  IOSTANDARD LVCMOS33 } [get_ports mosi]
set_property -dict { PACKAGE_PIN J2  IOSTANDARD LVCMOS33 } [get_ports miso]
set_property -dict { PACKAGE_PIN G2  IOSTANDARD LVCMOS33 } [get_ports sck]

## USB-UART (FPGA -> PC), Basys3 RsTx
set_property -dict { PACKAGE_PIN A18 IOSTANDARD LVCMOS33 } [get_ports uart_txd]

set_property -dict { PACKAGE_PIN U16 IOSTANDARD LVCMOS33 } [get_ports {led[0]}]
set_property -dict { PACKAGE_PIN E19 IOSTANDARD LVCMOS33 } [get_ports {led[1]}]
set_property -dict { PACKAGE_PIN U19 IOSTANDARD LVCMOS33 } [get_ports {led[2]}]
set_property -dict { PACKAGE_PIN V19 IOSTANDARD LVCMOS33 } [get_ports {led[3]}]
set_property -dict { PACKAGE_PIN W18 IOSTANDARD LVCMOS33 } [get_ports {led[4]}]
set_property -dict { PACKAGE_PIN U15 IOSTANDARD LVCMOS33 } [get_ports {led[5]}]
set_property -dict { PACKAGE_PIN U14 IOSTANDARD LVCMOS33 } [get_ports {led[6]}]
set_property -dict { PACKAGE_PIN V14 IOSTANDARD LVCMOS33 } [get_ports {led[7]}]
set_property -dict { PACKAGE_PIN V13 IOSTANDARD LVCMOS33 } [get_ports {led[8]}]
set_property -dict { PACKAGE_PIN V3  IOSTANDARD LVCMOS33 } [get_ports {led[9]}]
set_property -dict { PACKAGE_PIN W3  IOSTANDARD LVCMOS33 } [get_ports {led[10]}]
set_property -dict { PACKAGE_PIN U3  IOSTANDARD LVCMOS33 } [get_ports {led[11]}]
set_property -dict { PACKAGE_PIN P3  IOSTANDARD LVCMOS33 } [get_ports {led[12]}]
set_property -dict { PACKAGE_PIN N3  IOSTANDARD LVCMOS33 } [get_ports {led[13]}]
set_property -dict { PACKAGE_PIN P1  IOSTANDARD LVCMOS33 } [get_ports {led[14]}]
set_property -dict { PACKAGE_PIN L1  IOSTANDARD LVCMOS33 } [get_ports {led[15]}]

set_property -dict { PACKAGE_PIN W7  IOSTANDARD LVCMOS33 } [get_ports {seg[0]}]
set_property -dict { PACKAGE_PIN W6  IOSTANDARD LVCMOS33 } [get_ports {seg[1]}]
set_property -dict { PACKAGE_PIN U8  IOSTANDARD LVCMOS33 } [get_ports {seg[2]}]
set_property -dict { PACKAGE_PIN V8  IOSTANDARD LVCMOS33 } [get_ports {seg[3]}]
set_property -dict { PACKAGE_PIN U5  IOSTANDARD LVCMOS33 } [get_ports {seg[4]}]
set_property -dict { PACKAGE_PIN V5  IOSTANDARD LVCMOS33 } [get_ports {seg[5]}]
set_property -dict { PACKAGE_PIN U7  IOSTANDARD LVCMOS33 } [get_ports {seg[6]}]
set_property -dict { PACKAGE_PIN V7  IOSTANDARD LVCMOS33 } [get_ports dp]
set_property -dict { PACKAGE_PIN U2  IOSTANDARD LVCMOS33 } [get_ports {an[0]}]
set_property -dict { PACKAGE_PIN U4  IOSTANDARD LVCMOS33 } [get_ports {an[1]}]
set_property -dict { PACKAGE_PIN V4  IOSTANDARD LVCMOS33 } [get_ports {an[2]}]
set_property -dict { PACKAGE_PIN W4  IOSTANDARD LVCMOS33 } [get_ports {an[3]}]

set_property CONFIG_VOLTAGE 3.3 [current_design]
set_property CFGBVS VCCO [current_design]
## 보드 단독 동작(플래시 저장)용
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]

## ---- 타이밍: 샘플 계산은 8클럭 안에 끝나면 됨 (샘플 간격 10 ms, 처리 신호를 8클럭 지연) ----
set_multicycle_path -setup 8 -from [get_cells -hierarchical -filter {NAME =~ u_cnt/* && IS_SEQUENTIAL}] -to [get_cells -hierarchical -filter {NAME =~ u_cnt/* && IS_SEQUENTIAL}]
set_multicycle_path -hold  7 -from [get_cells -hierarchical -filter {NAME =~ u_cnt/* && IS_SEQUENTIAL}] -to [get_cells -hierarchical -filter {NAME =~ u_cnt/* && IS_SEQUENTIAL}]
set_multicycle_path -setup 8 -from [get_cells -hierarchical -filter {NAME =~ u_filter/dout_reg* && IS_SEQUENTIAL}] -to [get_cells -hierarchical -filter {NAME =~ u_cnt/* && IS_SEQUENTIAL}]
set_multicycle_path -hold  7 -from [get_cells -hierarchical -filter {NAME =~ u_filter/dout_reg* && IS_SEQUENTIAL}] -to [get_cells -hierarchical -filter {NAME =~ u_cnt/* && IS_SEQUENTIAL}]
