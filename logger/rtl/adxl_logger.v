`timescale 1ns / 1ps
//==============================================================
// adxl_logger.v  --  ADXL345 데이터를 PC로 보내는 측정용 Top (Basys3)
//
//  weight_stack_top 과 동작은 같고(카운트·표시·버튼 동일),
//  여기에 USB-UART(115200 bps)로 100 Hz마다 한 줄씩 PC에 보낸다.
//    한 줄 형식 (16진수, 20글자):  SSSS,RRRR,FFFF,CC,F\n
//      SSSS : 샘플 번호 (0~FFFF, 끊김 확인용)
//      RRRR : Z축 원시값 (z_raw, 부호 있는 16비트)
//      FFFF : 4샘플 평균값 (z_filtered)
//      CC   : 현재 횟수 (count)
//      F    : 상태 비트 {보정중, 정지, 상승상태, 0}
//  PC 쪽은 pc/adxl_plot.py 로 실시간 그래프 + CSV 저장
//
//  필요 파일: fpga_teset.v (SPI/필터/7-Segment), weight_stack_counter.v (카운터)
//==============================================================

//////////////////////////////////////////////////////////////
// UART 송신기 (8N1)
//////////////////////////////////////////////////////////////
module uart_tx #(
    parameter integer CLKS_PER_BIT = 868     // 100 MHz / 115200
)(
    input  clk,
    input  reset,
    input  [7:0] data,
    input  start,            // 1클럭 펄스 (busy=0 일 때만)
    output reg tx,
    output busy
);
    reg [9:0]  shreg;        // {stop, data[7:0], start}
    reg [3:0]  bitn;
    reg [15:0] cnt;
    reg        active;
    assign busy = active;

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            tx <= 1'b1; active <= 1'b0; shreg <= 10'h3FF; bitn <= 0; cnt <= 0;
        end else if (!active) begin
            tx <= 1'b1;
            if (start) begin
                shreg  <= {1'b1, data, 1'b0};
                active <= 1'b1; bitn <= 0; cnt <= 0;
            end
        end else begin
            tx <= shreg[0];
            if (cnt == CLKS_PER_BIT - 1) begin
                cnt   <= 0;
                shreg <= {1'b1, shreg[9:1]};
                if (bitn == 4'd9) active <= 1'b0;
                else              bitn   <= bitn + 1'b1;
            end else cnt <= cnt + 1'b1;
        end
    end
endmodule


//////////////////////////////////////////////////////////////
// Top
//////////////////////////////////////////////////////////////
module adxl_logger_top(
    input  clk_100MHz,
    input  reset,
    input  btn_recal,
    input  [1:0] sw_hsel,
    input  sw_show_cm,

    output cs,
    output sck,
    output mosi,
    input  miso,

    output uart_txd,          // Basys3 USB-UART (PC로)

    output [15:0] led,
    output [6:0] seg,
    output [3:0] an,
    output dp
);
    // ---------------- weight_stack_top 과 동일한 부분 ----------------
    reg [1:0] miso_s, recal_s;
    always @(posedge clk_100MHz) begin
        miso_s  <= {miso_s[0], miso};
        recal_s <= {recal_s[0], btn_recal};
    end

    wire signed [15:0] z_raw;
    wire raw_ready;
    adxl345_spi_reader u_spi (
        .clk_100MHz(clk_100MHz), .reset(reset),
        .cs(cs), .sck(sck), .mosi(mosi), .miso(miso_s[1]),
        .z_data(z_raw), .data_ready(raw_ready)
    );

    localparam [19:0] SAMPLE_DIV = 20'd1_000_000;
    reg  [19:0] smp_cnt;
    reg         smp_due;
    wire        smp_valid = raw_ready & smp_due;
    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) begin
            smp_cnt <= 0; smp_due <= 1'b0;
        end else begin
            if (smp_cnt == SAMPLE_DIV - 1) smp_cnt <= 0;
            else                           smp_cnt <= smp_cnt + 1'b1;
            if (smp_cnt == SAMPLE_DIV - 1) smp_due <= 1'b1;
            else if (smp_valid)            smp_due <= 1'b0;
        end
    end

    wire signed [15:0] z_filtered;
    wire f_valid;
    z_filter u_filter (
        .clk(clk_100MHz), .reset(reset),
        .din(z_raw), .din_valid(smp_valid),
        .dout(z_filtered), .dout_valid(f_valid)
    );

    reg recal_d;
    reg [20:0] lock_cnt;
    reg recal_pulse;
    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) begin
            recal_d <= 1'b0; lock_cnt <= 0; recal_pulse <= 1'b0;
        end else begin
            recal_d     <= recal_s[1];
            recal_pulse <= 1'b0;
            if (lock_cnt != 0) lock_cnt <= lock_cnt - 1'b1;
            else if (recal_s[1] & ~recal_d) begin
                recal_pulse <= 1'b1;
                lock_cnt    <= 21'd2_000_000;
            end
        end
    end

    reg [7:0] fv_dly;
    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) fv_dly <= 8'd0;
        else       fv_dly <= {fv_dly[6:0], f_valid};
    end
    wire sample_go = fv_dly[7];

    wire [7:0] count, last_cm;
    wire calibrating, resting, up_phase;
    weight_stack_counter u_cnt (
        .clk(clk_100MHz), .reset(reset), .recal(recal_pulse),
        .hsel(sw_hsel), .sample_valid(sample_go), .z(z_filtered),
        .count(count), .last_cm(last_cm),
        .calibrating(calibrating), .resting(resting), .up_phase(up_phase)
    );

    reg [24:0] alive;
    always @(posedge clk_100MHz or posedge reset) begin
        if (reset)          alive <= 0;
        else if (raw_ready) alive <= 25'h1FF_FFFF;
        else if (alive != 0) alive <= alive - 1'b1;
    end

    assign led[7:0]   = count;
    assign led[8]     = calibrating;
    assign led[9]     = resting;
    assign led[10]    = up_phase;
    assign led[14:11] = 4'b0000;
    assign led[15]    = (alive != 0);

    seven_segment_display u_display (
        .clk_100MHz(clk_100MHz), .reset(reset),
        .count_value(sw_show_cm ? last_cm : count),
        .segment(seg), .anode(an), .decimal_point(dp)
    );

    // ---------------- UART 로그 ----------------
    // 카운터가 이번 샘플을 처리한 뒤(sample_go 다음 클럭) 값을 잡아서 한 줄 전송
    reg        go_d;
    reg [15:0] seq;
    reg [15:0] l_raw, l_flt, l_seq;
    reg [7:0]  l_cnt;
    reg [3:0]  l_flg;
    reg [4:0]  idx;          // 0~19 : 보낼 글자 번호
    reg        sending;
    reg        tx_start;
    reg [7:0]  tx_data;
    wire       tx_busy;

    uart_tx u_tx (
        .clk(clk_100MHz), .reset(reset),
        .data(tx_data), .start(tx_start),
        .tx(uart_txd), .busy(tx_busy)
    );

    function [7:0] hex;
        input [3:0] n;
        hex = (n < 4'd10) ? (8'h30 + n) : (8'h41 + n - 4'd10);   // '0'~'9', 'A'~'F'
    endfunction

    reg [7:0] ch;
    always @(*) begin
        case (idx)
            5'd0:  ch = hex(l_seq[15:12]);
            5'd1:  ch = hex(l_seq[11:8]);
            5'd2:  ch = hex(l_seq[7:4]);
            5'd3:  ch = hex(l_seq[3:0]);
            5'd4:  ch = 8'h2C;                 // ','
            5'd5:  ch = hex(l_raw[15:12]);
            5'd6:  ch = hex(l_raw[11:8]);
            5'd7:  ch = hex(l_raw[7:4]);
            5'd8:  ch = hex(l_raw[3:0]);
            5'd9:  ch = 8'h2C;
            5'd10: ch = hex(l_flt[15:12]);
            5'd11: ch = hex(l_flt[11:8]);
            5'd12: ch = hex(l_flt[7:4]);
            5'd13: ch = hex(l_flt[3:0]);
            5'd14: ch = 8'h2C;
            5'd15: ch = hex(l_cnt[7:4]);
            5'd16: ch = hex(l_cnt[3:0]);
            5'd17: ch = 8'h2C;
            5'd18: ch = hex(l_flg);
            default: ch = 8'h0A;               // '\n'
        endcase
    end

    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) begin
            go_d <= 1'b0; seq <= 0; sending <= 1'b0; idx <= 0;
            tx_start <= 1'b0; tx_data <= 8'h00;
            l_raw <= 0; l_flt <= 0; l_seq <= 0; l_cnt <= 0; l_flg <= 0;
        end else begin
            go_d     <= sample_go;
            tx_start <= 1'b0;
            if (go_d && !sending) begin           // 새 샘플: 값 잡기
                l_seq   <= seq;
                l_raw   <= z_raw;
                l_flt   <= z_filtered;
                l_cnt   <= count;
                l_flg   <= {calibrating, resting, up_phase, 1'b0};
                seq     <= seq + 1'b1;
                idx     <= 0;
                sending <= 1'b1;
            end else if (sending && !tx_busy && !tx_start) begin
                tx_data  <= ch;
                tx_start <= 1'b1;
                if (idx == 5'd19) sending <= 1'b0;
                else              idx     <= idx + 1'b1;
            end
        end
    end
endmodule
