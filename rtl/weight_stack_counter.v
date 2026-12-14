`timescale 1ns / 1ps
//==============================================================
// weight_stack_counter.v
//  헬스 머신 무게추(수직 운동)용 반복 횟수 카운터
//  - fpga_teset.v 의 adxl345_spi_reader / z_filter / seven_segment_display 를 그대로 사용
//  - 원리: 정지 상태 Z값(1 g)을 기준으로 빼서 운동 가속도만 남기고,
//          가속도 -> 속도 -> 높이로 두 번 적분(누적)한다.
//          정지하면 속도를 0으로 리셋(ZUPT)해 오차가 쌓이지 않게 하고,
//          "골짜기 대비 HMIN 이상 올라갔다가, 실제로 내려오고(하강 속도 0.08 m/s 이상)
//           그 뒤 멈추거나 방향을 바꾸거나 완충 지대를 지나면" 1회.
//  v2 (2026-11-06): 꼭대기에서 잠시 멈출 때 1회로 세던 문제 수정
//      - 멈춰 있는 동안 높이 누설을 멈춤, 하강 속도 조건 추가
//  v4 (2026-11-06): 완충 지대(바닥 브레이크 + 0.2 s 조용함) 판정 경로 추가
//  v5 (2026-11-06): 실측 로그 기반 수정 - 정지 폭 4 -> 8 LSB, 0.25 s 조용하면 꼭대기 포함
//                   어디서나 강제 정지, 완충 경로에도 높이 하강 조건 필수
//  (2026-12 주석 정리: 속도 값 주석을 실제 파라미터 값에 맞게 수정, 동작 변경 없음)
//  - 단위 (100 Hz 샘플, 3.9 mg/LSB 기준)
//      a : LSB x 32        v : 1 단위 = 1.196e-5 m/s        p : 1 단위 = 1.196e-7 m
//==============================================================

//////////////////////////////////////////////////////////////
// 1. 알고리즘 (샘플 1개마다 1번 동작)
//////////////////////////////////////////////////////////////
module weight_stack_counter #(
    parameter integer SKIP_N   = 8,      // 필터 초기값 버리기 (샘플 수)
    parameter integer CAL_N    = 128,    // 기준값 평균 (샘플 수, 1.28 s) - 바꾸면 >>>2 도 바꿀 것
    parameter integer REST_LSB = 8,      // 정지 판정 가속도 폭 (약 16 mg)
    parameter integer REST_N   = 20,     // 정지 판정 연속 샘플 (0.2 s)
    parameter integer LK       = 9,      // 누설 적분 (시정수 약 5 s)
    parameter integer TO       = 1000,   // 올라간 뒤 10 s 동안 1회가 안 끝나면 초기화
    parameter integer VREST    = 3345,   // 정지 판정 속도 (0.04 m/s)
    parameter integer VDOWN    = 6691,   // [v2] 내려올 때 최소 속도 (0.08 m/s) - 꼭대기에서 세는 것 방지
    parameter integer FORCE_N  = 25,     // [v5] 0.25 s 조용하면 (꼭대기 포함) 무조건 정지
    parameter integer QSTOP    = 20,     // [v4] 완충: 0.2 s 정도 조용하면 멈춘 것으로 봄
    parameter integer A_TH     = 6       // [v4] 완충: 바닥 브레이크 6 LSB 이상
)(
    input  clk,
    input  reset,
    input  recal,                    // 1클럭 펄스: 기준값 다시 측정 (횟수는 유지)
    input  [1:0] hsel,               // 최소 높이 00:12cm 01:8cm 10:15cm 11:20cm
    input  sample_valid,
    input  signed [15:0] z,
    output reg [7:0] count,
    output reg [7:0] last_cm,        // 마지막 1회의 추정 높이 (cm, 대략값)
    output calibrating,
    output reg resting,
    output up_phase
);
    localparam [1:0] PH_SKIP = 2'd0, PH_CAL = 2'd1, PH_RUN = 2'd2;

    reg [1:0]  phase;
    reg [7:0]  ccnt;
    reg signed [23:0] csum;
    reg signed [23:0] b32;          // 기준값 x 32
    reg        st;                   // 0: 바닥(골짜기 추적)  1: 올라간 상태
    reg signed [39:0] v;
    reg signed [47:0] p, pmax, pval;
    reg signed [39:0] vmin;          // [v2] 올라간 뒤 가장 빠른 하강 속도
    reg [7:0]  q;
    reg [10:0] t;
    reg signed [23:0] acc;
    reg [5:0]  na;
    reg        dec, dec_n;
    
    reg signed [47:0] hmin;
    always @(*) begin
        case (hsel)
            2'd0:    hmin = 48'sd1003685;   // 12 cm
            2'd1:    hmin = 48'sd669123;    //  8 cm
            2'd2:    hmin = 48'sd1254606;   // 15 cm
            default: hmin = 48'sd1672809;   // 20 cm
        endcase
    end

    assign calibrating = (phase != PH_RUN);
    assign up_phase    = st;

    wire signed [23:0] z24 = z;

    // ---- 1샘플 계산용 임시 변수 (blocking) ----
    reg signed [23:0] d, a, abs_a;
    reg signed [39:0] a40, vn, abs_v, vmin_n;
    reg signed [47:0] vn48, pn, pmax_n, pval_n, rise;
    reg signed [63:0] down64, h64;
    reg signed [25:0] b26;
    reg signed [23:0] acc_n, csum_n;
    reg [5:0]  na_n;
    reg [7:0]  qn;
    reg [10:0] t_n;
    reg        rest, turn, st_n;

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            phase <= PH_SKIP; ccnt <= 0; csum <= 0; b32 <= 0;
            st <= 1'b0; v <= 0; p <= 0; pmax <= 0; pval <= 0; vmin <= 0;dec <= 1'b0;
            q <= 0; t <= 0; acc <= 0; na <= 0;
            count <= 8'd0; last_cm <= 8'd0; resting <= 1'b0;
        end else if (recal) begin
            phase <= PH_SKIP; ccnt <= 0; csum <= 0;
            st <= 1'b0; v <= 0; p <= 0; pmax <= 0; pval <= 0; vmin <= 0;dec <= 1'b0;
            q <= 0; t <= 0; acc <= 0; na <= 0; resting <= 1'b0;
        end else if (sample_valid) begin
            case (phase)
            //--------------------------------------------------
            PH_SKIP: begin
                if (ccnt == SKIP_N - 1) begin phase <= PH_CAL; ccnt <= 0; end
                else                          ccnt <= ccnt + 1'b1;
            end
            //--------------------------------------------------
            PH_CAL: begin
                csum_n = csum + z24;
                csum  <= csum_n;
                if (ccnt == CAL_N - 1) begin
                    b32   <= csum_n >>> 2;      // (합 / 128) x 32
                    phase <= PH_RUN;
                end else ccnt <= ccnt + 1'b1;
            end
            //--------------------------------------------------
            default: begin
                // 1) 운동 가속도 (위쪽 +), 센서를 뒤집어 붙이면 부호 자동 반전
                d     = (z24 <<< 5) - b32;
                a     = b32[23] ? -d : d;
                abs_a = a[23] ? -a : a;
                qn    = (abs_a <= REST_LSB * 32) ? ((q == 8'd255) ? q : q + 1'b1) : 8'd0;

                // 2) 누설 적분: 속도
                a40   = a;
                vn    = v + a40 - (v >>> LK);

                // 3) 정지 판정 -> 속도 0 (ZUPT) + 높이 유지, 바닥에서는 기준값 미세 보정
                abs_v = vn[39] ? -vn : vn;
                rest  = (qn >= REST_N) && ((abs_v <= VREST) || (qn >= FORCE_N));
                acc_n = acc; na_n = na; b26 = b32;
                if (rest) begin
                    vn = 0;
                    pn = p;                         // [v2] 멈춰 있는 동안 높이를 줄이지 않음 (꼭대기 정지 대응)
                end else begin
                    vn48 = vn;
                    pn   = p + vn48 - (p >>> LK);   // 움직이는 동안만 누설 적분
                end
                if (rest) begin
                    if (!st) begin
                        acc_n = acc + z24;
                        na_n  = na + 1'b1;
                        if (na_n == 6'd32) begin
                            b26   = (3 * b26 + acc_n) >>> 2;
                            acc_n = 0;
                            na_n  = 0;
                        end
                    end
                end else begin
                    acc_n = 0; na_n = 0;
                end
                turn = v[39] && !vn[39];      // 속도 - -> + : 바닥에서 방향 전환

                // 4) 1회 판정
                st_n = st; pmax_n = pmax; pval_n = pval; t_n = t; vmin_n = vmin;dec_n = dec;
                if (!st) begin
                    if (rest) begin pn = 0; pval_n = 0; end
                    if (pn < pval_n) pval_n = pn;
                    if (pn - pval_n >= hmin) begin
                        st_n = 1'b1; pmax_n = pn; t_n = 0; vmin_n = 0;dec_n = 1'b0;
                    end
                end else begin
                    if (pn > pmax_n) pmax_n = pn;
                    if (vn < vmin_n) vmin_n = vn;
                    if (!rest) t_n = t + 1'b1;          // [v2] 꼭대기에서 멈춘 시간은 제한 시간에 안 셈
                    rise   = pmax_n - pval;
                    down64 = (rise * 19) >>> 5;         // 상승 높이의 약 60 %
                    if ((vmin_n <= -VDOWN) && (a >= A_TH * 32)) dec_n = 1'b1;
                    if ((pn <= pmax_n - down64) && (vmin_n <= -VDOWN)
                        && (rest || turn || (dec_n && (qn >= QSTOP)))) begin
                        if (count != 8'd255) count <= count + 1'b1;
                        h64 = (rise * 201) >>> 24;     // cm 환산
                        last_cm <= (h64 > 255) ? 8'd255 : h64[7:0];
                        st_n = 1'b0; vn = 0; pval_n = pn;
                    end else if (t_n >= TO) begin
                        st_n = 1'b0; vn = 0; pn = 0; pval_n = 0;
                    end
                end

                v <= vn; p <= pn; pmax <= pmax_n; pval <= pval_n; vmin <= vmin_n;dec <= dec_n;
                st <= st_n; t <= t_n; q <= qn;
                acc <= acc_n; na <= na_n; b32 <= b26[23:0];
                resting <= rest;
            end
            endcase
        end
    end
endmodule


//////////////////////////////////////////////////////////////
// 2. Top (Basys3)
//   btnC = reset, btnL = 기준값 다시 측정 (무게추가 바닥에 정지한 상태에서)
//   sw[1:0] = 최소 높이 선택, sw[15] = 7-Segment에 마지막 높이(cm) 표시
//////////////////////////////////////////////////////////////
module weight_stack_top(
    input  clk_100MHz,
    input  reset,
    input  btn_recal,
    input  [1:0] sw_hsel,
    input  sw_show_cm,

    output cs,
    output sck,
    output mosi,
    input  miso,

    output [15:0] led,
    output [6:0] seg,
    output [3:0] an,
    output dp
);
    // ---- 입력 동기화 ----
    reg [1:0] miso_s, recal_s;
    always @(posedge clk_100MHz) begin
        miso_s  <= {miso_s[0], miso};
        recal_s <= {recal_s[0], btn_recal};
    end

    // ---- SPI 리더 (팀 원본) ----
    wire signed [15:0] z_raw;
    wire raw_ready;
    adxl345_spi_reader u_spi (
        .clk_100MHz(clk_100MHz), .reset(reset),
        .cs(cs), .sck(sck), .mosi(mosi), .miso(miso_s[1]),
        .z_data(z_raw), .data_ready(raw_ready)
    );

    // ---- 100 Hz 샘플링 ----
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

    // ---- 4샘플 평균 필터 (팀 원본) ----
    wire signed [15:0] z_filtered;
    wire f_valid;
    z_filter u_filter (
        .clk(clk_100MHz), .reset(reset),
        .din(z_raw), .din_valid(smp_valid),
        .dout(z_filtered), .dout_valid(f_valid)
    );

    // ---- 재보정 버튼: 엣지 + 20 ms 잠금 ----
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

    // ---- [타이밍] 샘플 처리를 8클럭 늦춤 ----
    // 한 샘플의 계산(48비트 누적·비교·곱셈)은 10 ns 안에 끝나지 않으므로,
    // f_valid 후 8클럭 기다렸다가 처리한다. 샘플은 10 ms마다 오므로 그동안
    // 입력과 상태가 변하지 않고, XDC의 multicycle 제약(8클럭)이 이를 타이밍 분석에 알려 준다.
    reg [7:0] fv_dly;
    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) fv_dly <= 8'd0;
        else       fv_dly <= {fv_dly[6:0], f_valid};
    end
    wire sample_go = fv_dly[7];

    // ---- 카운터 ----
    wire [7:0] count, last_cm;
    wire calibrating, resting, up_phase;
    weight_stack_counter u_cnt (
        .clk(clk_100MHz), .reset(reset), .recal(recal_pulse),
        .hsel(sw_hsel), .sample_valid(sample_go), .z(z_filtered),
        .count(count), .last_cm(last_cm),
        .calibrating(calibrating), .resting(resting), .up_phase(up_phase)
    );

    // ---- 센서 데이터 수신 표시 ----
    reg [24:0] alive;
    always @(posedge clk_100MHz or posedge reset) begin
        if (reset)          alive <= 0;
        else if (raw_ready) alive <= 25'h1FF_FFFF;
        else if (alive != 0) alive <= alive - 1'b1;
    end

    assign led[7:0] = count;
    assign led[8]   = calibrating;   // 켜져 있는 동안 무게추를 움직이지 말 것 (약 1.4 s)
    assign led[9]   = resting;
    assign led[10]  = up_phase;
    assign led[14:11] = 4'b0000;
    assign led[15]  = (alive != 0);

    // ---- 7-Segment (팀 원본 모듈): 횟수 또는 마지막 높이 ----
    seven_segment_display u_display (
        .clk_100MHz(clk_100MHz), .reset(reset),
        .count_value(sw_show_cm ? last_cm : count),
        .segment(seg), .anode(an), .decimal_point(dp)
    );
endmodule
