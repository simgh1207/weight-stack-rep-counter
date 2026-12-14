`timescale 1ns / 1ps
//==============================================================
// ADXL345 기반 운동 횟수 카운터 (수정본)
//  - adxl345_spi_reader : SPI Mode 3 (CPOL=1, CPHA=1), 1MHz, 단일 100MHz 클럭 도메인
//  - z_filter           : 4샘플 이동평균 (노이즈 제거)
//  - motion_detector    : 4단계 FSM (히스테리시스 + 중도 포기 처리)
//  - exercise_counter_top : 캘리브레이션 버튼 + 카운터
//
//  [실센서 대응 수정 - 2026.11]  (표시: // [FIX])
//   1) 샘플링 100Hz : SPI는 약 36kHz로 읽지만 ADXL345 출력은 100Hz이므로
//                     10ms마다 1개만 필터에 넣음 -> 4샘플 평균 = 40ms 평균
//   2) 방향 자동 판별 : hold_val < save_val 인 운동(Z가 내려갔다 올라옴)도 카운트
//   3) 캘리브레이션 보호 : save/hold 버튼을 둘 다 누르고, 두 값 차이가
//                         MIN_SPAN(64 = 약 0.25g) 이상일 때만 카운트
//   4) 버튼으로 기준값을 다시 저장하면 FSM을 READY로 초기화
//==============================================================

//////////////////////////////////////////////////////////////
// 1. ADXL345 SPI 리더
//////////////////////////////////////////////////////////////
module adxl345_spi_reader #(
    parameter CLK_DIV    = 50,      // 100MHz / 50 = 2MHz tick -> SCK 1MHz (tick = SCK 반주기)
    parameter WAIT_TICKS = 40000    // 전원 인가 후 약 20ms 대기
)(
    input  clk_100MHz,
    input  reset,

    output reg cs,
    output reg sck,
    output reg mosi,
    input  miso,                    // 반드시 top에서 동기화해서 넣을 것

    output reg signed [15:0] z_data,
    output reg data_ready           // 새 데이터 확정 시 1클럭 펄스
);

    // ---- 반주기 tick 생성 ----
    reg [7:0] div_cnt;
    wire tick = (div_cnt == CLK_DIV - 1);

    always @(posedge clk_100MHz or posedge reset) begin
        if (reset)     div_cnt <= 0;
        else if (tick) div_cnt <= 0;
        else           div_cnt <= div_cnt + 1'b1;
    end

    // ---- 상태 정의 ----
    localparam S_WAIT  = 3'd0;  // 전원 안정화 대기
    localparam S_LOAD  = 3'd1;  // 전송할 명령 준비
    localparam S_CSLOW = 3'd2;  // CS 내린 후 setup
    localparam S_XFER  = 3'd3;  // 비트 송수신
    localparam S_END   = 3'd4;  // CS 올리고 결과 확정
    localparam S_GAP   = 3'd5;  // CS 고전위 유지 시간

    // ---- 명령 순서 ----
    localparam STEP_FMT   = 2'd0;  // DATA_FORMAT
    localparam STEP_PWR   = 2'd1;  // POWER_CTL
    localparam STEP_READ  = 2'd2;  // DATAZ0/Z1 연속 읽기

    reg [2:0]  state;
    reg [1:0]  step;
    reg [15:0] wait_cnt;
    reg [2:0]  gap_cnt;
    reg [5:0]  bit_cnt;     // 지금까지 보낸 상승엣지 수
    reg [5:0]  total_bits;  // 이번 전송 총 비트 수 (쓰기 16, 읽기 24)
    reg [23:0] tx_sr;
    reg [15:0] rx_sr;

    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) begin
            cs         <= 1'b1;
            sck        <= 1'b1;     // CPOL=1 : idle high
            mosi       <= 1'b0;
            state      <= S_WAIT;
            step       <= STEP_FMT;
            wait_cnt   <= 0;
            gap_cnt    <= 0;
            bit_cnt    <= 0;
            total_bits <= 0;
            tx_sr      <= 0;
            rx_sr      <= 0;
            z_data     <= 0;
            data_ready <= 1'b0;
        end else begin
            data_ready <= 1'b0;     // 기본값: 펄스

            if (tick) begin
                case (state)
                    //------------------------------------------
                    S_WAIT: begin
                        if (wait_cnt == WAIT_TICKS) state <= S_LOAD;
                        else                        wait_cnt <= wait_cnt + 1'b1;
                    end

                    //------------------------------------------
                    S_LOAD: begin
                        case (step)
                            // 쓰기: [0][0][addr6] + data  (총 16비트)
                            STEP_FMT: begin
                                tx_sr      <= {8'h31, 8'h0B, 8'h00}; // ±16g, Full Res, 4선 SPI
                                total_bits <= 6'd16;
                            end
                            STEP_PWR: begin
                                tx_sr      <= {8'h2D, 8'h08, 8'h00}; // Measure 모드
                                total_bits <= 6'd16;
                            end
                            // 읽기: R(0x80) | MB(0x40) | 0x36(DATAZ0) = 0xF6, 이후 16클럭
                            default: begin
                                tx_sr      <= {8'hF6, 8'h00, 8'h00};
                                total_bits <= 6'd24;
                            end
                        endcase
                        bit_cnt <= 0;
                        cs      <= 1'b0;
                        state   <= S_CSLOW;
                    end

                    //------------------------------------------
                    S_CSLOW: state <= S_XFER;

                    //------------------------------------------
                    // Mode 3: SCK 하강엣지에서 MOSI 변경, 상승엣지에서 MISO 샘플링
                    S_XFER: begin
                        if (sck == 1'b1) begin
                            // 하강엣지
                            sck   <= 1'b0;
                            mosi  <= tx_sr[23];
                            tx_sr <= {tx_sr[22:0], 1'b0};
                        end else begin
                            // 상승엣지
                            sck <= 1'b1;
                            if (step == STEP_READ && bit_cnt >= 6'd8)
                                rx_sr <= {rx_sr[14:0], miso};
                            bit_cnt <= bit_cnt + 1'b1;
                            if (bit_cnt == total_bits - 1'b1)
                                state <= S_END;
                        end
                    end

                    //------------------------------------------
                    S_END: begin
                        cs      <= 1'b1;
                        mosi    <= 1'b0;
                        gap_cnt <= 0;
                        state   <= S_GAP;
                        if (step == STEP_READ) begin
                            // DATAZ0(하위)가 먼저 오므로 바이트 스왑
                            z_data     <= {rx_sr[7:0], rx_sr[15:8]};
                            data_ready <= 1'b1;
                        end
                    end

                    //------------------------------------------
                    S_GAP: begin
                        if (gap_cnt == 3'd3) begin
                            if (step != STEP_READ) step <= step + 1'b1;
                            state <= S_LOAD;
                        end else begin
                            gap_cnt <= gap_cnt + 1'b1;
                        end
                    end

                    default: state <= S_WAIT;
                endcase
            end
        end
    end
endmodule


//////////////////////////////////////////////////////////////
// 2. 4샘플 이동평균 필터
//////////////////////////////////////////////////////////////
module z_filter(
    input  clk,
    input  reset,
    input  signed [15:0] din,
    input  din_valid,
    output reg signed [15:0] dout,
    output reg dout_valid
);
    reg signed [15:0] s0, s1, s2;
    wire signed [17:0] sum = din + s0 + s1 + s2;

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            s0 <= 0; s1 <= 0; s2 <= 0;
            dout <= 0;
            dout_valid <= 1'b0;
        end else begin
            dout_valid <= 1'b0;
            if (din_valid) begin
                s0 <= din;
                s1 <= s0;
                s2 <= s1;
                dout <= sum[17:2];      // 합 / 4
                dout_valid <= 1'b1;
            end
        end
    end
endmodule


//////////////////////////////////////////////////////////////
// 3. 동작 판별 FSM
//   hold_val > save_val : Z값이 올라갔다 내려오는 운동
//   hold_val < save_val : Z값이 내려갔다 올라오는 운동 (부호 반전해서 같은 FSM 사용) // [FIX]
//////////////////////////////////////////////////////////////
module motion_detector #(
    parameter signed [15:0] HYST = 16'sd16   // 노이즈 방지용 여유폭
)(
    input clk,
    input reset,
    input enable,                        // [FIX] 0이면 READY 유지 (캘리브레이션 전/변경 시)
    input sample_valid,                  // 새 (필터링된) 샘플이 들어온 클럭에 1
    input signed [15:0] sensor_data,
    input signed [15:0] save_val,        // 시작(대기) 위치 기준값
    input signed [15:0] hold_val,        // 목표(정점) 위치 기준값
    output count_trigger                 // 1회 완료 시 1클럭 펄스
);
    localparam S_READY  = 2'b00;
    localparam S_MOVE   = 2'b01;
    localparam S_RETURN = 2'b10;
    localparam S_COUNT  = 2'b11;

    reg [1:0] state;

    // [FIX] 방향 판별 후 17비트로 확장, 내려가는 운동이면 부호 반전
    wire dir_up = (hold_val > save_val);
    wire signed [16:0] s_x  = sensor_data;
    wire signed [16:0] sv_x = save_val;
    wire signed [16:0] hv_x = hold_val;
    wire signed [16:0] hy_x = HYST;
    wire signed [16:0] s_d  = dir_up ? s_x  : -s_x;
    wire signed [16:0] sv_d = dir_up ? sv_x : -sv_x;
    wire signed [16:0] hv_d = dir_up ? hv_x : -hv_x;

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            state <= S_READY;
        end else if (!enable) begin
            state <= S_READY;            // [FIX]
        end else if (state == S_COUNT) begin
            state <= S_READY;            // 카운트 후 1클럭 뒤 대기로 복귀
        end else if (sample_valid) begin
            case (state)
                S_READY:
                    if (s_d > sv_d + hy_x)
                        state <= S_MOVE;
                S_MOVE:
                    if (s_d >= hv_d)
                        state <= S_RETURN;                 // 정점 도달
                    else if (s_d < sv_d)
                        state <= S_READY;                  // 정점 못 찍고 복귀 -> 무효
                S_RETURN:
                    if (s_d < sv_d)
                        state <= S_COUNT;                  // 정상 1회 완료
                default: state <= S_READY;
            endcase
        end
    end

    assign count_trigger = (state == S_COUNT);
endmodule


//////////////////////////////////////////////////////////////
// 4. Top
//   btn_save : 시작 자세에서 누르면 save_val 저장
//   btn_hold : 정점 자세에서 누르면 hold_val 저장
//////////////////////////////////////////////////////////////
module exercise_counter_top(
    input  clk_100MHz,
    input  reset,
    input  btn_save,
    input  btn_hold,

    output cs,
    output sck,
    output mosi,
    input  miso,

    output reg [7:0] count,

    output [6:0] seg,
    output [3:0] an,
    output dp
);
    wire signed [15:0] z_filtered;   // 포트가 아니라 내부 wire
    // ---- 외부 입력 동기화 (2단 FF) ----
    reg [1:0] miso_s, save_s, hold_s;
    always @(posedge clk_100MHz) begin
        miso_s <= {miso_s[0], miso};
        save_s <= {save_s[0], btn_save};
        hold_s <= {hold_s[0], btn_hold};
    end

    // ---- SPI 리더 ----
    wire signed [15:0] z_raw;
    wire raw_ready;

    adxl345_spi_reader u_spi (
        .clk_100MHz(clk_100MHz), .reset(reset),
        .cs(cs), .sck(sck), .mosi(mosi), .miso(miso_s[1]),
        .z_data(z_raw), .data_ready(raw_ready)
    );

    // ---- [FIX] 100Hz 샘플링 : 10ms마다 다음 raw 샘플 1개만 필터로 ----
    localparam [19:0] SAMPLE_DIV = 20'd1_000_000;   // 100MHz / 1,000,000 = 100Hz
    reg  [19:0] smp_cnt;
    reg         smp_due;
    wire        smp_valid = raw_ready & smp_due;

    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) begin
            smp_cnt <= 0;
            smp_due <= 1'b0;
        end else begin
            if (smp_cnt == SAMPLE_DIV - 1) smp_cnt <= 0;
            else                           smp_cnt <= smp_cnt + 1'b1;

            if (smp_cnt == SAMPLE_DIV - 1) smp_due <= 1'b1;
            else if (smp_valid)            smp_due <= 1'b0;
        end
    end

    // ---- 필터 ----
    wire f_valid;
    z_filter u_filter (
        .clk(clk_100MHz), .reset(reset),
        .din(z_raw), .din_valid(smp_valid),            // [FIX] raw_ready -> smp_valid
        .dout(z_filtered), .dout_valid(f_valid)
    );

    // ---- 버튼 엣지 + 락아웃(약 20ms) 으로 캘리브레이션 ----
    reg save_d, hold_d;
    reg [20:0] lock_cnt;
    reg signed [15:0] save_val, hold_val;
    reg save_set, hold_set;       // [FIX] 버튼으로 저장했는지
    reg cal_change;               // [FIX] 기준값이 바뀐 클럭에 1

    wire save_pulse = save_s[1] & ~save_d;
    wire hold_pulse = hold_s[1] & ~hold_d;

    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) begin
            save_d   <= 0;
            hold_d   <= 0;
            lock_cnt <= 0;
            save_val <= 16'sd0;
            hold_val <= 16'sd256;     // 기본값 (필요시 변경)
            save_set <= 1'b0;
            hold_set <= 1'b0;
            cal_change <= 1'b0;
        end else begin
            save_d <= save_s[1];
            hold_d <= hold_s[1];
            cal_change <= 1'b0;
            if (lock_cnt != 0) begin
                lock_cnt <= lock_cnt - 1'b1;
            end else if (save_pulse) begin
                save_val <= z_filtered;
                save_set <= 1'b1;
                cal_change <= 1'b1;
                lock_cnt <= 21'd2_000_000;
            end else if (hold_pulse) begin
                hold_val <= z_filtered;
                hold_set <= 1'b1;
                cal_change <= 1'b1;
                lock_cnt <= 21'd2_000_000;
            end
        end
    end

    // ---- [FIX] 캘리브레이션 유효성 : 둘 다 저장 + 차이 >= MIN_SPAN ----
    localparam signed [16:0] MIN_SPAN = 17'sd64;    // 약 0.25g (3.9mg/LSB)
    wire signed [16:0] save_x = save_val;
    wire signed [16:0] hold_x = hold_val;
    wire signed [16:0] span   = hold_x - save_x;
    wire signed [16:0] span_abs = span[16] ? -span : span;
    wire cal_valid  = save_set & hold_set & (span_abs >= MIN_SPAN);
    wire fsm_enable = cal_valid & ~cal_change;

    // ---- 동작 판별 + 횟수 ----
    wire count_trigger;
    motion_detector u_motion (
        .clk(clk_100MHz), .reset(reset),
        .enable(fsm_enable),                            // [FIX]
        .sample_valid(f_valid),
        .sensor_data(z_filtered),
        .save_val(save_val), .hold_val(hold_val),
        .count_trigger(count_trigger)
    );

    always @(posedge clk_100MHz or posedge reset) begin
        if (reset)              count <= 8'd0;
        else if (count_trigger) count <= count + 1'b1;
    end

    seven_segment_display u_display (
        .clk_100MHz(clk_100MHz),
        .reset(reset),
        .count_value(count),
        .segment(seg),
        .anode(an),
        .decimal_point(dp)
    );
endmodule


module binary_to_bcd(
    input  [7:0] binary_value,
    output reg [3:0] hundreds_digit,
    output reg [3:0] tens_digit,
    output reg [3:0] ones_digit
);
    reg [19:0] shift_register;
    integer shift_index;

    always @(*) begin
        shift_register = 20'd0;
        shift_register[7:0] = binary_value;
        for (shift_index = 0; shift_index < 8; shift_index = shift_index + 1) begin
            if (shift_register[11:8] >= 4'd5)
                shift_register[11:8] = shift_register[11:8] + 4'd3;
            if (shift_register[15:12] >= 4'd5)
                shift_register[15:12] = shift_register[15:12] + 4'd3;
            if (shift_register[19:16] >= 4'd5)
                shift_register[19:16] = shift_register[19:16] + 4'd3;
            shift_register = shift_register << 1;
        end
        ones_digit     = shift_register[11:8];
        tens_digit     = shift_register[15:12];
        hundreds_digit = shift_register[19:16];
    end
endmodule


module seven_segment_decoder(
    input  [3:0] digit_value,
    input  blank_digit,
    output reg [6:0] segment_pattern
);
    always @(*) begin
        if (blank_digit) begin
            segment_pattern = 7'b1111111;
        end else begin
            case (digit_value)
                4'd0:    segment_pattern = 7'b1000000;
                4'd1:    segment_pattern = 7'b1111001;
                4'd2:    segment_pattern = 7'b0100100;
                4'd3:    segment_pattern = 7'b0110000;
                4'd4:    segment_pattern = 7'b0011001;
                4'd5:    segment_pattern = 7'b0010010;
                4'd6:    segment_pattern = 7'b0000010;
                4'd7:    segment_pattern = 7'b1111000;
                4'd8:    segment_pattern = 7'b0000000;
                4'd9:    segment_pattern = 7'b0010000;
                default: segment_pattern = 7'b1111111;
            endcase
        end
    end
endmodule


module seven_segment_display #(
    parameter REFRESH_COUNTER_WIDTH = 18
)(
    input  clk_100MHz,
    input  reset,
    input  [7:0] count_value,
    output reg [6:0] segment,
    output reg [3:0] anode,
    output decimal_point
);
    assign decimal_point = 1'b1;

    wire [3:0] hundreds_digit;
    wire [3:0] tens_digit;
    wire [3:0] ones_digit;

    binary_to_bcd u_binary_to_bcd (
        .binary_value(count_value),
        .hundreds_digit(hundreds_digit),
        .tens_digit(tens_digit),
        .ones_digit(ones_digit)
    );

    reg [REFRESH_COUNTER_WIDTH-1:0] refresh_counter;
    wire [1:0] digit_select = refresh_counter[REFRESH_COUNTER_WIDTH-1:REFRESH_COUNTER_WIDTH-2];

    always @(posedge clk_100MHz or posedge reset) begin
        if (reset) refresh_counter <= 0;
        else       refresh_counter <= refresh_counter + 1'b1;
    end

    reg [3:0] selected_digit;
    reg blank_selected_digit;

    always @(*) begin
        selected_digit       = 4'd0;
        blank_selected_digit = 1'b1;
        anode                = 4'b1111;
        case (digit_select)
            2'd0: begin
                selected_digit       = ones_digit;
                blank_selected_digit = 1'b0;
                anode                = 4'b1110;
            end
            2'd1: begin
                selected_digit = tens_digit;
                if (hundreds_digit == 4'd0 && tens_digit == 4'd0)
                    blank_selected_digit = 1'b1;
                else
                    blank_selected_digit = 1'b0;
                anode = 4'b1101;
            end
            2'd2: begin
                selected_digit = hundreds_digit;
                if (hundreds_digit == 4'd0)
                    blank_selected_digit = 1'b1;
                else
                    blank_selected_digit = 1'b0;
                anode = 4'b1011;
            end
            default: begin
                selected_digit       = 4'd0;
                blank_selected_digit = 1'b1;
                anode                = 4'b0111;
            end
        endcase
    end

    wire [6:0] decoded_segment;

    seven_segment_decoder u_seven_segment_decoder (
        .digit_value(selected_digit),
        .blank_digit(blank_selected_digit),
        .segment_pattern(decoded_segment)
    );

    always @(*) begin
        segment = decoded_segment;
    end
endmodule
