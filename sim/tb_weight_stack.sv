`timescale 1ns/1ps
//==============================================================
// tb_weight_stack.sv  -- weight_stack_counter 검증 (시뮬레이션 전용)
//  stack_vectors.mem : 파이썬 기준 모델이 만든 가상 무게추 데이터 11가지 상황
//                      (필터 출력 z, 매 샘플 후 기대 count / 높이 / 상태)
//  stack_truth.mem   : 각 상황의 실제 반복 횟수
//  - 필터 출력(z_filtered, f_valid)에 직접 값을 넣어(force) 알고리즘만 검사
//  - 매 샘플마다 RTL 결과가 기준 모델과 비트 단위로 같은지 비교
//==============================================================
module tb_weight_stack;
    reg clk = 0;  always #5 clk = ~clk;
    reg reset = 1'b1;
    wire cs, sck, mosi;
    wire [15:0] led;
    wire [6:0] seg; wire [3:0] an; wire dp;

    weight_stack_top dut(
        .clk_100MHz(clk), .reset(reset), .btn_recal(1'b0),
        .sw_hsel(2'b00), .sw_show_cm(1'b0),
        .cs(cs), .sck(sck), .mosi(mosi), .miso(1'b0),
        .led(led), .seg(seg), .an(an), .dp(dp));

    localparam integer MAXV = 131072;
    reg [39:0] vec   [0:MAXV-1];
    reg [7:0]  truth [0:31];
    reg signed [15:0] zin = 0;
    reg fv = 0;

    integer i, errors = 0, scen = -1, nscen = 0, scen_ok = 0;
    integer last_count = 0;
    reg [7:0] exp_cnt, exp_cm;
    reg exp_st;

    task automatic finish_scenario;
        if (scen >= 0) begin
            nscen = nscen + 1;
            if (last_count == truth[scen]) scen_ok = scen_ok + 1;
            $display("  scenario %0d : count = %0d  (실제 반복 %0d)  %0s", scen, last_count, truth[scen],
                     (last_count == truth[scen]) ? "OK" : "<< 실제와 다름");
        end
    endtask

    initial begin
        $readmemh("stack_vectors.mem", vec);
        $readmemh("stack_truth.mem", truth);
        force dut.z_filtered = zin;
        force dut.f_valid    = fv;
        $display("==== weight stack counter verification ====");

        for (i = 0; i < MAXV && vec[i] !== 40'bx; i = i + 1) begin
            if (vec[i][39]) begin                       // 새 상황 시작: reset
                finish_scenario();
                scen = vec[i][36:32];
                @(negedge clk); reset = 1'b1; fv = 0;
                repeat (3) @(negedge clk);
                reset = 1'b0;
                @(negedge clk);
            end
            exp_st  = vec[i][38];
            exp_cm  = vec[i][31:24];
            exp_cnt = vec[i][23:16];

            @(negedge clk); zin = vec[i][15:0]; fv = 1'b1;
            @(negedge clk); fv = 1'b0;
            repeat (12) @(negedge clk);           // top이 8클럭 늦게 처리하므로 기다림

            if (dut.u_cnt.count !== exp_cnt || dut.u_cnt.last_cm !== exp_cm || dut.u_cnt.up_phase !== exp_st) begin
                errors = errors + 1;
                if (errors <= 10)
                    $display("ERROR sample %0d (scenario %0d): count=%0d/%0d  last_cm=%0d/%0d  up=%b/%b  (RTL/모델)",
                             i, scen, dut.u_cnt.count, exp_cnt, dut.u_cnt.last_cm, exp_cm,
                             dut.u_cnt.up_phase, exp_st);
            end
            last_count = dut.u_cnt.count;
        end
        finish_scenario();

        $display("==============================================================");
        $display("SUMMARY samples=%0d scenarios=%0d model_mismatch=%0d scenarios_matching_truth=%0d/%0d",
                 i, nscen, errors, scen_ok, nscen);
        if (errors == 0 && i > 0)
            $display("PASS: RTL matches the reference model on every sample.");
        else
            $display("FAIL: RTL differs from the reference model (see first ERROR lines).");
        $display("==============================================================");
        if (errors != 0 || i == 0) $fatal(1, "WEIGHT STACK VERIFICATION FAILED");
        $finish;
    end
endmodule
