// ============================================================================
// tb_tmr_voter_watchdog.v
// 중앙 장치 OBS(OBC) FPGA 하드웨어 회로 자동 검증 테스트벤치
// ============================================================================
//
// 실행 방법 (Icarus Verilog):
//   iverilog -o voter_sim tmr_voter_watchdog.v tb_tmr_voter_watchdog.v && vvp voter_sim
// ============================================================================

`timescale 1ns / 1ps

module tb_tmr_voter_watchdog;

    // 빠른 시뮬레이션을 위해 워치독 8클럭, 재부팅 12클럭으로 축소 파라미터 설정
    localparam integer WD_CYC = 8;
    localparam integer RB_CYC = 12;

    reg               clk;
    reg               sys_rst_n;
    reg               cmd_start_countdown;
    reg               cmd_liftoff;
    reg               cmd_stage_sep;
    reg signed [15:0] cpu1_cmd;
    reg signed [15:0] cpu2_cmd;
    reg signed [15:0] cpu3_cmd;
    reg [2:0]         cpu_cmd_valid;
    reg [2:0]         cpu_hb_in;
    reg               temp_abort_in;
    reg               tilt_abort_in;
    reg               temp_warn_in;
    reg               tilt_warn_in;
    reg               aero_strict_mode;

    wire [2:0]         mission_state;
    wire signed [15:0] voted_nozzle_cmd;
    wire [1:0]         vote_status;
    wire [2:0]         cpu_reset_n;
    wire [2:0]         cpu_isolated;
    wire               engine_enable_out;
    wire               safe_abort_out;

    // 100MHz 클럭 생성 (10ns 주기)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // 검증 대상 FPGA 모듈(DUT) 연결
    tmr_voter_watchdog #(
        .WATCHDOG_CYCLES(WD_CYC),
        .REBOOT_CYCLES(RB_CYC)
    ) dut (
        .clk                (clk),
        .sys_rst_n          (sys_rst_n),
        .cmd_start_countdown(cmd_start_countdown),
        .cmd_liftoff        (cmd_liftoff),
        .cmd_stage_sep      (cmd_stage_sep),
        .cpu1_cmd           (cpu1_cmd),
        .cpu2_cmd           (cpu2_cmd),
        .cpu3_cmd           (cpu3_cmd),
        .cpu_cmd_valid      (cpu_cmd_valid),
        .cpu_hb_in          (cpu_hb_in),
        .temp_abort_in      (temp_abort_in),
        .tilt_abort_in      (tilt_abort_in),
        .temp_warn_in       (temp_warn_in),
        .tilt_warn_in       (tilt_warn_in),
        .aero_strict_mode   (aero_strict_mode),
        .mission_state      (mission_state),
        .voted_nozzle_cmd   (voted_nozzle_cmd),
        .vote_status        (vote_status),
        .cpu_reset_n        (cpu_reset_n),
        .cpu_isolated       (cpu_isolated),
        .engine_enable_out  (engine_enable_out),
        .safe_abort_out     (safe_abort_out)
    );

    // 도우미 태스크: 1클럭 진행하면서 지정된 정상 CPU의 심장박동을 토글
    task tick;
        input [2:0] alive_hb_mask;
        begin
            cpu_hb_in = cpu_hb_in ^ alive_hb_mask;
            @(posedge clk);
            #1;
        end
    endtask

    // 도우미 태스크: 보드 초기화 후 발사 -> 상승중 상태 진입
    task reset_and_launch;
        input strict_mode;
        begin
            sys_rst_n           = 1'b0;
            cmd_start_countdown = 1'b0;
            cmd_liftoff         = 1'b0;
            cmd_stage_sep       = 1'b0;
            cpu1_cmd            = 16'sd0;
            cpu2_cmd            = 16'sd0;
            cpu3_cmd            = 16'sd0;
            cpu_cmd_valid       = 3'b111;
            cpu_hb_in           = 3'b000;
            temp_abort_in       = 1'b0;
            tilt_abort_in       = 1'b0;
            temp_warn_in        = 1'b0;
            tilt_warn_in        = 1'b0;
            aero_strict_mode    = strict_mode;

            @(posedge clk); #1;
            sys_rst_n = 1'b1;
            tick(3'b111);

            // 발사대기 -> 카운트다운 -> 상승중
            cmd_start_countdown = 1'b1;
            tick(3'b111);
            cmd_start_countdown = 1'b0;

            cmd_liftoff = 1'b1;
            tick(3'b111);
            cmd_liftoff = 1'b0;
        end
    endtask

    integer k;

    initial begin
        $display("============================================================");
        $display("  로켓 중앙 장치 OBS(OBC) FPGA Verilog 하드웨어 검증 시작");
        $display("============================================================");

        // [테스트 1] 하드웨어 상태 머신 불법 전환 차단 검증
        sys_rst_n = 1'b0;
        cmd_start_countdown = 0; cmd_liftoff = 0; cmd_stage_sep = 0;
        cpu1_cmd = 0; cpu2_cmd = 0; cpu3_cmd = 0;
        cpu_cmd_valid = 3'b111; cpu_hb_in = 3'b000;
        temp_abort_in = 0; tilt_abort_in = 0; temp_warn_in = 0; tilt_warn_in = 0; aero_strict_mode = 0;
        @(posedge clk); #1;
        sys_rst_n = 1'b1;
        cmd_liftoff = 1'b1; // 발사대기에서 카운트다운 없이 이륙 시도 -> 무시되어야 함
        tick(3'b111);
        cmd_liftoff = 1'b0;
        if (mission_state !== 3'd0 || engine_enable_out !== 1'b0) begin
            $display("FAIL [테스트 1]: 불법 이륙 차단 실패");
            $finish(1);
        end
        $display("[통과 1/5] 하드웨어 상태 머신: 카운트다운 생략 이륙 명령 완벽 차단");

        // [테스트 2] 3대 만장일치 및 방사선 1대 오염 시 하드웨어 격리·리셋 + 자동 복구
        reset_and_launch(1'b0);
        cpu1_cmd = -16'sd45; cpu2_cmd = -16'sd45; cpu3_cmd = -16'sd45; // -4.5도 만장일치
        tick(3'b111);
        if (voted_nozzle_cmd !== -16'sd45 || vote_status !== 2'd0) begin
            $display("FAIL [테스트 2a]: 만장일치 출력 오류");
            $finish(1);
        end

        // CPU-2 방사선 피격 (+14.0도 이상치)
        cpu2_cmd = 16'sd140;
        tick(3'b111);
        if (voted_nozzle_cmd !== -16'sd45 || cpu_isolated[1] !== 1'b1 || cpu_reset_n[1] !== 1'b0 || safe_abort_out !== 1'b0) begin
            $display("FAIL [테스트 2b]: 방사선 CPU-2 격리/리셋 실패 (cmd=%0d iso=%b rst=%b)",
                     voted_nozzle_cmd, cpu_isolated, cpu_reset_n);
            $finish(1);
        end

        // 재부팅 완료 후 CPU-2 정상 복구 확인
        cpu2_cmd = -16'sd45;
        for (k = 0; k < RB_CYC + 2; k = k + 1) tick(3'b111);
        if (cpu_isolated !== 3'b000 || cpu_reset_n !== 3'b111 || vote_status !== 2'd0) begin
            $display("FAIL [테스트 2c]: CPU-2 자동 복구 실패");
            $finish(1);
        end
        $display("[통과 2/5] 하드웨어 TMR 투표기: 방사선 CPU-2 즉시 격리·리셋 후 -4.5도 유지 및 자동 복구");

        // [테스트 3] 하드웨어 워치독: CPU-1 심장박동 정지 -> 물리 리셋 핀 LOW 구동
        reset_and_launch(1'b0);
        cpu1_cmd = 16'sd30; cpu2_cmd = 16'sd30; cpu3_cmd = 16'sd30;
        // CPU-1(bit0)만 심장박동을 멈춤 (2, 3번만 토글)
        for (k = 0; k < WD_CYC + 1; k = k + 1) tick(3'b110);
        if (cpu_isolated[0] !== 1'b1 || cpu_reset_n[0] !== 1'b0 || engine_enable_out !== 1'b1) begin
            $display("FAIL [테스트 3]: 하드웨어 워치독 강제 리셋 미작동");
            $finish(1);
        end
        $display("[통과 3/5] 하드웨어 워치독: CPU-1 심장박동 중단 감지 -> 물리 리셋 핀 구동 (비행 유지)");

        // [테스트 4] 3대 의견 모두 불일치 -> 1클럭 만에 엔진 차단 및 비상정지 래치
        reset_and_launch(1'b0);
        cpu1_cmd = -16'sd100;
        cpu2_cmd =  16'sd0;
        cpu3_cmd =  16'sd120;
        tick(3'b111);
        if (mission_state !== 3'd4 || engine_enable_out !== 1'b0 || safe_abort_out !== 1'b1) begin
            $display("FAIL [테스트 4]: 3대 불일치 비상정지 실패");
            $finish(1);
        end
        $display("[통과 4/5] 하드웨어 안전 차단: 3대 의견 불일치 시 1클럭 내 엔진 차단 및 비상정지 래치");

        // [테스트 5] 정통 항공우주 하드웨어 엄격 모드: 경고 2건(온도+기울기) 동시 발생 시 즉시 차단
        reset_and_launch(1'b1);
        cpu1_cmd = 16'sd20; cpu2_cmd = 16'sd20; cpu3_cmd = 16'sd20;
        temp_warn_in = 1'b1;
        tilt_warn_in = 1'b1;
        tick(3'b111);
        if (mission_state !== 3'd4 || engine_enable_out !== 1'b0 || safe_abort_out !== 1'b1) begin
            $display("FAIL [테스트 5]: 항공우주 모드 복합 경고 차단 실패");
            $finish(1);
        end
        $display("[통과 5/5] 정통 항공우주 하드웨어 인터록: 경고 2건 동시 발생 -> 즉시 엔진 차단 릴레이 작동");

        $display("\n✅ 전체 5개 OBS(OBC) FPGA Verilog 하드웨어 시뮬레이션 검증 통과!");
        $finish;
    end

endmodule
