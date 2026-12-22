// ============================================================================
// tb_tmr_voter_watchdog.v
// 중앙 장치 OBS(OBC) FPGA 하드웨어 회로 자동 검증 테스트벤치 (9종)
// ============================================================================
//
// 실행 방법 (Icarus Verilog):
//   iverilog -g2001 -Wall -o voter_sim tmr_voter_watchdog.v tb_tmr_voter_watchdog.v && vvp voter_sim
// ============================================================================

`timescale 1ns / 1ps

module tb_tmr_voter_watchdog;

    localparam integer WD_CYC      = 8;
    localparam integer RB_CYC      = 12;
    localparam integer ISO_FILT    = 2;
    localparam integer DIS_FILT    = 3;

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

    initial clk = 1'b0;
    always #5 clk = ~clk;

    tmr_voter_watchdog #(
        .WATCHDOG_CYCLES(WD_CYC),
        .REBOOT_CYCLES(RB_CYC),
        .ISOLATE_FILTER_CYCLES(ISO_FILT),
        .DISAGREE_FILTER_CYCLES(DIS_FILT)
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

    task tick;
        input [2:0] alive_hb_mask;
        begin
            cpu_hb_in = cpu_hb_in ^ alive_hb_mask;
            @(posedge clk);
            #1;
        end
    endtask

    task wait_ticks;
        input integer count;
        input [2:0] alive_hb_mask;
        integer j;
        begin
            for (j = 0; j < count; j = j + 1) tick(alive_hb_mask);
        end
    endtask

    // 2단 동기화 + 2클럭 안정화 래치 지연을 고려한 초기화 및 이륙 헬퍼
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
            wait_ticks(5, 3'b111); // 명령 버스 안정화 래치 완료 대기

            cmd_start_countdown = 1'b1;
            wait_ticks(3, 3'b111);
            cmd_start_countdown = 1'b0;

            cmd_liftoff = 1'b1;
            wait_ticks(3, 3'b111);
            cmd_liftoff = 1'b0;
            wait_ticks(2, 3'b111);
        end
    endtask

    initial begin
        $display("============================================================");
        $display("  로켓 중앙 장치 OBS(OBC) FPGA Verilog 하드웨어 검증 (9종)");
        $display("============================================================");

        // [1] 하드웨어 상태 머신 불법 이륙 차단
        sys_rst_n = 1'b0;
        cmd_start_countdown = 0; cmd_liftoff = 0; cmd_stage_sep = 0;
        cpu1_cmd = 0; cpu2_cmd = 0; cpu3_cmd = 0;
        cpu_cmd_valid = 3'b111; cpu_hb_in = 3'b000;
        temp_abort_in = 0; tilt_abort_in = 0; temp_warn_in = 0; tilt_warn_in = 0; aero_strict_mode = 0;
        @(posedge clk); #1;
        sys_rst_n = 1'b1;
        wait_ticks(4, 3'b111);
        cmd_liftoff = 1'b1;
        wait_ticks(4, 3'b111);
        cmd_liftoff = 1'b0;
        if (mission_state !== 3'd0 || engine_enable_out !== 1'b0) begin
            $display("FAIL [테스트 1]: 불법 이륙 차단 실패 (state=%0d)", mission_state);
            $finish(1);
        end
        $display("[통과 1/9] 하드웨어 상태 머신: 카운트다운 생략 이륙 명령 차단");

        // [2] 3대 만장일치 및 방사선 1대 오염 시 필터 확인 후 격리·리셋 + 자동 복구
        reset_and_launch(1'b0);
        cpu1_cmd = -16'sd45; cpu2_cmd = -16'sd45; cpu3_cmd = -16'sd45;
        wait_ticks(5, 3'b111);
        if (voted_nozzle_cmd !== -16'sd45 || vote_status !== 2'd0) begin
            $display("FAIL [테스트 2a]: 만장일치 출력 오류 (cmd=%0d status=%0d)", voted_nozzle_cmd, vote_status);
            $finish(1);
        end

        cpu2_cmd = 16'sd140;
        wait_ticks(6, 3'b111);
        if (voted_nozzle_cmd !== -16'sd45 || cpu_isolated[1] !== 1'b1 || cpu_reset_n[1] !== 1'b0 || safe_abort_out !== 1'b0) begin
            $display("FAIL [테스트 2b]: 방사선 CPU-2 격리/리셋 실패 (cmd=%0d iso=%b rst=%b abort=%b)",
                     voted_nozzle_cmd, cpu_isolated, cpu_reset_n, safe_abort_out);
            $finish(1);
        end

        cpu2_cmd = -16'sd45;
        wait_ticks(RB_CYC + 6, 3'b111);
        if (cpu_isolated !== 3'b000 || cpu_reset_n !== 3'b111 || vote_status !== 2'd0) begin
            $display("FAIL [테스트 2c]: CPU-2 자동 복구 실패 (iso=%b rst=%b status=%0d)",
                     cpu_isolated, cpu_reset_n, vote_status);
            $finish(1);
        end
        $display("[통과 2/9] 하드웨어 TMR 투표기: 방사선 CPU-2 격리·리셋 후 -4.5도 유지 및 복구");

        // [3] 하드웨어 워치독: CPU-1 심장박동 중단 -> 물리 리셋 핀 LOW 구동
        reset_and_launch(1'b0);
        cpu1_cmd = 16'sd30; cpu2_cmd = 16'sd30; cpu3_cmd = 16'sd30;
        wait_ticks(4, 3'b111);
        wait_ticks(WD_CYC + 4, 3'b110); // CPU-1만 심장박동 중단
        if (cpu_isolated[0] !== 1'b1 || cpu_reset_n[0] !== 1'b0 || engine_enable_out !== 1'b1) begin
            $display("FAIL [테스트 3]: 워치독 강제 리셋 미작동 (iso=%b rst=%b eng=%b)",
                     cpu_isolated, cpu_reset_n, engine_enable_out);
            $finish(1);
        end
        $display("[통과 3/9] 하드웨어 워치독: CPU-1 심장박동 중단 감지 -> 물리 리셋 핀 구동");

        // [4] 3대 의견 지속 불일치 -> 필터 확인 후 엔진 차단 및 비상정지 래치
        reset_and_launch(1'b0);
        cpu1_cmd = -16'sd100;
        cpu2_cmd =  16'sd0;
        cpu3_cmd =  16'sd120;
        wait_ticks(DIS_FILT + 5, 3'b111);
        if (mission_state !== 3'd4 || engine_enable_out !== 1'b0 || safe_abort_out !== 1'b1 || vote_status !== 2'd2) begin
            $display("FAIL [테스트 4]: 3대 불일치 비상정지 실패 (state=%0d status=%0d)", mission_state, vote_status);
            $finish(1);
        end
        $display("[통과 4/9] 하드웨어 안전 차단: 지속적 3대 불일치 시 엔진 차단 및 비상정지 래치");

        // [5] 정통 항공우주 하드웨어 엄격 모드: 경고 2건 동시 발생 -> 즉시 비상정지
        reset_and_launch(1'b1);
        cpu1_cmd = 16'sd20; cpu2_cmd = 16'sd20; cpu3_cmd = 16'sd20;
        wait_ticks(4, 3'b111);
        temp_warn_in = 1'b1;
        tilt_warn_in = 1'b1;
        wait_ticks(4, 3'b111);
        if (mission_state !== 3'd4 || engine_enable_out !== 1'b0 || safe_abort_out !== 1'b1) begin
            $display("FAIL [테스트 5]: 항공우주 모드 복합 경고 차단 실패 (state=%0d)", mission_state);
            $finish(1);
        end
        $display("[통과 5/9] 정통 항공우주 하드웨어 인터록: 경고 2건 동시 발생 -> 즉시 차단");

        // [6] CDC 버스 스큐 & 1클럭 글리치 면역 검증 (오리셋/오차단 0건)
        reset_and_launch(1'b0);
        cpu1_cmd = 16'sd10; cpu2_cmd = 16'sd10; cpu3_cmd = 16'sd10;
        wait_ticks(5, 3'b111);
        // 3대의 명령 버스를 1클럭씩 엇갈리게 변경 (버스 스큐 모사)
        cpu1_cmd = 16'sd60; tick(3'b111);
        cpu2_cmd = 16'sd60; tick(3'b111);
        cpu3_cmd = 16'sd60; wait_ticks(5, 3'b111);
        if (mission_state !== 3'd2 || cpu_isolated !== 3'b000 || voted_nozzle_cmd !== 16'sd60) begin
            $display("FAIL [테스트 6a]: 버스 스큐 오동작 (state=%0d iso=%b cmd=%0d)",
                     mission_state, cpu_isolated, voted_nozzle_cmd);
            $finish(1);
        end
        // 1클럭 단일 글리치 스파이크 주입 -> 안정화 래치가 차단하여 비상정지 없어야 함
        cpu1_cmd = -16'sd120; cpu2_cmd = 16'sd0; cpu3_cmd = 16'sd120;
        tick(3'b111);
        cpu1_cmd = 16'sd60;   cpu2_cmd = 16'sd60; cpu3_cmd = 16'sd60;
        wait_ticks(5, 3'b111);
        if (mission_state !== 3'd2 || safe_abort_out !== 1'b0 || cpu_isolated !== 3'b000) begin
            $display("FAIL [테스트 6b]: 1클럭 글리치 오차단 (state=%0d iso=%b abort=%b)",
                     mission_state, cpu_isolated, safe_abort_out);
            $finish(1);
        end
        $display("[통과 6/9] CDC·버스 스큐·글리치 면역: 1클럭 스큐/글리치에도 오리셋·오차단 0건");

        // [7] 이행성 허용 오차 경계 테스트 (10, 11, 12 -> 만장일치, 중앙값 11 채택, 오격리 없음)
        reset_and_launch(1'b0);
        cpu1_cmd = 16'sd10; cpu2_cmd = 16'sd11; cpu3_cmd = 16'sd12;
        wait_ticks(6, 3'b111);
        if (vote_status !== 2'd0 || voted_nozzle_cmd !== 16'sd11 || cpu_isolated !== 3'b000) begin
            $display("FAIL [테스트 7]: 이행성 오차 경계 오류 (status=%0d cmd=%0d iso=%b)",
                     vote_status, voted_nozzle_cmd, cpu_isolated);
            $finish(1);
        end
        $display("[통과 7/9] 이행성 오차 경계: (10,11,12) 만장일치 유지 · 중앙값 11 채택 · 오격리 없음");

        // [8] 단독 하드웨어 인터록(과열/기울기) 및 카운트다운 중 불일치 비상정지
        reset_and_launch(1'b0);
        temp_abort_in = 1'b1;
        wait_ticks(3, 3'b111);
        if (mission_state !== 3'd4 || safe_abort_out !== 1'b1) begin
            $display("FAIL [테스트 8a]: temp_abort_in 단독 차단 실패");
            $finish(1);
        end

        reset_and_launch(1'b0);
        tilt_abort_in = 1'b1;
        wait_ticks(3, 3'b111);
        if (mission_state !== 3'd4 || safe_abort_out !== 1'b1) begin
            $display("FAIL [테스트 8b]: tilt_abort_in 단독 차단 실패");
            $finish(1);
        end

        // 카운트다운 중 3대 불일치 지속 -> 비상정지 래치
        sys_rst_n = 1'b0; cmd_start_countdown = 0; cmd_liftoff = 0; cmd_stage_sep = 0;
        cpu1_cmd = 0; cpu2_cmd = 0; cpu3_cmd = 0; cpu_cmd_valid = 3'b111;
        temp_abort_in = 0; tilt_abort_in = 0; temp_warn_in = 0; tilt_warn_in = 0; aero_strict_mode = 0;
        @(posedge clk); #1;
        sys_rst_n = 1'b1;
        wait_ticks(5, 3'b111);
        cmd_start_countdown = 1'b1;
        wait_ticks(3, 3'b111);
        cmd_start_countdown = 1'b0;
        cpu1_cmd = -16'sd80; cpu2_cmd = 16'sd0; cpu3_cmd = 16'sd80;
        wait_ticks(DIS_FILT + 5, 3'b111);
        if (mission_state !== 3'd4 || safe_abort_out !== 1'b1) begin
            $display("FAIL [테스트 8c]: 카운트다운 중 불일치 차단 실패 (state=%0d)", mission_state);
            $finish(1);
        end
        $display("[통과 8/9] 단독 인터록 및 카운트다운 차단: 과열·기울기·카운트다운 불일치 즉시 차단");

        // [9] 정상 1단 분리 완료 전환
        reset_and_launch(1'b0);
        cpu1_cmd = 16'sd15; cpu2_cmd = 16'sd15; cpu3_cmd = 16'sd15;
        wait_ticks(4, 3'b111);
        cmd_stage_sep = 1'b1;
        wait_ticks(3, 3'b111);
        cmd_stage_sep = 1'b0;
        if (mission_state !== 3'd3 || engine_enable_out !== 1'b0 || voted_nozzle_cmd !== 16'sd0) begin
            $display("FAIL [테스트 9]: 정상 1단 분리 실패 (state=%0d eng=%b cmd=%0d)",
                     mission_state, engine_enable_out, voted_nozzle_cmd);
            $finish(1);
        end
        $display("[통과 9/9] 정상 1단 분리: ST_STAGE_SEP 전환 및 엔진 정지·노즐 중립");

        $display("\n✅ 전체 9개 OBS(OBC) FPGA Verilog 하드웨어 시뮬레이션 검증 통과!");
        $finish;
    end

endmodule
