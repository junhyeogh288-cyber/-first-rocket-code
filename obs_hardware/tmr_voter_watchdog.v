// ============================================================================
// tmr_voter_watchdog.v
// 로켓 중앙 장치 OBS(OBC) FPGA 하드웨어 — 3중화 다수결 투표기 + 3채널 워치독 + 안전 차단 회로
// ============================================================================
//
// 왜 하드웨어(FPGA Verilog)로 중앙 투표기를 따로 만들까요?
//   소프트웨어가 아무리 훌륭해도 3대의 CPU를 중재하는 장치가 일반 소프트웨어라면
//   그 중재기 자체가 멈출 수 있습니다. 실제 로켓(스페이스X, 블루오리진, NASA)에서는
//   논리 게이트로 구성된 전용 FPGA 하드웨어 칩이 1클럭 만에 3대 CPU의 명령을 비교하고,
//   먹통 CPU의 물리 리셋 핀을 직접 당기며, 위험 시 주 엔진 밸브 릴레이를 즉시 차단합니다.
//
// 표준: 합성 가능한 Verilog-2001 (Xilinx / Lattice / Microchip FPGA 호환)
// ============================================================================

`timescale 1ns / 1ps

module tmr_voter_watchdog #(
    parameter integer WATCHDOG_CYCLES = 50,   // 심장박동 중단 감지 기준 클럭 수 (시뮬레이션/분주 기준)
    parameter integer REBOOT_CYCLES   = 200,  // 이상 CPU 물리 리셋 유지 클럭 수 (예: 2.0초 상당)
    parameter signed [15:0] VOTE_TOL  = 16'sd1,   // 다수결 허용 오차 (±0.1도)
    parameter signed [15:0] MAX_ANGLE = 16'sd150  // 노즐 최대 꺾임 제한 (±15.0도)
) (
    input  wire               clk,                // 중앙 장치 시스템 클럭
    input  wire               sys_rst_n,          // 전체 보드 전원 리셋 (Active-Low)

    // [1] 상태 머신 외부 명령 (허용된 순서 외에는 하드웨어가 자동 무시)
    input  wire               cmd_start_countdown,// 발사대기 -> 카운트다운 진입 신호
    input  wire               cmd_liftoff,        // 카운트다운 -> 상승중 진입 신호
    input  wire               cmd_stage_sep,      // 상승중 -> 1단 분리 완료 신호

    // [2] 3중화 비행 컴퓨터(CPU-1, CPU-2, CPU-3) 병렬 명령 입력 (0.1도 단위 부호 정수)
    input  wire signed [15:0] cpu1_cmd,
    input  wire signed [15:0] cpu2_cmd,
    input  wire signed [15:0] cpu3_cmd,
    input  wire [2:0]         cpu_cmd_valid,      // 각 CPU 명령 유효 비트 ([0]=CPU1, [1]=CPU2, [2]=CPU3)

    // [3] 각 CPU의 물리 심장박동(Heartbeat) 토글 핀 입력
    input  wire [2:0]         cpu_hb_in,

    // [4] 하드웨어 센서 안전 인터록 신호 (연소실 과열 / 기울기 한계 / 보수 모드 복합 경고)
    input  wire               temp_abort_in,      // 연소실 온도 치명 한계 초과 (하드웨어 비교기)
    input  wire               tilt_abort_in,      // 기울기 위험 각도 초과
    input  wire               temp_warn_in,       // 연소실 온도 경고
    input  wire               tilt_warn_in,       // 기울기 경고
    input  wire               aero_strict_mode,   // 1 = 정통 항공우주 모드(경고 2건 이상 시 즉시 차단)

    // [5] 중앙 장치 최종 하드웨어 출력 핀
    output reg  [2:0]         mission_state,      // 현재 비행 상태 단계
    output reg  signed [15:0] voted_nozzle_cmd,   // 유압 노즐 PWM 구동기로 나가는 최종 채택 각도
    output reg  [1:0]         vote_status,        // 00=만장일치, 01=2대 다수결, 10=불일치 비상정지
    output reg  [2:0]         cpu_reset_n,        // 각 CPU 물리 리셋 핀 출력 (0 = 강제 재부팅 중)
    output reg  [2:0]         cpu_isolated,       // 격리된 CPU 표시 LED/상태 출력
    output reg                engine_enable_out,  // 주 엔진 추진제 밸브 활성화 핀 (1=점화 허용, 0=차단)
    output reg                safe_abort_out      // 비상정지 안전 릴레이 래치 출력 (1=비상정지 발동)
);

    // ========================================================================
    // 상태 머신 코드 정의
    // ========================================================================
    localparam [2:0] ST_PAD_IDLE   = 3'd0; // 발사대기
    localparam [2:0] ST_COUNTDOWN  = 3'd1; // 카운트다운
    localparam [2:0] ST_ASCENT     = 3'd2; // 상승중
    localparam [2:0] ST_STAGE_SEP  = 3'd3; // 1단 분리 완료
    localparam [2:0] ST_SAFE_ABORT = 3'd4; // 비상정지 (래치 상태)

    localparam [1:0] V_UNANIMOUS   = 2'd0; // 3대 만장일치
    localparam [1:0] V_MAJORITY    = 2'd1; // 2대 다수결 채택
    localparam [1:0] V_DISAGREE    = 2'd2; // 과반수 확보 실패 -> 비상정지

    // ========================================================================
    // 내부 레지스터: 3채널 워치독 카운터 및 재부팅 타이머
    // ========================================================================
    reg [2:0]  hb_prev;
    reg [15:0] wd_cnt    [0:2];
    reg [15:0] reboot_cnt[0:2];
    reg [2:0]  rebooting;

    // 현재 투표 참여 가능 여부: 명령 유효 + 재부팅 중이 아님
    wire [2:0] active_cpu;
    assign active_cpu[0] = cpu_cmd_valid[0] && !rebooting[0];
    assign active_cpu[1] = cpu_cmd_valid[1] && !rebooting[1];
    assign active_cpu[2] = cpu_cmd_valid[2] && !rebooting[2];

    // ========================================================================
    // 조합 논리: 3대 CPU 간 절대 오차 비교 (하드웨어 1클럭 병렬 비교기)
    // ========================================================================
    function automatic [15:0] abs_diff;
        input signed [15:0] a;
        input signed [15:0] b;
        reg signed [16:0] diff;
        begin
            diff = a - b;
            abs_diff = (diff < 0) ? (-diff[15:0]) : diff[15:0];
        end
    endfunction

    function automatic signed [15:0] clamp_angle;
        input signed [15:0] val;
        begin
            if (val > MAX_ANGLE)       clamp_angle = MAX_ANGLE;
            else if (val < -MAX_ANGLE) clamp_angle = -MAX_ANGLE;
            else                       clamp_angle = val;
        end
    endfunction

    wire match_12 = active_cpu[0] && active_cpu[1] && (abs_diff(cpu1_cmd, cpu2_cmd) <= VOTE_TOL);
    wire match_23 = active_cpu[1] && active_cpu[2] && (abs_diff(cpu2_cmd, cpu3_cmd) <= VOTE_TOL);
    wire match_13 = active_cpu[0] && active_cpu[2] && (abs_diff(cpu1_cmd, cpu3_cmd) <= VOTE_TOL);

    wire vote_unanimous = match_12 && match_23;
    wire vote_ok        = match_12 || match_23 || match_13;

    // 소수 의견(방사선 오류)으로 판정된 CPU 비트 검출
    wire [2:0] minority_fault;
    assign minority_fault[0] = match_23 && !match_12 && active_cpu[0];
    assign minority_fault[1] = match_13 && !match_12 && active_cpu[1];
    assign minority_fault[2] = match_12 && !match_23 && active_cpu[2];

    // 정통 항공우주 모드용 활성 경고 집계 (CPU 이상 + 기울기 경고 + 온도 경고)
    wire cpu_any_fault = (rebooting != 3'b000) || (minority_fault != 3'b000) || (active_cpu != 3'b111);
    wire [1:0] warn_count = {1'b0, cpu_any_fault} + {1'b0, tilt_warn_in} + {1'b0, temp_warn_in};
    wire aero_multi_warn_abort = aero_strict_mode && (mission_state == ST_ASCENT) && (warn_count >= 2'd2);

    // 즉각적인 하드웨어 비상정지 조건 통합
    wire hw_abort_condition =
        ((mission_state == ST_COUNTDOWN || mission_state == ST_ASCENT) && !vote_ok) ||
        ((mission_state == ST_ASCENT) && (temp_abort_in || tilt_abort_in || aero_multi_warn_abort));

    integer i;

    // ========================================================================
    // 메인 동기 회로: 상태 머신 + 워치독 + 3중화 투표 출력 + 안전 차단 래치
    // ========================================================================
    always @(posedge clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            mission_state     <= ST_PAD_IDLE;
            voted_nozzle_cmd  <= 16'sd0;
            vote_status       <= V_UNANIMOUS;
            cpu_reset_n       <= 3'b111; // 리셋 해제 (정상 작동)
            cpu_isolated      <= 3'b000;
            engine_enable_out <= 1'b0;
            safe_abort_out    <= 1'b0;
            hb_prev           <= 3'b000;
            rebooting         <= 3'b000;
            for (i = 0; i < 3; i = i + 1) begin
                wd_cnt[i]     <= 16'd0;
                reboot_cnt[i] <= 16'd0;
            end
        end else begin
            // ----------------------------------------------------------------
            // [A] 3채널 하드웨어 워치독 & 격리 CPU 자동 리셋 타이머
            // ----------------------------------------------------------------
            for (i = 0; i < 3; i = i + 1) begin
                hb_prev[i] <= cpu_hb_in[i];

                if (rebooting[i]) begin
                    // 강제 재부팅 중: 물리 리셋 핀을 일정 클럭 동안 LOW 유지 후 복귀
                    if (reboot_cnt[i] > 16'd1) begin
                        reboot_cnt[i] <= reboot_cnt[i] - 16'd1;
                        // 재부팅 초반 1/4 구간 동안 물리 리셋 펄스 인가, 이후 부팅 대기
                        cpu_reset_n[i] <= (reboot_cnt[i] <= (REBOOT_CYCLES * 3 / 4)) ? 1'b1 : 1'b0;
                    end else begin
                        rebooting[i]    <= 1'b0;
                        reboot_cnt[i]   <= 16'd0;
                        wd_cnt[i]       <= 16'd0;
                        cpu_reset_n[i]  <= 1'b1;
                        cpu_isolated[i] <= 1'b0;
                    end
                end else if (minority_fault[i]) begin
                    // 다수결 투표에서 방사선 이상치를 낸 CPU를 하드웨어가 즉시 격리 및 리셋!
                    rebooting[i]    <= 1'b1;
                    reboot_cnt[i]   <= REBOOT_CYCLES[15:0];
                    cpu_reset_n[i]  <= 1'b0;
                    cpu_isolated[i] <= 1'b1;
                    wd_cnt[i]       <= 16'd0;
                end else if (cpu_hb_in[i] != hb_prev[i]) begin
                    // 심장박동 토글 감지 -> 워치독 카운터 초기화 (정상 생존)
                    wd_cnt[i] <= 16'd0;
                end else begin
                    // 심장박동 멈춤 카운트 증가 -> 기준 초과 시 워치독 강제 리셋 발동!
                    if (wd_cnt[i] >= (WATCHDOG_CYCLES - 1)) begin
                        rebooting[i]    <= 1'b1;
                        reboot_cnt[i]   <= REBOOT_CYCLES[15:0];
                        cpu_reset_n[i]  <= 1'b0;
                        cpu_isolated[i] <= 1'b1;
                        wd_cnt[i]       <= 16'd0;
                    end else begin
                        wd_cnt[i] <= wd_cnt[i] + 16'd1;
                    end
                end
            end

            // ----------------------------------------------------------------
            // [B] 하드웨어 상태 머신 & 안전 비상정지 래치
            // ----------------------------------------------------------------
            if (mission_state == ST_SAFE_ABORT || mission_state == ST_STAGE_SEP) begin
                // 종료 상태 유지 (전체 보드 리셋 sys_rst_n 외에는 탈출 불가)
                engine_enable_out <= 1'b0;
                voted_nozzle_cmd  <= 16'sd0;
            end else if (hw_abort_condition) begin
                // 치명적 고장 감지 -> 1클럭 만에 엔진 차단 및 비상정지 릴레이 래치!
                mission_state     <= ST_SAFE_ABORT;
                engine_enable_out <= 1'b0;
                safe_abort_out    <= 1'b1;
                voted_nozzle_cmd  <= 16'sd0;
                if (!vote_ok) vote_status <= V_DISAGREE;
            end else begin
                // 허용된 상태 단계 전환만 통과
                case (mission_state)
                    ST_PAD_IDLE: begin
                        engine_enable_out <= 1'b0;
                        if (cmd_start_countdown && vote_ok) begin
                            mission_state <= ST_COUNTDOWN;
                        end
                    end
                    ST_COUNTDOWN: begin
                        engine_enable_out <= 1'b0;
                        if (cmd_liftoff) begin
                            mission_state     <= ST_ASCENT;
                            engine_enable_out <= 1'b1;
                        end
                    end
                    ST_ASCENT: begin
                        engine_enable_out <= 1'b1;
                        if (cmd_stage_sep) begin
                            mission_state     <= ST_STAGE_SEP;
                            engine_enable_out <= 1'b0;
                            voted_nozzle_cmd  <= 16'sd0;
                        end
                    end
                    default: begin
                        engine_enable_out <= 1'b0;
                    end
                endcase

                // ------------------------------------------------------------
                // [C] 다수결 투표 최종 노즐 명령 출력
                //     if (cpu1 == cpu2) execute(cpu1);
                //     else if (cpu2 == cpu3) execute(cpu2);
                //     else if (cpu1 == cpu3) execute(cpu1);
                // ------------------------------------------------------------
                if (mission_state == ST_ASCENT && !cmd_stage_sep) begin
                    if (vote_unanimous) begin
                        voted_nozzle_cmd <= clamp_angle(cpu1_cmd);
                        vote_status      <= V_UNANIMOUS;
                    end else if (match_12) begin
                        voted_nozzle_cmd <= clamp_angle(cpu1_cmd);
                        vote_status      <= V_MAJORITY;
                    end else if (match_23) begin
                        voted_nozzle_cmd <= clamp_angle(cpu2_cmd);
                        vote_status      <= V_MAJORITY;
                    end else if (match_13) begin
                        voted_nozzle_cmd <= clamp_angle(cpu1_cmd);
                        vote_status      <= V_MAJORITY;
                    end
                end else begin
                    voted_nozzle_cmd <= 16'sd0;
                    vote_status      <= vote_unanimous ? V_UNANIMOUS : (vote_ok ? V_MAJORITY : V_DISAGREE);
                end
            end
        end
    end

endmodule
