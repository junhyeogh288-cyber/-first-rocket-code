// ============================================================================
// tmr_voter_watchdog.v
// 로켓 중앙 장치 OBS(OBC) FPGA 하드웨어 — 3중화 다수결 투표기 + 3채널 워치독 + 안전 차단 회로
// ============================================================================
//
// 설계 목적 (교육·프로토타입 중앙 FPGA 중재기 예시):
//   실제 발사체는 구동기 단위의 분산 투표 구조(예: 팰컨 9의 3중화 컴퓨터 + 수신측 비교)나
//   전용 하드웨어/FPGA 중재 구조를 임무 요구사항에 맞춰 선택합니다.
//   이 모듈은 3대의 MCU를 중앙 FPGA가 감시하는 교육·프로토타입용 설계 예시로,
//   비동기 클럭 도메인(CDC) 2단 동기화 플립플롭, 16비트 명령 버스 안정화 래치,
//   연속 불일치 필터를 포함해 잡음이나 버스 스큐에 의한 오차단을 방지합니다.
//
// 표준: 합성 가능한 Verilog-2001 (Xilinx / Lattice / Microchip FPGA 호환)
// ============================================================================

`timescale 1ns / 1ps

module tmr_voter_watchdog #(
    parameter integer WATCHDOG_CYCLES        = 50,     // 심장박동 중단 감지 기준 클럭 수
    parameter integer REBOOT_CYCLES          = 200,    // 이상 CPU 물리 리셋 유지 클럭 수
    parameter integer ISOLATE_FILTER_CYCLES  = 2,      // 소수 불일치 연속 클럭 확인 (버스 스큐 오리셋 방지)
    parameter integer DISAGREE_FILTER_CYCLES = 3,      // 전원 불일치 연속 클럭 확인 (단일 클럭 글리치 방지)
    parameter signed [15:0] VOTE_TOL         = 16'sd1, // 다수결 허용 오차 (±0.1도)
    parameter signed [15:0] MAX_ANGLE        = 16'sd150// 노즐 최대 꺾임 제한 (±15.0도)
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
    // [CDC] 비동기 입력 신호 2단 동기화 플립플롭 (_s1 -> _s2)
    //   서로 다른 클럭의 MCU에서 오는 신호의 메타스테이빌리티 전파를 억제합니다.
    // ========================================================================
    reg cmd_start_s1, cmd_start_s2;
    reg cmd_lift_s1,  cmd_lift_s2;
    reg cmd_sep_s1,   cmd_sep_s2;
    reg [2:0] hb_s1,    hb_s2;
    reg [2:0] valid_s1, valid_s2;
    reg temp_ab_s1, temp_ab_s2;
    reg tilt_ab_s1, tilt_ab_s2;
    reg temp_w_s1,  temp_w_s2;
    reg tilt_w_s1,  tilt_w_s2;
    reg aero_s1,    aero_s2;

    // 16비트 명령 버스 2단계 안정화 래치 (변화 도중의 반쯤 바뀐 값 샘플링 차단)
    reg signed [15:0] c1_s1, c1_s2, c1_lat;
    reg signed [15:0] c2_s1, c2_s2, c2_lat;
    reg signed [15:0] c3_s1, c3_s2, c3_lat;
    reg [2:0]         cmd_lat_valid;

    // 내부 레지스터: 3채널 워치독, 재부팅 타이머, 불일치 지속 필터
    reg [2:0]  hb_prev;
    reg [15:0] wd_cnt      [0:2];
    reg [15:0] reboot_cnt  [0:2];
    reg [15:0] iso_cnt     [0:2];
    reg [15:0] disagree_cnt;
    reg [2:0]  rebooting;

    // 현재 투표 참여 가능 여부: 안정화 래치가 유효 + 재부팅 중이 아님
    wire [2:0] active_cpu;
    assign active_cpu[0] = cmd_lat_valid[0] && !rebooting[0];
    assign active_cpu[1] = cmd_lat_valid[1] && !rebooting[1];
    assign active_cpu[2] = cmd_lat_valid[2] && !rebooting[2];

    // ========================================================================
    // 조합 논리: 3대 CPU 간 오버플로우 안전 절대 오차 비교
    // ========================================================================
    function automatic [16:0] abs_diff;
        input signed [15:0] a;
        input signed [15:0] b;
        reg signed [16:0] diff;
        begin
            diff = {a[15], a} - {b[15], b};
            abs_diff = diff[16] ? (17'd0 - diff) : diff;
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

    wire [16:0] vote_tol_ext = {1'b0, VOTE_TOL};
    wire match_12 = active_cpu[0] && active_cpu[1] && (abs_diff(c1_lat, c2_lat) <= vote_tol_ext);
    wire match_23 = active_cpu[1] && active_cpu[2] && (abs_diff(c2_lat, c3_lat) <= vote_tol_ext);
    wire match_13 = active_cpu[0] && active_cpu[2] && (abs_diff(c1_lat, c3_lat) <= vote_tol_ext);

    // 이행성 보정: 2쌍 이상 일치하면(예: 10, 11, 12) 중앙값이 양쪽과 ±VOTE_TOL 이내이므로 만장일치
    wire vote_unanimous = (match_12 && match_23) || (match_12 && match_13) || (match_23 && match_13);
    wire vote_ok        = match_12 || match_23 || match_13;

    // 만장일치 시 채택할 중앙값 선택
    wire signed [15:0] unanimous_cmd = (match_12 && match_23) ? c2_lat :
                                       (match_12 && match_13) ? c1_lat : c3_lat;

    // 소수 의견(방사선 오류) 검출 (이행 경계 만장일치 시에는 어떤 CPU도 격리하지 않음)
    wire [2:0] minority_fault;
    assign minority_fault[0] = match_23 && !match_12 && !match_13 && active_cpu[0];
    assign minority_fault[1] = match_13 && !match_12 && !match_23 && active_cpu[1];
    assign minority_fault[2] = match_12 && !match_23 && !match_13 && active_cpu[2];

    // 정통 항공우주 모드용 활성 경고 집계 (일시적 1클럭 스큐는 제외하고 확정된 격리/오프라인만 집계)
    wire cpu_any_fault = (rebooting != 3'b000) || (cpu_isolated != 3'b000) || (active_cpu != 3'b111);
    wire [1:0] warn_count = {1'b0, cpu_any_fault} + {1'b0, tilt_w_s2} + {1'b0, temp_w_s2};
    wire aero_multi_warn_abort = aero_s2 && (mission_state == ST_ASCENT) && (warn_count >= 2'd2);

    // 불일치가 DISAGREE_FILTER_CYCLES 클럭 연속 지속될 때만 투표 비상정지 발동
    wire vote_disagree_abort =
        (mission_state == ST_COUNTDOWN || mission_state == ST_ASCENT) &&
        !vote_ok &&
        (disagree_cnt >= (DISAGREE_FILTER_CYCLES - 1));

    // 즉각적인 하드웨어 비상정지 조건 통합
    wire hw_abort_condition =
        vote_disagree_abort ||
        ((mission_state == ST_ASCENT) && (temp_ab_s2 || tilt_ab_s2 || aero_multi_warn_abort));

    integer i;

    // ========================================================================
    // 메인 동기 회로: CDC 동기화 + 워치독/필터 + 상태 머신 + 안전 차단 래치
    // ========================================================================
    always @(posedge clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            // CDC 동기화 레지스터 초기화
            cmd_start_s1  <= 1'b0; cmd_start_s2  <= 1'b0;
            cmd_lift_s1   <= 1'b0; cmd_lift_s2   <= 1'b0;
            cmd_sep_s1    <= 1'b0; cmd_sep_s2    <= 1'b0;
            hb_s1         <= 3'b000; hb_s2       <= 3'b000;
            valid_s1      <= 3'b000; valid_s2    <= 3'b000;
            temp_ab_s1    <= 1'b0; temp_ab_s2    <= 1'b0;
            tilt_ab_s1    <= 1'b0; tilt_ab_s2    <= 1'b0;
            temp_w_s1     <= 1'b0; temp_w_s2     <= 1'b0;
            tilt_w_s1     <= 1'b0; tilt_w_s2     <= 1'b0;
            aero_s1       <= 1'b0; aero_s2       <= 1'b0;

            c1_s1 <= 16'sd0; c1_s2 <= 16'sd0; c1_lat <= 16'sd0;
            c2_s1 <= 16'sd0; c2_s2 <= 16'sd0; c2_lat <= 16'sd0;
            c3_s1 <= 16'sd0; c3_s2 <= 16'sd0; c3_lat <= 16'sd0;
            cmd_lat_valid <= 3'b000;

            mission_state     <= ST_PAD_IDLE;
            voted_nozzle_cmd  <= 16'sd0;
            vote_status       <= V_UNANIMOUS;
            cpu_reset_n       <= 3'b111; // 리셋 해제 (정상 작동)
            cpu_isolated      <= 3'b000;
            engine_enable_out <= 1'b0;
            safe_abort_out    <= 1'b0;
            hb_prev           <= 3'b000;
            disagree_cnt      <= 16'd0;
            rebooting         <= 3'b000;
            for (i = 0; i < 3; i = i + 1) begin
                wd_cnt[i]     <= 16'd0;
                reboot_cnt[i] <= 16'd0;
                iso_cnt[i]    <= 16'd0;
            end
        end else begin
            // ----------------------------------------------------------------
            // [0] 비동기 입력 2단 동기화 및 16비트 명령 버스 안정화 래치
            // ----------------------------------------------------------------
            cmd_start_s1 <= cmd_start_countdown; cmd_start_s2 <= cmd_start_s1;
            cmd_lift_s1  <= cmd_liftoff;         cmd_lift_s2  <= cmd_lift_s1;
            cmd_sep_s1   <= cmd_stage_sep;       cmd_sep_s2   <= cmd_sep_s1;
            hb_s1        <= cpu_hb_in;           hb_s2        <= hb_s1;
            valid_s1     <= cpu_cmd_valid;       valid_s2     <= valid_s1;
            temp_ab_s1   <= temp_abort_in;       temp_ab_s2   <= temp_ab_s1;
            tilt_ab_s1   <= tilt_abort_in;       tilt_ab_s2   <= tilt_ab_s1;
            temp_w_s1    <= temp_warn_in;        temp_w_s2    <= temp_w_s1;
            tilt_w_s1    <= tilt_warn_in;        tilt_w_s2    <= tilt_w_s1;
            aero_s1      <= aero_strict_mode;    aero_s2      <= aero_s1;

            c1_s1 <= cpu1_cmd; c1_s2 <= c1_s1;
            c2_s1 <= cpu2_cmd; c2_s2 <= c2_s1;
            c3_s1 <= cpu3_cmd; c3_s2 <= c3_s1;

            // 버스 값이 2클럭 연속 동일할 때만 래치 갱신 (전이 중 쓰레기 값 유입 차단)
            if (!valid_s2[0] || rebooting[0]) begin
                cmd_lat_valid[0] <= 1'b0;
            end else if (c1_s1 == c1_s2) begin
                c1_lat           <= c1_s2;
                cmd_lat_valid[0] <= 1'b1;
            end

            if (!valid_s2[1] || rebooting[1]) begin
                cmd_lat_valid[1] <= 1'b0;
            end else if (c2_s1 == c2_s2) begin
                c2_lat           <= c2_s2;
                cmd_lat_valid[1] <= 1'b1;
            end

            if (!valid_s2[2] || rebooting[2]) begin
                cmd_lat_valid[2] <= 1'b0;
            end else if (c3_s1 == c3_s2) begin
                c3_lat           <= c3_s2;
                cmd_lat_valid[2] <= 1'b1;
            end

            // ----------------------------------------------------------------
            // [A] 3채널 하드웨어 워치독 & 격리 지속 필터 / 자동 리셋 타이머
            // ----------------------------------------------------------------
            for (i = 0; i < 3; i = i + 1) begin
                hb_prev[i] <= hb_s2[i];

                if (rebooting[i]) begin
                    iso_cnt[i] <= 16'd0;
                    if (reboot_cnt[i] > 16'd1) begin
                        reboot_cnt[i] <= reboot_cnt[i] - 16'd1;
                        cpu_reset_n[i] <= (reboot_cnt[i] <= (REBOOT_CYCLES * 3 / 4)) ? 1'b1 : 1'b0;
                    end else begin
                        rebooting[i]    <= 1'b0;
                        reboot_cnt[i]   <= 16'd0;
                        wd_cnt[i]       <= 16'd0;
                        cpu_reset_n[i]  <= 1'b1;
                        cpu_isolated[i] <= 1'b0;
                    end
                end else if (minority_fault[i]) begin
                    // 소수 불일치가 ISOLATE_FILTER_CYCLES 클럭 연속 지속될 때만 격리·리셋
                    if (iso_cnt[i] >= (ISOLATE_FILTER_CYCLES - 1)) begin
                        rebooting[i]    <= 1'b1;
                        reboot_cnt[i]   <= REBOOT_CYCLES[15:0];
                        cpu_reset_n[i]  <= 1'b0;
                        cpu_isolated[i] <= 1'b1;
                        wd_cnt[i]       <= 16'd0;
                        iso_cnt[i]      <= 16'd0;
                    end else begin
                        iso_cnt[i] <= iso_cnt[i] + 16'd1;
                    end
                end else begin
                    iso_cnt[i] <= 16'd0;
                    if (hb_s2[i] != hb_prev[i]) begin
                        wd_cnt[i] <= 16'd0;
                    end else if (wd_cnt[i] >= (WATCHDOG_CYCLES - 1)) begin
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

            // 전원 불일치 지속 카운터 (1~2클럭 일시적 스큐로 인한 오차단 방지)
            if ((mission_state == ST_COUNTDOWN || mission_state == ST_ASCENT) && !vote_ok) begin
                if (disagree_cnt < 16'hFFFF) begin
                    disagree_cnt <= disagree_cnt + 16'd1;
                end
            end else begin
                disagree_cnt <= 16'd0;
            end

            // ----------------------------------------------------------------
            // [B] 하드웨어 상태 머신 & 안전 비상정지 래치
            // ----------------------------------------------------------------
            if (mission_state == ST_SAFE_ABORT || mission_state == ST_STAGE_SEP) begin
                engine_enable_out <= 1'b0;
                voted_nozzle_cmd  <= 16'sd0;
            end else if (hw_abort_condition) begin
                mission_state     <= ST_SAFE_ABORT;
                engine_enable_out <= 1'b0;
                safe_abort_out    <= 1'b1;
                voted_nozzle_cmd  <= 16'sd0;
                if (vote_disagree_abort) vote_status <= V_DISAGREE;
            end else begin
                case (mission_state)
                    ST_PAD_IDLE: begin
                        engine_enable_out <= 1'b0;
                        if (cmd_start_s2 && vote_ok) begin
                            mission_state <= ST_COUNTDOWN;
                        end
                    end
                    ST_COUNTDOWN: begin
                        engine_enable_out <= 1'b0;
                        if (cmd_lift_s2) begin
                            mission_state     <= ST_ASCENT;
                            engine_enable_out <= 1'b1;
                        end
                    end
                    ST_ASCENT: begin
                        engine_enable_out <= 1'b1;
                        if (cmd_sep_s2) begin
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
                //     (!vote_ok 일시 글리치 구간에서는 직전 안전 각도 유지)
                // ------------------------------------------------------------
                if (mission_state == ST_ASCENT && !cmd_sep_s2) begin
                    if (vote_unanimous) begin
                        voted_nozzle_cmd <= clamp_angle(unanimous_cmd);
                        vote_status      <= V_UNANIMOUS;
                    end else if (match_12) begin
                        voted_nozzle_cmd <= clamp_angle(c1_lat);
                        vote_status      <= V_MAJORITY;
                    end else if (match_23) begin
                        voted_nozzle_cmd <= clamp_angle(c2_lat);
                        vote_status      <= V_MAJORITY;
                    end else if (match_13) begin
                        voted_nozzle_cmd <= clamp_angle(c1_lat);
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
