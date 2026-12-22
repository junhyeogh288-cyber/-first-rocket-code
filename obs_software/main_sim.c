/**
 * ============================================================================
 * main_sim.c — 중앙 장치 OBS(OBC) 임베디드 C 소프트웨어 자동 검증 테스트 (12종)
 * ============================================================================
 *
 * 컴파일 및 실행 방법:
 *   gcc -O2 -Wall -Wextra -Werror -Wconversion -Wformat-truncation=2 -std=c99 \
 *       obs_software/obs_core.c obs_software/main_sim.c -o obs_test && ./obs_test
 */

#include "obs_core.h"

#include <assert.h>
#include <limits.h>
#include <stdio.h>

/* OBS_System은 고정 블랙박스 버퍼를 포함해 약 10KB이므로,
 * 소형 MCU 스택 오버플로우를 피하는 관례에 따라 정적(BSS) 영역에 배치합니다. */
static OBS_System g_sys;

static OBS_SensorPacket make_nominal_sensor(int16_t tilt_x10, int16_t rate_x10, int16_t temp_c, int32_t alt_m) {
    OBS_SensorPacket s;
    s.primary_tilt_deg_x10  = tilt_x10;
    s.primary_tilt_rate_x10 = rate_x10;
    s.primary_sensor_valid  = true;
    s.backup_tilt_deg_x10   = tilt_x10;
    s.backup_tilt_rate_x10  = rate_x10;
    s.backup_sensor_valid   = true;
    s.chamber_temp_c        = temp_c;
    s.altitude_m            = alt_m;
    s.fuel_percent          = 80U;
    return s;
}

static void launch_to_ascent(OBS_System *sys) {
    assert(obs_command_launch(sys) == true);
    assert(sys->state == OBS_STATE_COUNTDOWN);

    OBS_SensorPacket pad = make_nominal_sensor(0, 0, 25, 0);
    for (int i = 0; i < 30; i++) {
        obs_step_100ms(sys, &pad);
    }
    assert(sys->state == OBS_STATE_ASCENT);
    assert(sys->out_engine_enable == true);
    assert(sys->out_safe_abort_relay == false);
}

int main(void) {
    printf("============================================================\n");
    printf("  로켓 중앙 장치 OBS(OBC) 임베디드 C 소프트웨어 검증 (12종)\n");
    printf("============================================================\n\n");

    /* 1: 상태 머신 잘못된 전환 차단 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        assert(obs_transition_state(&g_sys, OBS_STATE_ASCENT, "불법 점프 시도") == false);
        assert(obs_transition_state(&g_sys, OBS_STATE_STAGE_SEPARATION, "불법 분리 시도") == false);
        assert(obs_command_coolant(&g_sys) == false);
        assert(g_sys.state == OBS_STATE_PAD_IDLE);
        assert(g_sys.stat_blocked_commands == 3U);
        printf("[통과 1/12] 상태 머신: 잘못된 단계 전환 및 미점화 명령 3건 차단\n");
    }

    /* 2: 스페이스X 모드 — 우주 방사선 피격 -> 2대 다수결 방어 & 2초 재부팅 복구 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);

        OBS_SensorPacket gust = make_nominal_sensor(80, 10, 2780, 1500);
        assert(obs_inject_radiation_fault(&g_sys, 1U, 120) == true);
        obs_step_100ms(&g_sys, &gust);

        assert(g_sys.state == OBS_STATE_ASCENT);
        assert(g_sys.last_vote.status == VOTE_MAJORITY_2_OF_3);
        assert(g_sys.last_vote.isolated_cpu_index == 1);
        assert(g_sys.out_nozzle_cmd_x10 < 0);
        int16_t defended_nozzle_x10 = g_sys.out_nozzle_cmd_x10;
        assert(g_sys.cpus[1].status == CPU_STATUS_REBOOTING);
        assert(g_sys.cpus[1].reset_pin_low == true);
        assert(g_sys.stat_radiation_defended == 1U);

        OBS_SensorPacket level = make_nominal_sensor(0, 0, 2780, 3000);
        for (int i = 0; i < 21; i++) {
            obs_step_100ms(&g_sys, &level);
        }
        assert(g_sys.cpus[1].status == CPU_STATUS_NORMAL);
        assert(g_sys.cpus[1].reset_pin_low == false);
        assert(g_sys.last_vote.status == VOTE_UNANIMOUS);
        printf("[통과 2/12] 스페이스X TMR: 방사선 CPU-2 격리 -> 노즐 %.1f도 유지 -> 2.0초 복구\n",
               (double)defended_nozzle_x10 / 10.0);
    }

    /* 3: 워치독 — CPU-1 먹통 감지 -> 0.5초 후 강제 리셋 핀 구동 및 복구 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);

        OBS_SensorPacket nom = make_nominal_sensor(20, 0, 2780, 4200);
        assert(obs_inject_cpu_freeze(&g_sys, 0U) == true);

        for (int i = 0; i < 5; i++) {
            obs_step_100ms(&g_sys, &nom);
        }
        assert(g_sys.state == OBS_STATE_ASCENT);
        assert(g_sys.cpus[0].status == CPU_STATUS_REBOOTING);
        assert(g_sys.stat_watchdog_reboots == 1U);

        for (int i = 0; i < 21; i++) {
            obs_step_100ms(&g_sys, &nom);
        }
        assert(g_sys.cpus[0].status == CPU_STATUS_NORMAL);
        printf("[통과 3/12] 워치독 감시: CPU-1 심장박동 중단 0.5초 감지 -> 강제 재부팅·복구\n");
    }

    /* 4: 2대 동시 고장 -> 즉시 안전 비상정지 릴레이 작동 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);

        OBS_SensorPacket nom = make_nominal_sensor(10, 0, 2780, 5000);
        assert(obs_inject_cpu_freeze(&g_sys, 0U) == true);
        assert(obs_inject_radiation_fault(&g_sys, 1U, 130) == true);
        obs_step_100ms(&g_sys, &nom);

        assert(g_sys.state == OBS_STATE_SAFE_ABORT);
        assert(g_sys.last_vote.status == VOTE_DISAGREE_ABORT);
        assert(g_sys.out_engine_enable == false);
        assert(g_sys.out_safe_abort_relay == true);
        printf("[통과 4/12] 투표 불일치 차단: 2대 동시 고장 시 즉시 비상정지 릴레이 래치\n");
    }

    /* 5: 스토크 스페이스 모드 — 주 센서 이상치 -> 예비 센서 전환 + 78% 감속 + 엄격 한계 유지 */
    {
        obs_init(&g_sys, OBS_MODE_STOKE);
        launch_to_ascent(&g_sys);

        OBS_SensorPacket faulty = make_nominal_sensor(600, 0, 3150, 9000);
        faulty.backup_tilt_deg_x10 = 50;
        faulty.backup_tilt_rate_x10 = 0;
        obs_step_100ms(&g_sys, &faulty);

        assert(g_sys.state == OBS_STATE_ASCENT);
        assert(g_sys.using_backup_sensor == true);
        assert(g_sys.stat_sensor_failovers == 1U);
        assert(g_sys.throttle_percent == 78U);
        assert(g_sys.out_nozzle_cmd_x10 == -75);

        /* 온도가 정상 범위로 내려오면 100% 출력 복귀, 22.0도(엄격 한계)에서는 즉시 중단 */
        OBS_SensorPacket cooled = make_nominal_sensor(50, 0, 2780, 9500);
        obs_step_100ms(&g_sys, &cooled);
        assert(g_sys.throttle_percent == 100U);

        OBS_SensorPacket over_tilt = make_nominal_sensor(220, 0, 2780, 9800);
        obs_step_100ms(&g_sys, &over_tilt);
        assert(g_sys.state == OBS_STATE_SAFE_ABORT);
        printf("[통과 5/12] 스토크 모드: 예비 센서 전환 + 78%% 감속/복귀 + 엄격 한계(22.0도) 유지\n");
    }

    /* 6: 정통 항공우주 모드 — 복합 경고 2건 즉시 비상정지 */
    {
        obs_init(&g_sys, OBS_MODE_AEROSPACE);
        launch_to_ascent(&g_sys);

        OBS_SensorPacket hot = make_nominal_sensor(0, 0, 3050, 11000);
        assert(obs_inject_radiation_fault(&g_sys, 2U, -110) == true);
        obs_step_100ms(&g_sys, &hot);

        assert(g_sys.state == OBS_STATE_SAFE_ABORT);
        assert(g_sys.active_warning_count >= 2U);
        assert(g_sys.out_engine_enable == false);
        assert(g_sys.out_safe_abort_relay == true);
        printf("[통과 6/12] 정통 항공우주 모드: 복합 경고 2건 감지 -> 즉시 비상정지\n");
    }

    /* 7: [회귀 테스트 #1] INT16_MIN(-32768) / INT16_MAX(32767) 센서 고장값 차단 */
    {
        /* 스토크 모드: 주 센서 -32768 고장값 -> 예비 센서(+2.0도)로 정상 전환 */
        obs_init(&g_sys, OBS_MODE_STOKE);
        launch_to_ascent(&g_sys);
        OBS_SensorPacket bad_min = make_nominal_sensor(INT16_MIN, 0, 2780, 2000);
        bad_min.backup_tilt_deg_x10 = 20;
        obs_step_100ms(&g_sys, &bad_min);
        assert(g_sys.state == OBS_STATE_ASCENT);
        assert(g_sys.using_backup_sensor == true);
        assert(g_sys.out_nozzle_cmd_x10 == -30);

        /* 스페이스X 모드: 주·예비 모두 32767 / -32768 범위 초과 -> 즉시 비상정지 */
        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);
        OBS_SensorPacket both_bad = make_nominal_sensor(INT16_MAX, 0, 2780, 2000);
        both_bad.backup_tilt_deg_x10 = INT16_MIN;
        obs_step_100ms(&g_sys, &both_bad);
        assert(g_sys.state == OBS_STATE_SAFE_ABORT);
        assert(g_sys.out_safe_abort_relay == true);
        printf("[통과 7/12] 회귀 #1: 센서 고장값(-32768/32767) 오버플로우 없이 예비전환/차단\n");
    }

    /* 8: [회귀 테스트 #2] 발사대기 중 비상정지 릴레이 래치 -> 재무장 전 발사 거부 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        OBS_SensorPacket pad = make_nominal_sensor(0, 0, 25, 0);
        assert(obs_inject_cpu_freeze(&g_sys, 0U) == true);
        assert(obs_inject_radiation_fault(&g_sys, 1U, 100) == true);
        obs_step_100ms(&g_sys, &pad);
        assert(g_sys.out_safe_abort_relay == true);

        /* 일부 CPU만 복구된 상태에서는 재무장 거부 */
        assert(obs_command_clear_pad_abort(&g_sys) == false);
        assert(g_sys.out_safe_abort_relay == true);

        /* 3대 모두 복구되어도(CPU-0 워치독 2.5초 -> CPU-1 격리·재부팅 2.0초 = 약 4.6초)
         * 릴레이가 래치되어 있으면 발사 거부! */
        for (int i = 0; i < 60; i++) {
            obs_step_100ms(&g_sys, &pad);
        }
        assert(g_sys.cpus[0].status == CPU_STATUS_NORMAL);
        assert(g_sys.cpus[1].status == CPU_STATUS_NORMAL);
        assert(g_sys.cpus[2].status == CPU_STATUS_NORMAL);
        assert(obs_command_launch(&g_sys) == false);
        assert(g_sys.state == OBS_STATE_PAD_IDLE);

        /* 명시적 지상 재무장 후 발사 시 모순 없이 정상 점화 */
        assert(obs_command_clear_pad_abort(&g_sys) == true);
        assert(g_sys.out_safe_abort_relay == false);
        launch_to_ascent(&g_sys);
        printf("[통과 8/12] 회귀 #2: 발사대기 릴레이 래치 중 발사 차단 -> 3대 복구·재무장 후 정상 발사\n");
    }

    /* 9: 관측 기반 격리(내부 status가 NORMAL이어도 방어) + 이행성 경계(±0.1도) 만장일치 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);

        /* CPU-1(-0.1도), CPU-2(0.0도), CPU-3(+0.1도) -> 이행 경계 만장일치, 중앙값(0.0도) 채택·오격리 없음 */
        OBS_SensorPacket nom = make_nominal_sensor(0, 0, 2780, 3000);
        g_sys.cpus[0].radiation_err_x10 = -1;
        g_sys.cpus[1].radiation_err_x10 = 0;
        g_sys.cpus[2].radiation_err_x10 = 1;
        obs_step_100ms(&g_sys, &nom);
        assert(g_sys.last_vote.status == VOTE_UNANIMOUS);
        assert(g_sys.last_vote.adopted_cmd_x10 == 0);
        assert(g_sys.cpus[0].status == CPU_STATUS_NORMAL);
        assert(g_sys.cpus[2].status == CPU_STATUS_NORMAL);

        /* 내부 status는 CPU_STATUS_NORMAL 그대로 둔 채 큰 계산 오차만 주입 -> 관측 투표기가 즉시 격리 */
        g_sys.cpus[0].radiation_err_x10 = 0;
        g_sys.cpus[2].radiation_err_x10 = 120;
        obs_step_100ms(&g_sys, &nom);
        assert(g_sys.state == OBS_STATE_ASCENT);
        assert(g_sys.last_vote.status == VOTE_MAJORITY_2_OF_3);
        assert(g_sys.last_vote.isolated_cpu_index == 2);
        assert(g_sys.cpus[2].status == CPU_STATUS_REBOOTING);
        assert(g_sys.cpus[2].reset_pin_low == true);
        assert(g_sys.stat_radiation_defended == 1U);
        printf("[통과 9/12] 관측 기반 격리 및 이행성 경계: ±0.1도 만장일치 유지 & 이상 명령 CPU-3 격리\n");
    }

    /* 10: 주·예비 자세 센서 동시 고장 -> 즉시 비상정지 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);

        OBS_SensorPacket dead_imu = make_nominal_sensor(0, 0, 2780, 4000);
        dead_imu.primary_sensor_valid = false;
        dead_imu.backup_sensor_valid = false;
        obs_step_100ms(&g_sys, &dead_imu);
        assert(g_sys.state == OBS_STATE_SAFE_ABORT);
        assert(g_sys.out_safe_abort_relay == true);
        printf("[통과 10/12] 이중 센서 동시 고장: 즉시 안전 비상정지 발동\n");
    }

    /* 11: 단독 과열 / 단독 기울기 초과 / 연료 소진 / 비상 냉각수 자동 차단 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);
        OBS_SensorPacket overheat = make_nominal_sensor(0, 0, 3600, 5000);
        obs_step_100ms(&g_sys, &overheat);
        assert(g_sys.state == OBS_STATE_SAFE_ABORT);

        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);
        OBS_SensorPacket tilt_abort = make_nominal_sensor(-250, 0, 2780, 5000);
        obs_step_100ms(&g_sys, &tilt_abort);
        assert(g_sys.state == OBS_STATE_SAFE_ABORT);

        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);
        OBS_SensorPacket no_fuel = make_nominal_sensor(0, 0, 2780, 5000);
        no_fuel.fuel_percent = 0U;
        obs_step_100ms(&g_sys, &no_fuel);
        assert(g_sys.state == OBS_STATE_SAFE_ABORT);

        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);
        assert(obs_command_coolant(&g_sys) == true);
        assert(g_sys.out_coolant_valve == true);
        assert(g_sys.coolant_remaining_pct == 65U);
        OBS_SensorPacket nom = make_nominal_sensor(0, 0, 2780, 5000);
        for (int i = 0; i < 25; i++) {
            obs_step_100ms(&g_sys, &nom);
        }
        assert(g_sys.out_coolant_valve == false);
        printf("[통과 11/12] 단독 안전 차단: 과열·기울기·연료 소진 차단 및 냉각수 밸브 자동 폐쇄\n");
    }

    /* 12: 목표 고도 70,000m 도달 -> 1단 분리 완료 및 이후 명령 차단 */
    {
        obs_init(&g_sys, OBS_MODE_SPACEX);
        launch_to_ascent(&g_sys);

        OBS_SensorPacket sep = make_nominal_sensor(0, 0, 2780, OBS_TARGET_SEPARATION_ALT_M);
        obs_step_100ms(&g_sys, &sep);
        assert(g_sys.state == OBS_STATE_STAGE_SEPARATION);
        assert(g_sys.out_engine_enable == false);
        assert(g_sys.out_nozzle_cmd_x10 == 0);
        assert(obs_command_launch(&g_sys) == false);
        assert(obs_command_coolant(&g_sys) == false);
        assert(obs_command_clear_pad_abort(&g_sys) == false);
        printf("[통과 12/12] 정상 1단 분리: 70,000m 도달 시 엔진 정지 및 종료 후 명령 차단\n");
    }

    printf("\n✅ 전체 12개 OBS(OBC) 임베디드 C 소프트웨어 테스트를 모두 통과했습니다!\n");
    return 0;
}
