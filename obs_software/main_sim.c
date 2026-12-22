/**
 * ============================================================================
 * main_sim.c — 중앙 장치 OBS(OBC) 임베디드 C 소프트웨어 자동 검증 테스트
 * ============================================================================
 *
 * 컴파일 및 실행 방법:
 *   gcc -Wall -Wextra -std=c99 obs_core.c main_sim.c -o obs_test && ./obs_test
 */

#include "obs_core.h"

#include <assert.h>
#include <stdio.h>

/* 정상 비행 상태의 기본 센서 패킷 생성 도우미 */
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

/* 발사 승인 후 3초 카운트다운을 통과해 '상승중' 상태로 진입시키는 도우미 */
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
    printf("  로켓 중앙 장치 OBS(OBC) 임베디드 C 소프트웨어 검증 시작\n");
    printf("============================================================\n\n");

    /* ------------------------------------------------------------------------
     * 테스트 1: 상태 머신(State Machine) 잘못된 전환 차단 검증
     * ------------------------------------------------------------------------ */
    {
        OBS_System sys;
        obs_init(&sys, OBS_MODE_SPACEX);
        /* 발사대기에서 카운트다운을 건너뛰고 바로 상승중/1단 분리로 이동 시도 -> 차단되어야 함 */
        assert(obs_transition_state(&sys, OBS_STATE_ASCENT, "불법 점프 시도") == false);
        assert(obs_transition_state(&sys, OBS_STATE_STAGE_SEPARATION, "불법 분리 시도") == false);
        assert(obs_command_coolant(&sys) == false);
        assert(sys.state == OBS_STATE_PAD_IDLE);
        assert(sys.stat_blocked_commands == 3U);
        printf("[통과 1/6] 상태 머신: 잘못된 단계 전환 및 미점화 명령 3건 정확히 차단\n");
    }

    /* ------------------------------------------------------------------------
     * 테스트 2: 스페이스X 모드 — 우주 방사선 피격 -> 2대 다수결 방어 & 2초 재부팅 복구
     * ------------------------------------------------------------------------ */
    {
        OBS_System sys;
        obs_init(&sys, OBS_MODE_SPACEX);
        launch_to_ascent(&sys);

        /* 로켓이 오른쪽으로 +8.0도 기울어진 상황에서 CPU-2에 방사선 오류(+12.0도 오차) 주입 */
        OBS_SensorPacket gust = make_nominal_sensor(80, 10, 2780, 1500);
        assert(obs_inject_radiation_fault(&sys, 1U, 120) == true);
        obs_step_100ms(&sys, &gust);

        /* CPU-1과 CPU-3가 일치하여 2대 다수결 채택 -> 오른쪽 기울기를 바로잡기 위해 음수(-) 노즐 출력 */
        assert(sys.state == OBS_STATE_ASCENT);
        assert(sys.last_vote.status == VOTE_MAJORITY_2_OF_3);
        assert(sys.last_vote.isolated_cpu_index == 1);
        assert(sys.out_nozzle_cmd_x10 < 0);
        int16_t defended_nozzle_x10 = sys.out_nozzle_cmd_x10;
        assert(sys.cpus[1].status == CPU_STATUS_REBOOTING);
        assert(sys.cpus[1].reset_pin_low == true);
        assert(sys.stat_radiation_defended == 1U);

        /* 2.0초(20틱) 후 CPU-2 자동 재부팅 복구 및 3대 만장일치 복귀 확인 */
        OBS_SensorPacket level = make_nominal_sensor(0, 0, 2780, 3000);
        for (int i = 0; i < 21; i++) {
            obs_step_100ms(&sys, &level);
        }
        assert(sys.cpus[1].status == CPU_STATUS_NORMAL);
        assert(sys.cpus[1].reset_pin_low == false);
        assert(sys.last_vote.status == VOTE_UNANIMOUS);
        printf("[통과 2/6] 스페이스X TMR: 방사선 CPU-2 자동 격리 -> 노즐 %.1f도 유지 -> 2.0초 복구 완료\n",
               (double)defended_nozzle_x10 / 10.0);
    }

    /* ------------------------------------------------------------------------
     * 테스트 3: 워치독(Watchdog) — CPU-1 먹통 감지 -> 0.5초 후 강제 리셋 핀 구동 및 복구
     * ------------------------------------------------------------------------ */
    {
        OBS_System sys;
        obs_init(&sys, OBS_MODE_SPACEX);
        launch_to_ascent(&sys);

        OBS_SensorPacket nom = make_nominal_sensor(20, 0, 2780, 4200);
        assert(obs_inject_cpu_freeze(&sys, 0U) == true);

        /* 0.5초(5틱) 동안 심장박동 중단 -> 워치독이 강제 재부팅 발동 */
        for (int i = 0; i < 5; i++) {
            obs_step_100ms(&sys, &nom);
        }
        assert(sys.state == OBS_STATE_ASCENT);
        assert(sys.cpus[0].status == CPU_STATUS_REBOOTING);
        assert(sys.stat_watchdog_reboots == 1U);

        /* 2.0초 후 정상 복귀 확인 */
        for (int i = 0; i < 21; i++) {
            obs_step_100ms(&sys, &nom);
        }
        assert(sys.cpus[0].status == CPU_STATUS_NORMAL);
        printf("[통과 3/6] 워치독 감시: CPU-1 먹통 0.5초 감지 -> 하드웨어 강제 재부팅 및 복구 성공\n");
    }

    /* ------------------------------------------------------------------------
     * 테스트 4: 2대 동시 고장(과반수 확보 실패) -> 즉시 안전 비상정지 릴레이 작동
     * ------------------------------------------------------------------------ */
    {
        OBS_System sys;
        obs_init(&sys, OBS_MODE_SPACEX);
        launch_to_ascent(&sys);

        OBS_SensorPacket nom = make_nominal_sensor(10, 0, 2780, 5000);
        assert(obs_inject_cpu_freeze(&sys, 0U) == true);
        assert(obs_inject_radiation_fault(&sys, 1U, 130) == true);
        obs_step_100ms(&sys, &nom);

        assert(sys.state == OBS_STATE_SAFE_ABORT);
        assert(sys.last_vote.status == VOTE_DISAGREE_ABORT);
        assert(sys.out_engine_enable == false);
        assert(sys.out_safe_abort_relay == true);
        printf("[통과 4/6] 투표 불일치 차단: 2대 동시 고장 시 즉시 비상정지 릴레이 활성화\n");
    }

    /* ------------------------------------------------------------------------
     * 테스트 5: 스토크 스페이스 모드 — 주 센서 이상치 감지 -> 예비 센서 자동 전환 + 출력 감속
     * ------------------------------------------------------------------------ */
    {
        OBS_System sys;
        obs_init(&sys, OBS_MODE_STOKE);
        launch_to_ascent(&sys);

        /* 주 센서가 비정상 급변(+60도 오류)을 보고하고, 연소실 고온(3150섭씨) 발생 */
        OBS_SensorPacket faulty = make_nominal_sensor(600, 0, 3150, 9000);
        faulty.backup_tilt_deg_x10 = 50; /* 예비 센서는 실제 기울기 +5.0도 정상 측정 */
        faulty.backup_tilt_rate_x10 = 0;

        obs_step_100ms(&sys, &faulty);
        assert(sys.state == OBS_STATE_ASCENT);
        assert(sys.using_backup_sensor == true);
        assert(sys.stat_sensor_failovers == 1U);
        assert(sys.throttle_percent == 78U); /* 과열 대응 자동 감속 확인 */
        assert(sys.out_nozzle_cmd_x10 == -75); /* +5.0도 * Kp(1.5) = -7.5도 노즐 제어 */
        printf("[통과 5/6] 스토크 스페이스 모드: 주 센서 격리 -> 예비 센서 전환 + 출력 78%% 자동 감속\n");
    }

    /* ------------------------------------------------------------------------
     * 테스트 6: 정통 항공우주 모드 — 복합 경고 2건(CPU 이상 + 연소실 고온) 즉시 비상정지
     * ------------------------------------------------------------------------ */
    {
        OBS_System sys;
        obs_init(&sys, OBS_MODE_AEROSPACE);
        launch_to_ascent(&sys);

        /* 연소실 고온 경고(3050섭씨 >= 3000) + CPU-3 방사선 격리 경고 동시 발생 */
        OBS_SensorPacket hot = make_nominal_sensor(0, 0, 3050, 11000);
        assert(obs_inject_radiation_fault(&sys, 2U, -110) == true);
        obs_step_100ms(&sys, &hot);

        assert(sys.state == OBS_STATE_SAFE_ABORT);
        assert(sys.active_warning_count >= 2U);
        assert(sys.out_engine_enable == false);
        assert(sys.out_safe_abort_relay == true);
        printf("[통과 6/6] 정통 항공우주 모드: 복합 경고 2건 감지 -> 무리한 비행 차단 및 즉시 비상정지\n");
    }

    printf("\n✅ 전체 6개 OBS(OBC) 임베디드 C 소프트웨어 테스트를 모두 통과했습니다!\n");
    return 0;
}
