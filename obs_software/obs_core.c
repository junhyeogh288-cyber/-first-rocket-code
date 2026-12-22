/**
 * ============================================================================
 * obs_core.c — 로켓 중앙 장치 OBS(OBC) 임베디드 핵심 소프트웨어 구현
 * ============================================================================
 *
 * 구현된 4가지 핵심 비행 컴퓨터 원리:
 *   1) 상태 머신 (State Machine)       : 잘못된 단계 전환 및 명령 즉시 차단
 *   2) 3중화 다수결 투표 (TMR)         : CPU-1, 2, 3 중 2대 이상 일치 명령만 채택
 *   3) 워치독 (Watchdog) 감시          : 심장박동 중단 CPU 자동 감지 및 리셋 핀 구동
 *   4) 자동 균형 제어 & 안전 감시      : 노즐 PD 제어(±15도), 과열/기울기/복합 경고 차단
 */

#include "obs_core.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* ============================================================================
 * 1. 회사별 비행 컴퓨터 철학 프리셋 테이블
 * ============================================================================ */
static const OBS_ModeConfig MODE_TABLE[3] = {
    /* [스페이스X 모드] 2초 고속 재부팅, 극한의 임무 생존성 */
    {
        .mode                   = OBS_MODE_SPACEX,
        .name                   = "스페이스X 모드",
        .reboot_duration_ms     = 2000U,
        .watchdog_timeout_ms    = 500U,
        .tilt_warn_deg_x10      = 140,   /* 14.0도 */
        .tilt_abort_deg_x10     = 250,   /* 25.0도 */
        .temp_warn_c            = 3200,
        .temp_abort_c           = 3600,
        .multi_warn_abort_limit = 255U,  /* 단일/복합 경고로 임의 중단하지 않음 */
        .strict_sensor_check    = false,
        .adaptive_margin        = false,
        .kp_x100                = 135,
        .kd_x100                = 95
    },
    /* [스토크 스페이스 모드] 엄격한 센서 검증 + 예비 센서 전환 + 여유폭 자동 조절 */
    {
        .mode                   = OBS_MODE_STOKE,
        .name                   = "스토크 스페이스 모드",
        .reboot_duration_ms     = 2400U,
        .watchdog_timeout_ms    = 500U,
        .tilt_warn_deg_x10      = 120,   /* 12.0도 */
        .tilt_abort_deg_x10     = 220,   /* 22.0도 */
        .temp_warn_c            = 3100,
        .temp_abort_c           = 3500,
        .multi_warn_abort_limit = 255U,
        .strict_sensor_check    = true,
        .adaptive_margin        = true,
        .kp_x100                = 150,
        .kd_x100                = 105
    },
    /* [정통 항공우주 모드(블루오리진·한화 스타일)] 보수적 한계치 + 경고 2건 즉시 중단 */
    {
        .mode                   = OBS_MODE_AEROSPACE,
        .name                   = "정통 항공우주 모드",
        .reboot_duration_ms     = 3500U,
        .watchdog_timeout_ms    = 400U,
        .tilt_warn_deg_x10      = 100,   /* 10.0도 */
        .tilt_abort_deg_x10     = 160,   /* 16.0도 */
        .temp_warn_c            = 3000,
        .temp_abort_c           = 3300,
        .multi_warn_abort_limit = 2U,    /* 경고 2건 이상 동시 발생 시 즉시 비상정지 */
        .strict_sensor_check    = false,
        .adaptive_margin        = false,
        .kp_x100                = 125,
        .kd_x100                = 90
    }
};

/* 도우미 함수: 정수 범위 제한 (Clamp) */
static int16_t clamp_i16(int32_t value, int16_t min_val, int16_t max_val) {
    if (value < (int32_t)min_val) return min_val;
    if (value > (int32_t)max_val) return max_val;
    return (int16_t)value;
}

/* 도우미 함수: 절대값 */
static int16_t abs_i16(int16_t value) {
    return (value < 0) ? (int16_t)(-value) : value;
}

/* 도우미 함수: 고정 크기 블랙박스 순환 버퍼에 이벤트 기록 */
static void obs_log(OBS_System *sys, const char *tag, const char *msg) {
    uint32_t idx = sys->blackbox_count % OBS_BLACKBOX_CAPACITY;
    OBS_BlackboxEntry *slot = &sys->blackbox[idx];

    slot->timestamp_ms = sys->mission_time_ms;
    snprintf(slot->tag, sizeof(slot->tag), "%s", tag);
    snprintf(slot->message, sizeof(slot->message), "%s", msg);
    sys->blackbox_count += 1U;
}

const OBS_ModeConfig *obs_get_mode_config(OBS_PhilosophyMode mode) {
    if ((uint8_t)mode > (uint8_t)OBS_MODE_AEROSPACE) {
        return &MODE_TABLE[OBS_MODE_SPACEX];
    }
    return &MODE_TABLE[mode];
}

const char *obs_state_name(OBS_State state) {
    switch (state) {
        case OBS_STATE_PAD_IDLE:         return "발사대기";
        case OBS_STATE_COUNTDOWN:        return "카운트다운";
        case OBS_STATE_ASCENT:           return "상승중";
        case OBS_STATE_STAGE_SEPARATION: return "1단 분리 완료";
        case OBS_STATE_SAFE_ABORT:       return "비상정지";
        default:                         return "알 수 없음";
    }
}

/* ============================================================================
 * 2. 시스템 초기화
 * ============================================================================ */
void obs_init(OBS_System *sys, OBS_PhilosophyMode mode) {
    memset(sys, 0, sizeof(*sys));
    sys->state = OBS_STATE_PAD_IDLE;
    sys->cfg = *obs_get_mode_config(mode);
    sys->countdown_ms = 3000U;
    sys->coolant_remaining_pct = 100U;
    sys->last_vote.isolated_cpu_index = -1;

    for (uint8_t i = 0U; i < OBS_CPU_COUNT; i++) {
        sys->cpus[i].id = (uint8_t)(i + 1U);
        sys->cpus[i].status = CPU_STATUS_NORMAL;
        sys->cpus[i].cmd_valid = true;
        sys->cpus[i].reset_pin_low = false;
    }

    obs_log(sys, "초기화", "중앙 장치 OBS(OBC) 부팅 및 3중화 자가진단 완료");
}

/* ============================================================================
 * 3. [원리 1] 상태 머신 (State Machine) — 허용된 단계 전환만 통과
 * ============================================================================ */
bool obs_is_transition_allowed(OBS_State from, OBS_State to) {
    switch (from) {
        case OBS_STATE_PAD_IDLE:
            return (to == OBS_STATE_COUNTDOWN);
        case OBS_STATE_COUNTDOWN:
            return (to == OBS_STATE_ASCENT || to == OBS_STATE_SAFE_ABORT);
        case OBS_STATE_ASCENT:
            return (to == OBS_STATE_STAGE_SEPARATION || to == OBS_STATE_SAFE_ABORT);
        case OBS_STATE_STAGE_SEPARATION:
        case OBS_STATE_SAFE_ABORT:
        default:
            /* 종료 상태에서는 리셋(obs_init) 외의 어떤 전환도 금지 */
            return false;
    }
}

bool obs_transition_state(OBS_System *sys, OBS_State next_state, const char *reason) {
    if (!obs_is_transition_allowed(sys->state, next_state)) {
        char buf[128];
        sys->stat_blocked_commands += 1U;
        snprintf(
            buf, sizeof(buf),
            "상태 위반 차단: [%s] -> [%s] 전환 불가",
            obs_state_name(sys->state), obs_state_name(next_state)
        );
        obs_log(sys, "차단", buf);
        return false;
    }

    char buf[128];
    snprintf(
        buf, sizeof(buf),
        "단계 전환: [%s] -> [%s] (%s)",
        obs_state_name(sys->state), obs_state_name(next_state), reason
    );
    sys->state = next_state;
    obs_log(sys, "상태", buf);
    return true;
}

bool obs_command_launch(OBS_System *sys) {
    if (sys->state != OBS_STATE_PAD_IDLE) {
        sys->stat_blocked_commands += 1U;
        obs_log(sys, "차단", "발사대기 상태가 아니므로 발사 명령을 차단했습니다.");
        return false;
    }

    /* 발사 전 정상 CPU 최소 2대 확보 여부 점검 */
    uint8_t healthy = 0U;
    for (uint8_t i = 0U; i < OBS_CPU_COUNT; i++) {
        if (sys->cpus[i].status == CPU_STATUS_NORMAL) healthy++;
    }
    if (healthy < 2U) {
        sys->stat_blocked_commands += 1U;
        obs_log(sys, "차단", "정상 CPU가 2대 미만이어서 발사 승인을 거부했습니다.");
        return false;
    }

    sys->countdown_ms = 3000U;
    return obs_transition_state(sys, OBS_STATE_COUNTDOWN, "발사 승인 완료");
}

bool obs_command_coolant(OBS_System *sys) {
    if (sys->state != OBS_STATE_ASCENT) {
        sys->stat_blocked_commands += 1U;
        obs_log(sys, "차단", "상승중 단계에서만 비상 냉각수를 투입할 수 있습니다.");
        return false;
    }
    if (sys->coolant_remaining_pct == 0U) {
        obs_log(sys, "경고", "비상 냉각수가 모두 소진되었습니다.");
        return false;
    }

    sys->coolant_remaining_pct = (sys->coolant_remaining_pct >= 35U)
        ? (uint8_t)(sys->coolant_remaining_pct - 35U) : 0U;
    sys->out_coolant_valve = true;
    sys->coolant_timer_ms = 2400U;
    obs_log(sys, "냉각", "비상 냉각수 솔레노이드 밸브 개방 완료");
    return true;
}

void obs_trigger_safe_abort(OBS_System *sys, const char *reason) {
    if (sys->state == OBS_STATE_SAFE_ABORT || sys->state == OBS_STATE_STAGE_SEPARATION) {
        return;
    }

    /* 즉각적인 물리 출력 차단: 엔진 밸브 폐쇄 + 비상정지 릴레이 활성화 */
    sys->out_engine_enable = false;
    sys->out_safe_abort_relay = true;
    sys->out_nozzle_cmd_x10 = 0;
    sys->throttle_percent = 0U;
    snprintf(sys->abort_reason, sizeof(sys->abort_reason), "%s", reason);

    if (sys->state != OBS_STATE_PAD_IDLE) {
        obs_transition_state(sys, OBS_STATE_SAFE_ABORT, reason);
    } else {
        obs_log(sys, "위험", reason);
    }
    obs_hal_write_outputs(sys);
}

/* ============================================================================
 * 4. 개별 CPU 노즐 각도 계산 (PD 자동 균형 제어)
 * ============================================================================ */
static void cpu_compute_step(
    OBS_CpuNode *cpu,
    int16_t tilt_x10,
    int16_t tilt_rate_x10,
    const OBS_ModeConfig *cfg,
    bool engine_active
) {
    if (cpu->status == CPU_STATUS_FROZEN || cpu->status == CPU_STATUS_REBOOTING) {
        cpu->cmd_valid = false;
        cpu->computed_cmd_x10 = 0;
        return;
    }

    /* 정상 또는 방사선 오류 상태라도 CPU는 살아있으므로 심장박동 갱신 */
    cpu->heartbeat_count += 1U;
    cpu->watchdog_silent_ms = 0U;
    cpu->cmd_valid = true;

    int16_t ideal_cmd_x10 = 0;
    if (engine_active) {
        /* 로켓 기울기(+)의 반대 방향(-)으로 노즐을 꺾어 수직 자세 유지 */
        int32_t raw_x1000 = -((int32_t)cfg->kp_x100 * (int32_t)tilt_x10 +
                              (int32_t)cfg->kd_x100 * (int32_t)tilt_rate_x10);
        int32_t rounded_x10 = (raw_x1000 >= 0) ? ((raw_x1000 + 50) / 100) : ((raw_x1000 - 50) / 100);
        ideal_cmd_x10 = clamp_i16(rounded_x10, -OBS_MAX_GIMBAL_DEG_X10, OBS_MAX_GIMBAL_DEG_X10);
    }

    if (cpu->status == CPU_STATUS_RADIATION_FAULT) {
        /* 우주 방사선 비트 반전으로 오염된 잘못된 노즐 명령 생성 */
        cpu->computed_cmd_x10 = clamp_i16(
            (int32_t)ideal_cmd_x10 + (int32_t)cpu->radiation_err_x10,
            -OBS_MAX_GIMBAL_DEG_X10,
            OBS_MAX_GIMBAL_DEG_X10
        );
    } else {
        cpu->computed_cmd_x10 = ideal_cmd_x10;
    }
}

/* ============================================================================
 * 5. [원리 3] 워치독(Watchdog) 감시 및 강제 재부팅 타이머
 * ============================================================================ */
static void update_watchdog_and_reboots(OBS_System *sys) {
    for (uint8_t i = 0U; i < OBS_CPU_COUNT; i++) {
        OBS_CpuNode *cpu = &sys->cpus[i];

        /* 먹통(프리징) 감지: 심장박동 중단 시간이 워치독 기준을 넘으면 즉시 리셋 핀 구동 */
        if (cpu->status == CPU_STATUS_FROZEN) {
            cpu->watchdog_silent_ms = (uint16_t)(cpu->watchdog_silent_ms + OBS_CONTROL_PERIOD_MS);
            if (cpu->watchdog_silent_ms >= sys->cfg.watchdog_timeout_ms) {
                char buf[128];
                cpu->status = CPU_STATUS_REBOOTING;
                cpu->reboot_remaining_ms = sys->cfg.reboot_duration_ms;
                cpu->watchdog_silent_ms = 0U;
                cpu->reset_pin_low = true; /* 물리 리셋 핀 LOW 구동 */
                sys->stat_watchdog_reboots += 1U;
                snprintf(
                    buf, sizeof(buf),
                    "[워치독 발동] CPU-%u 심장박동 중단 감지 -> 하드웨어 리셋 핀 구동 (%ums 재부팅)",
                    cpu->id, sys->cfg.reboot_duration_ms
                );
                obs_log(sys, "워치독", buf);
            }
        }
        /* 재부팅 진행 카운트다운 및 정상 복귀 */
        else if (cpu->status == CPU_STATUS_REBOOTING) {
            if (cpu->reboot_remaining_ms > OBS_CONTROL_PERIOD_MS) {
                cpu->reboot_remaining_ms = (uint16_t)(cpu->reboot_remaining_ms - OBS_CONTROL_PERIOD_MS);
            } else {
                char buf[128];
                cpu->reboot_remaining_ms = 0U;
                cpu->status = CPU_STATUS_NORMAL;
                cpu->radiation_err_x10 = 0;
                cpu->reset_pin_low = false; /* 리셋 해제 */
                snprintf(buf, sizeof(buf), "CPU-%u 재부팅 및 자가진단 완료 -> 투표 대열 복귀", cpu->id);
                obs_log(sys, "복구", buf);
            }
        }
    }
}

/* ============================================================================
 * 6. 이중 센서 검증 및 예비 센서 자동 전환 (스토크 스페이스 철학 핵심)
 * ============================================================================ */
static void select_validated_sensor(
    OBS_System *sys,
    const OBS_SensorPacket *sensors,
    int16_t *out_tilt_x10,
    int16_t *out_rate_x10
) {
    bool primary_ok = sensors->primary_sensor_valid;

    /* 엄격한 센서 값 검증: 물리 범위(±45도) 초과 또는 0.1초 내 비현실적 급변(>20도) 감지 */
    if (sys->cfg.strict_sensor_check && primary_ok) {
        int16_t jump = abs_i16((int16_t)(sensors->primary_tilt_deg_x10 - sys->prev_valid_tilt_x10));
        if (abs_i16(sensors->primary_tilt_deg_x10) > 450 || jump > 200) {
            primary_ok = false;
        }
    }

    if (!primary_ok && sensors->backup_sensor_valid) {
        if (!sys->using_backup_sensor) {
            sys->using_backup_sensor = true;
            sys->stat_sensor_failovers += 1U;
            obs_log(sys, "센서전환", "주 센서 이상치 감지 -> 예비 자세 센서로 즉시 전환 완료!");
        }
        *out_tilt_x10 = sensors->backup_tilt_deg_x10;
        *out_rate_x10 = sensors->backup_tilt_rate_x10;
    } else if (primary_ok) {
        *out_tilt_x10 = sensors->primary_tilt_deg_x10;
        *out_rate_x10 = sensors->primary_tilt_rate_x10;
    } else {
        /* 주·예비 센서 모두 고장 시 안전 비상정지 */
        *out_tilt_x10 = 0;
        *out_rate_x10 = 0;
        obs_trigger_safe_abort(sys, "주·예비 자세 센서 동시 고장");
        return;
    }

    sys->prev_valid_tilt_x10 = *out_tilt_x10;
}

/* ============================================================================
 * 7. [원리 2] 3중화 CPU 다수결 투표기 (TMR Voter)
 *    if (cpu1_cmd == cpu2_cmd)      execute(cpu1_cmd);
 *    else if (cpu2_cmd == cpu3_cmd) execute(cpu2_cmd);
 *    else if (cpu1_cmd == cpu3_cmd) execute(cpu1_cmd);
 *    else                           trigger_safe_abort();
 * ============================================================================ */
static bool commands_match(const OBS_CpuNode *a, const OBS_CpuNode *b) {
    if (!a->cmd_valid || !b->cmd_valid) return false;
    return (abs_i16((int16_t)(a->computed_cmd_x10 - b->computed_cmd_x10)) <= OBS_VOTE_TOLERANCE_X10);
}

static void isolate_faulty_cpu(OBS_System *sys, uint8_t idx) {
    OBS_CpuNode *bad = &sys->cpus[idx];
    if (bad->status == CPU_STATUS_RADIATION_FAULT) {
        char buf[128];
        bad->status = CPU_STATUS_REBOOTING;
        bad->reboot_remaining_ms = sys->cfg.reboot_duration_ms;
        bad->radiation_err_x10 = 0;
        bad->reset_pin_low = true;
        sys->stat_radiation_defended += 1U;
        snprintf(
            buf, sizeof(buf),
            "[다수결 방어] 이상치 CPU-%u 자동 격리 및 %ums 고속 재부팅 개시",
            bad->id, sys->cfg.reboot_duration_ms
        );
        obs_log(sys, "투표", buf);
    }
}

static bool run_tmr_voter(OBS_System *sys) {
    const OBS_CpuNode *c1 = &sys->cpus[0];
    const OBS_CpuNode *c2 = &sys->cpus[1];
    const OBS_CpuNode *c3 = &sys->cpus[2];

    bool m12 = commands_match(c1, c2);
    bool m23 = commands_match(c2, c3);
    bool m13 = commands_match(c1, c3);

    if (m12 && m23) {
        /* 3대 모두 만장일치 */
        sys->last_vote.status = VOTE_UNANIMOUS;
        sys->last_vote.adopted_cmd_x10 = c1->computed_cmd_x10;
        sys->last_vote.agreed_mask = 0x07U; /* CPU 1, 2, 3 모두 일치 */
        sys->last_vote.isolated_cpu_index = -1;
        return true;
    } else if (m12) {
        /* CPU-1 == CPU-2 -> 채택, CPU-3 격리 */
        sys->last_vote.status = VOTE_MAJORITY_2_OF_3;
        sys->last_vote.adopted_cmd_x10 = c1->computed_cmd_x10;
        sys->last_vote.agreed_mask = 0x03U;
        sys->last_vote.isolated_cpu_index = 2;
        isolate_faulty_cpu(sys, 2U);
        return true;
    } else if (m23) {
        /* CPU-2 == CPU-3 -> 채택, CPU-1 격리 */
        sys->last_vote.status = VOTE_MAJORITY_2_OF_3;
        sys->last_vote.adopted_cmd_x10 = c2->computed_cmd_x10;
        sys->last_vote.agreed_mask = 0x06U;
        sys->last_vote.isolated_cpu_index = 0;
        isolate_faulty_cpu(sys, 0U);
        return true;
    } else if (m13) {
        /* CPU-1 == CPU-3 -> 채택, CPU-2 격리 */
        sys->last_vote.status = VOTE_MAJORITY_2_OF_3;
        sys->last_vote.adopted_cmd_x10 = c1->computed_cmd_x10;
        sys->last_vote.agreed_mask = 0x05U;
        sys->last_vote.isolated_cpu_index = 1;
        isolate_faulty_cpu(sys, 1U);
        return true;
    } else {
        /* 3대 의견 모두 불일치 또는 2대 이상 응답 불가 -> 즉시 안전 비상정지! */
        sys->last_vote.status = VOTE_DISAGREE_ABORT;
        sys->last_vote.adopted_cmd_x10 = 0;
        sys->last_vote.agreed_mask = 0x00U;
        sys->last_vote.isolated_cpu_index = -1;
        obs_trigger_safe_abort(sys, "3중화 CPU 다수결 투표 불일치 (과반수 확보 실패)");
        return false;
    }
}

/* ============================================================================
 * 8. [원리 4] 0.1초 주기 메인 중앙 제어 루프
 * ============================================================================ */
void obs_step_100ms(OBS_System *sys, const OBS_SensorPacket *sensors) {
    if (sys->state == OBS_STATE_SAFE_ABORT || sys->state == OBS_STATE_STAGE_SEPARATION) {
        return;
    }

    /* 카운트다운 진행 및 자동 이륙 전환 */
    if (sys->state == OBS_STATE_COUNTDOWN) {
        if (sys->countdown_ms > OBS_CONTROL_PERIOD_MS) {
            sys->countdown_ms = (uint16_t)(sys->countdown_ms - OBS_CONTROL_PERIOD_MS);
        } else {
            sys->countdown_ms = 0U;
            sys->out_engine_enable = true;
            sys->throttle_percent = 100U;
            obs_transition_state(sys, OBS_STATE_ASCENT, "카운트다운 0초 도달 · 주 엔진 점화");
        }
    }

    if (sys->state == OBS_STATE_ASCENT) {
        sys->mission_time_ms += OBS_CONTROL_PERIOD_MS;
    }

    /* 비상 냉각수 분사 타이머 관리 */
    if (sys->out_coolant_valve) {
        if (sys->coolant_timer_ms > OBS_CONTROL_PERIOD_MS) {
            sys->coolant_timer_ms = (uint16_t)(sys->coolant_timer_ms - OBS_CONTROL_PERIOD_MS);
        } else {
            sys->coolant_timer_ms = 0U;
            sys->out_coolant_valve = false;
        }
    }

    /* 1단계: 워치독 감시 및 재부팅 카운트다운 갱신 */
    update_watchdog_and_reboots(sys);

    /* 2단계: 주/예비 센서 값 검증 및 선택 */
    int16_t measured_tilt_x10 = 0;
    int16_t measured_rate_x10 = 0;
    select_validated_sensor(sys, sensors, &measured_tilt_x10, &measured_rate_x10);
    if (sys->state == OBS_STATE_SAFE_ABORT) return;

    /* 3단계: CPU-1, CPU-2, CPU-3 독립 노즐 각도 계산 */
    bool engine_active = (sys->state == OBS_STATE_ASCENT);
    for (uint8_t i = 0U; i < OBS_CPU_COUNT; i++) {
        cpu_compute_step(&sys->cpus[i], measured_tilt_x10, measured_rate_x10, &sys->cfg, engine_active);
    }

    /* 4단계: 3중화 다수결 투표 실행 */
    if (!run_tmr_voter(sys)) {
        return;
    }
    sys->out_nozzle_cmd_x10 = sys->last_vote.adopted_cmd_x10;

    /* 5단계: 상승 중 안전 한계치(기울기·온도·연료·복합 경고) 및 1단 분리 판정 */
    if (engine_active) {
        /* 스토크 모드: 과열 경고 시 엔진 출력을 78%로 자동 감속해 안전 여유폭 확보 */
        if (sys->cfg.adaptive_margin && sensors->chamber_temp_c >= sys->cfg.temp_warn_c) {
            sys->throttle_percent = 78U;
        } else {
            sys->throttle_percent = 100U;
        }

        /* 연소실 온도 치명 한계 초과 검사 */
        if (sensors->chamber_temp_c >= sys->cfg.temp_abort_c) {
            obs_trigger_safe_abort(sys, "연소실 온도 안전 한계 초과 -> 엔진 자동 차단");
            return;
        }

        /* 기울기 치명 각도 초과 검사 */
        int16_t effective_tilt_abort = sys->cfg.adaptive_margin
            ? (int16_t)(sys->cfg.tilt_abort_deg_x10 + 20)
            : sys->cfg.tilt_abort_deg_x10;
        if (abs_i16(measured_tilt_x10) >= effective_tilt_abort) {
            obs_trigger_safe_abort(sys, "로켓 기울기 위험 각도 초과 -> 엔진 자동 차단");
            return;
        }

        /* 추진제 소진 검사 */
        if (sensors->fuel_percent == 0U) {
            obs_trigger_safe_abort(sys, "추진제 조기 소진 -> 엔진 안전 차단");
            return;
        }

        /* 활성 경고 개수 집계 (정통 항공우주 모드의 복합 경고 즉시 중단 판단) */
        uint8_t warnings = 0U;
        bool cpu_impaired = false;
        for (uint8_t i = 0U; i < OBS_CPU_COUNT; i++) {
            if (sys->cpus[i].status != CPU_STATUS_NORMAL) cpu_impaired = true;
        }
        if (cpu_impaired) warnings++;
        if (abs_i16(measured_tilt_x10) >= sys->cfg.tilt_warn_deg_x10) warnings++;
        if (sensors->chamber_temp_c >= sys->cfg.temp_warn_c) warnings++;
        sys->active_warning_count = warnings;

        if (warnings >= sys->cfg.multi_warn_abort_limit) {
            obs_trigger_safe_abort(
                sys,
                "보수적 안전 규칙 발동 (복합 경고 2건 이상 동시 발생)"
            );
            return;
        }

        /* 목표 고도 도달 시 1단 분리 완료 */
        if (sensors->altitude_m >= OBS_TARGET_SEPARATION_ALT_M) {
            sys->out_engine_enable = false;
            sys->out_nozzle_cmd_x10 = 0;
            sys->throttle_percent = 0U;
            obs_transition_state(sys, OBS_STATE_STAGE_SEPARATION, "목표 고도 70,000 미터 도달");
        }
    }

    /* 6단계: 최종 확정된 명령을 실제 하드웨어 출력 핀으로 송출 */
    obs_hal_write_outputs(sys);
}

/* ============================================================================
 * 9. 테스트용 고장 주입 인터페이스 & 하드웨어 출력 HAL 훅
 * ============================================================================ */
bool obs_inject_radiation_fault(OBS_System *sys, uint8_t cpu_index, int16_t error_deg_x10) {
    if (cpu_index >= OBS_CPU_COUNT) return false;
    OBS_CpuNode *cpu = &sys->cpus[cpu_index];
    if (cpu->status != CPU_STATUS_NORMAL) return false;

    cpu->status = CPU_STATUS_RADIATION_FAULT;
    cpu->radiation_err_x10 = error_deg_x10;
    return true;
}

bool obs_inject_cpu_freeze(OBS_System *sys, uint8_t cpu_index) {
    if (cpu_index >= OBS_CPU_COUNT) return false;
    OBS_CpuNode *cpu = &sys->cpus[cpu_index];
    if (cpu->status != CPU_STATUS_NORMAL) return false;

    cpu->status = CPU_STATUS_FROZEN;
    cpu->cmd_valid = false;
    cpu->watchdog_silent_ms = 0U;
    return true;
}

/* 실제 MCU(STM32 등) 포팅 시 이 함수 내부에 PWM/GPIO 레지스터 쓰기 코드를 연결합니다. */
void obs_hal_write_outputs(const OBS_System *sys) {
    (void)sys;
    /* 예시 (실제 STM32 보드 포팅 시):
     * HAL_PWM_SetAngle(PIN_NOZZLE_GIMBAL_PWM_OUT, sys->out_nozzle_cmd_x10);
     * HAL_GPIO_Write(PIN_ENGINE_VALVE_EN_OUT, sys->out_engine_enable);
     * HAL_GPIO_Write(PIN_SAFE_ABORT_RELAY_OUT, sys->out_safe_abort_relay);
     * HAL_GPIO_Write(PIN_EMERGENCY_COOLANT_OUT, sys->out_coolant_valve);
     */
}
