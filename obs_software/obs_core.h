/**
 * ============================================================================
 * obs_core.h — 로켓 중앙 장치 OBS(OBC) 소프트웨어 인터페이스 및 데이터 구조체
 * ============================================================================
 */

#ifndef OBS_CORE_H
#define OBS_CORE_H

#include "obs_config.h"

/* ============================================================================
 * 1. 센서 입력 패킷 (주 센서 + 예비 센서 이중화)
 * ============================================================================ */
typedef struct {
    /* 주 자세 센서(Primary IMU) 측정값 */
    int16_t primary_tilt_deg_x10;      /* 기울기 (0.1도 단위, 예: +125 = +12.5도) */
    int16_t primary_tilt_rate_x10;     /* 기울기 각속도 (0.1도/초 단위) */
    bool    primary_sensor_valid;      /* 주 센서 CRC/자체진단 정상 여부 */

    /* 예비 자세 센서(Backup IMU) 측정값 */
    int16_t backup_tilt_deg_x10;
    int16_t backup_tilt_rate_x10;
    bool    backup_sensor_valid;

    /* 추진 및 비행 상태 센서 */
    int16_t chamber_temp_c;            /* 연소실 온도 (섭씨) */
    int32_t altitude_m;                /* 현재 고도 (미터) */
    uint8_t fuel_percent;              /* 연료 잔량 (0~100 %) */
} OBS_SensorPacket;

/* ============================================================================
 * 2. 개별 가상/물리 CPU 노드 상태 구조체
 * ============================================================================ */
typedef struct {
    uint8_t       id;                  /* 1, 2, 3 */
    OBS_CpuStatus status;              /* 정상 / 방사선 오류 / 먹통 / 재부팅 중 */
    int16_t       computed_cmd_x10;    /* 계산된 노즐 각도 (0.1도 단위) */
    bool          cmd_valid;           /* 이번 주기에 유효한 명령을 냈는지 여부 */
    int16_t       radiation_err_x10;   /* 방사선 오류 주입 시 오차값 */
    uint32_t      heartbeat_count;     /* 누적 심장박동 수 */
    uint32_t      last_seen_heartbeat; /* 직전 제어 주기에서 워치독이 확인한 심장박동 수 */
    uint16_t      watchdog_silent_ms;  /* 심장박동이 끊긴 경과 시간 (ms) */
    uint16_t      reboot_remaining_ms; /* 재부팅 완료까지 남은 시간 (ms) */
    bool          reset_pin_low;       /* 하드웨어 리셋 핀 구동 여부 (true = LOW 리셋중) */
} OBS_CpuNode;

/* ============================================================================
 * 3. 다수결 투표(TMR) 결과 구조체
 * ============================================================================ */
typedef struct {
    OBS_VoteStatus status;             /* 만장일치 / 2대 다수결 / 불일치 비상정지 */
    int16_t        adopted_cmd_x10;    /* 최종 채택된 노즐 명령 (0.1도 단위) */
    uint8_t        agreed_mask;        /* 일치한 CPU 비트마스크 (bit0=CPU1, bit1=CPU2, bit2=CPU3) */
    int8_t         isolated_cpu_index; /* 격리된 CPU 인덱스 (0~2, 없으면 -1) */
} OBS_VoteResult;

/* ============================================================================
 * 4. 고정 크기 블랙박스 로그 항목 (동적 메모리 미사용)
 * ============================================================================ */
typedef struct {
    uint32_t timestamp_ms;
    char     tag[16];
    char     message[128];
} OBS_BlackboxEntry;

/* ============================================================================
 * 5. 중앙 장치 OBS(OBC) 전체 제어기 객체
 * ============================================================================ */
typedef struct {
    OBS_State          state;
    OBS_ModeConfig     cfg;
    uint32_t           mission_time_ms;
    uint16_t           countdown_ms;

    /* 3중화 컴퓨터 배열 */
    OBS_CpuNode        cpus[OBS_CPU_COUNT];
    OBS_VoteResult     last_vote;

    /* 센서 이중화 및 능동 여유폭 상태 */
    bool               using_backup_sensor;
    int16_t            prev_valid_tilt_x10;
    uint8_t            throttle_percent;       /* 엔진 출력 0~100% */
    uint8_t            active_warning_count;

    /* 실제 하드웨어 구동기/릴레이 출력 레지스터 */
    int16_t            out_nozzle_cmd_x10;     /* PIN_NOZZLE_GIMBAL_PWM_OUT */
    bool               out_engine_enable;      /* PIN_ENGINE_VALVE_EN_OUT */
    bool               out_safe_abort_relay;   /* PIN_SAFE_ABORT_RELAY_OUT */
    bool               out_coolant_valve;      /* PIN_EMERGENCY_COOLANT_OUT */
    uint16_t           coolant_timer_ms;
    uint8_t            coolant_remaining_pct;

    /* 방어 통계 및 종료 사유 */
    uint16_t           stat_radiation_defended;
    uint16_t           stat_watchdog_reboots;
    uint16_t           stat_sensor_failovers;
    uint16_t           stat_blocked_commands;
    char               abort_reason[128];

    /* 고정 크기 순환 블랙박스 버퍼 */
    OBS_BlackboxEntry  blackbox[OBS_BLACKBOX_CAPACITY];
    uint32_t           blackbox_count;
} OBS_System;

/* ============================================================================
 * 6. 공개 API 함수 선언
 * ============================================================================ */

/* 중앙 장치 초기화 및 철학 모드 설정 */
void obs_init(OBS_System *sys, OBS_PhilosophyMode mode);
const OBS_ModeConfig *obs_get_mode_config(OBS_PhilosophyMode mode);
const char *obs_state_name(OBS_State state);

/* 상태 머신 제어 (허용되지 않은 단계 전환은 자동 차단) */
bool obs_is_transition_allowed(OBS_State from, OBS_State to);
bool obs_transition_state(OBS_System *sys, OBS_State next_state, const char *reason);
bool obs_command_launch(OBS_System *sys);
bool obs_command_clear_pad_abort(OBS_System *sys);
bool obs_command_coolant(OBS_System *sys);
void obs_trigger_safe_abort(OBS_System *sys, const char *reason);

/* 0.1초(100ms) 주기 중앙 제어 루프 (센서 검증 -> 3중화 투표 -> 워치독 -> 안전 감시 -> 출력) */
void obs_step_100ms(OBS_System *sys, const OBS_SensorPacket *sensors);

/* 테스트 및 시뮬레이션용 고장 주입 함수 */
bool obs_inject_radiation_fault(OBS_System *sys, uint8_t cpu_index, int16_t error_deg_x10);
bool obs_inject_cpu_freeze(OBS_System *sys, uint8_t cpu_index);

/* 하드웨어 출력 추상화 계층 (실제 보드 포팅 시 PWM/GPIO 레지스터 쓰기로 교체) */
void obs_hal_write_outputs(const OBS_System *sys);

#endif /* OBS_CORE_H */
