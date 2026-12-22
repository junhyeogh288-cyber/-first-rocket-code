/**
 * ============================================================================
 * obs_config.h — 로켓 중앙 장치 OBS(On-Board System / OBC) 하드웨어 핀맵 및 안전 설정
 * ============================================================================
 *
 * 항공우주 임베디드 코딩 원칙(동적 메모리 할당 배제, 고정 크기 순환 버퍼,
 * 고정소수점 정수 연산 등)을 참고하여 작성한 교육·프로토타입용 비행 제어 설정입니다.
 */

#ifndef OBS_CONFIG_H
#define OBS_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * 1. 제어 주기 및 고정소수점 단위 정의
 *    임베디드 비행 컴퓨터에서는 부동소수점 비교 오차를 막기 위해
 *    각도를 '0.1도 단위 정수(x10)'로 표현하는 경우가 많습니다.
 *    예: +15.0도 = +150, -4.2도 = -42
 * ============================================================================ */

#define OBS_CPU_COUNT                 3U     /* 3중화 비행 컴퓨터 수 (CPU-1, CPU-2, CPU-3) */
#define OBS_CONTROL_PERIOD_MS         100U   /* 제어 및 다수결 투표 주기: 100ms (0.1초, 10Hz) */
#define OBS_MAX_GIMBAL_DEG_X10        150    /* 엔진 노즐 최대 꺾임 각도: ±15.0도 */
#define OBS_VOTE_TOLERANCE_X10        1      /* 다수결 일치 허용 오차: ±0.1도 */
#define OBS_TARGET_SEPARATION_ALT_M   70000  /* 1단 분리 목표 고도: 70,000 미터 */
#define OBS_BLACKBOX_CAPACITY         64U    /* 블랙박스 순환 버퍼 최대 기록 수 */
#define OBS_SENSOR_HW_MAX_DEG_X10     1800   /* 센서 물리 유효 한계: ±180.0도 (±32768 등 고장값 차단) */
#define OBS_SENSOR_HW_MAX_RATE_X10    5000   /* 각속도 센서 물리 유효 한계: ±500.0도/초 */
#define OBS_STOKE_MAX_TILT_DEG_X10    450    /* 스토크 모드 엄격 자세 검증 한계: ±45.0도 */
#define OBS_STOKE_MAX_JUMP_DEG_X10    200    /* 스토크 모드 0.1초당 최대 허용 급변량: 20.0도 */

/* ============================================================================
 * 2. 중앙 장치(MCU / FPGA) 물리 핀맵 정의 (하드웨어 배선 기준)
 * ============================================================================ */

#define PIN_CPU1_HEARTBEAT_IN         10U    /* CPU-1 생존 신호(심장박동) 입력 핀 */
#define PIN_CPU2_HEARTBEAT_IN         11U    /* CPU-2 생존 신호(심장박동) 입력 핀 */
#define PIN_CPU3_HEARTBEAT_IN         12U    /* CPU-3 생존 신호(심장박동) 입력 핀 */

#define PIN_CPU1_RESET_N_OUT          20U    /* CPU-1 강제 재부팅 출력 핀 (LOW 시 리셋) */
#define PIN_CPU2_RESET_N_OUT          21U    /* CPU-2 강제 재부팅 출력 핀 (LOW 시 리셋) */
#define PIN_CPU3_RESET_N_OUT          22U    /* CPU-3 강제 재부팅 출력 핀 (LOW 시 리셋) */

#define PIN_NOZZLE_GIMBAL_PWM_OUT     30U    /* 유압 노즐 구동기 PWM 제어 출력 핀 */
#define PIN_ENGINE_VALVE_EN_OUT       31U    /* 주 엔진 추진제 밸브 개방(활성화) 핀 */
#define PIN_SAFE_ABORT_RELAY_OUT      32U    /* 비상정지 안전 차단 릴레이 출력 핀 */
#define PIN_EMERGENCY_COOLANT_OUT     33U    /* 비상 냉각수 솔레노이드 밸브 핀 */

/* ============================================================================
 * 3. 비행 상태 단계 (State Machine)
 *    허용 순서: [발사대기] -> [카운트다운] -> [상승중] -> [1단 분리 완료] 또는 [비상정지]
 * ============================================================================ */

typedef enum {
    OBS_STATE_PAD_IDLE = 0,          /* 발사대기 */
    OBS_STATE_COUNTDOWN = 1,         /* 카운트다운 */
    OBS_STATE_ASCENT = 2,            /* 상승중 */
    OBS_STATE_STAGE_SEPARATION = 3,  /* 1단 분리 완료 */
    OBS_STATE_SAFE_ABORT = 4         /* 비상정지 (엔진 강제 차단) */
} OBS_State;

/* 개별 CPU 노드 상태 */
typedef enum {
    CPU_STATUS_NORMAL = 0,           /* 정상 작동 */
    CPU_STATUS_RADIATION_FAULT = 1,  /* 방사선 오류 (비트 반전으로 이상값 출력) */
    CPU_STATUS_FROZEN = 2,           /* 먹통 (심장박동 중단) */
    CPU_STATUS_REBOOTING = 3         /* 격리 후 재부팅 중 */
} OBS_CpuStatus;

/* 다수결 투표(TMR) 결과 유형 */
typedef enum {
    VOTE_UNANIMOUS = 0,              /* 3대 모두 만장일치 */
    VOTE_MAJORITY_2_OF_3 = 1,        /* 2대 일치 채택 + 1대 격리/오프라인 */
    VOTE_DISAGREE_ABORT = 2          /* 과반수 확보 실패 -> 즉시 비상정지 */
} OBS_VoteStatus;

/* 회사별 비행 컴퓨터 철학 비교 모드 */
typedef enum {
    OBS_MODE_SPACEX = 0,             /* 스페이스X 모드: 2초 고속 재부팅, 극한의 생존성 */
    OBS_MODE_STOKE = 1,              /* 스토크 스페이스 모드: 이중 센서 검증, 여유폭 자동 조절 */
    OBS_MODE_AEROSPACE = 2           /* 정통 항공우주 모드: 보수적 한계치, 경고 2건 즉시 중단 */
} OBS_PhilosophyMode;

/* 모드별 안전 한계치 및 제어 파라미터 구조체 */
typedef struct {
    OBS_PhilosophyMode mode;
    const char *name;
    uint16_t reboot_duration_ms;     /* 고장 CPU 재부팅 소요 시간 (ms) */
    uint16_t watchdog_timeout_ms;    /* 심장박동 중단 후 워치독 발동 기준 (ms) */
    int16_t  tilt_warn_deg_x10;      /* 기울기 경고 한계 (0.1도 단위) */
    int16_t  tilt_abort_deg_x10;     /* 기울기 즉시 비상정지 한계 (0.1도 단위) */
    int16_t  temp_warn_c;            /* 연소실 온도 경고 한계 (섭씨) */
    int16_t  temp_abort_c;           /* 연소실 온도 즉시 비상정지 한계 (섭씨) */
    uint8_t  multi_warn_abort_limit; /* 동시 경고 몇 건 이상 시 즉시 중단 (255 = 미적용) */
    bool     strict_sensor_check;    /* 엄격한 센서 검증 및 예비 센서 전환 여부 */
    bool     adaptive_margin;        /* 이상 시 출력/여유폭 자동 조절 여부 */
    int16_t  kp_x100;                /* 비례 제어 이득 (x100 정수: 135 = 1.35) */
    int16_t  kd_x100;                /* 미분 제어 이득 (x100 정수: 95 = 0.95) */
} OBS_ModeConfig;

#endif /* OBS_CONFIG_H */
