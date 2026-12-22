/**
 * ============================================================================
 * obc.js — 로켓 비행 컴퓨터(OBC: On-Board Computer) 핵심 두뇌 및 물리 시뮬레이터
 * ============================================================================
 *
 * 이 파일은 화면(UI)과 완전히 분리된 순수 비행 컴퓨터 로직을 담당합니다.
 * 실제 우주 발사체에 탑재되는 4가지 핵심 원리를 이해하기 쉽게 구현했습니다:
 *   1. 상태 머신 (State Machine)       : 정해진 비행 단계 순서만 허용, 잘못된 명령 차단
 *   2. 3중화 CPU 다수결 투표 (TMR)     : 3대의 컴퓨터 중 2대 이상 일치 명령만 채택
 *   3. 워치독 (Watchdog) 감시 타이머    : CPU 심장박동이 멈추면 감지 후 즉시 강제 재부팅
 *   4. 자동 균형 제어 & 안전 감시       : 돌풍 시 노즐을 반대 방향으로 꺾고, 과열/기울기 위험 시 엔진 차단
 */

(function (global) {
  'use strict';

  // ==========================================================================
  // 1. 핵심 상수 정의 (상태 단계, CPU 상태, 회사별 철학 모드)
  // ==========================================================================

  /**
   * 비행 상태 단계 (State Machine)
   * 로켓은 반드시 허용된 순서로만 상태가 바뀝니다.
   */
  const MISSION_STATES = {
    PAD_IDLE: '발사대기',
    COUNTDOWN: '카운트다운',
    ASCENT: '상승중',
    STAGE_SEPARATION: '1단 분리 완료',
    EMERGENCY_ABORT: '비상정지'
  };

  /**
   * 허용된 상태 전환 규칙표
   * [발사대기] -> [카운트다운] -> [상승중] -> [1단 분리 완료] 또는 [비상정지]
   * 이 표에 없는 상태 전환 요청은 비행 컴퓨터가 즉시 차단합니다.
   */
  const ALLOWED_TRANSITIONS = {
    [MISSION_STATES.PAD_IDLE]: [MISSION_STATES.COUNTDOWN],
    [MISSION_STATES.COUNTDOWN]: [MISSION_STATES.ASCENT, MISSION_STATES.EMERGENCY_ABORT],
    [MISSION_STATES.ASCENT]: [MISSION_STATES.STAGE_SEPARATION, MISSION_STATES.EMERGENCY_ABORT],
    [MISSION_STATES.STAGE_SEPARATION]: [],
    [MISSION_STATES.EMERGENCY_ABORT]: []
  };

  /**
   * 개별 CPU 상태 상수
   */
  const CPU_STATUS = {
    NORMAL: '정상',
    RADIATION_FAULT: '방사선 오류',
    FROZEN: '먹통',
    REBOOTING: '재부팅 중'
  };

  /**
   * 회사별 비행 컴퓨터 설계 철학 프리셋
   * 같은 고장 상황에서도 각 철학에 따라 대응 방식이 완전히 달라집니다.
   */
  const PHILOSOPHY_MODES = {
    spacex: {
      id: 'spacex',
      name: '스페이스X 모드',
      shortName: '스페이스X',
      badge: '극한의 생존성',
      description: '3중화 다수결 투표 + 고장 CPU 2초 고속 자동 재부팅으로 끝까지 임무를 완수합니다.',
      rebootDuration: 2.0,         // 격리 표시(0.4초) + 부팅(1.6초) = 총 2.0초 고속 복구
      isolationHold: 0.4,          // 이상치 확인 후 격리 상태 표시 시간(초)
      watchdogTimeout: 0.5,        // 심장박동 중단 후 워치독 강제 재부팅까지 시간(초)
      maxGimbalAngle: 15.0,        // 노즐 최대 꺾임 각도(도)
      tiltWarnLimit: 14.0,         // 기울기 경고 한계(도)
      tiltAbortLimit: 25.0,        // 기울기 즉시 비상정지 한계(도)
      tempWarnLimit: 3200,         // 연소실 온도 경고 한계(섭씨)
      tempAbortLimit: 3600,        // 연소실 온도 즉시 비상정지 한계(섭씨)
      multiWarningAbortCount: Infinity, // 경고가 2개 떠도 제어권이 살아있으면 비행 유지
      strictSensorValidation: false,
      adaptiveSafetyMargin: false,
      kp: 1.35,                    // 비례 제어 이득 (기울기에 비례해 노즐 꺾기)
      kd: 0.95                     // 미분 제어 이득 (기울어지는 속도 억제)
    },
    stoke: {
      id: 'stoke',
      name: '스토크 스페이스 모드',
      shortName: '스토크 스페이스',
      badge: '센서 이중 검증·능동 제어',
      description: '엄격한 센서 값 검증 + 주 센서 고장 시 예비 센서 즉시 전환 + 안전 여유폭 자동 조절.',
      rebootDuration: 2.4,         // 자가진단 포함 2.4초 재부팅
      isolationHold: 0.4,
      watchdogTimeout: 0.5,
      maxGimbalAngle: 15.0,
      tiltWarnLimit: 12.0,
      tiltAbortLimit: 22.0,
      tempWarnLimit: 3100,
      tempAbortLimit: 3500,
      multiWarningAbortCount: Infinity,
      strictSensorValidation: true, // 엄격한 센서 값 검증 & 예비 센서 자동 전환 활성화
      adaptiveSafetyMargin: true,   // 이상 징후 시 스로틀/안전 여유폭 자동 조절 활성화
      kp: 1.5,
      kd: 1.05
    },
    aerospace: {
      id: 'aerospace',
      name: '정통 항공우주 모드',
      shortName: '정통 항공우주',
      badge: '블루오리진·한화 스타일',
      description: '보수적인 안전 한계치를 적용하며, 2개 이상 경고가 동시 발생하면 즉시 안전 비상정지합니다.',
      rebootDuration: 3.5,         // 보수적인 정밀 메모리/무결성 점검 포함 3.5초
      isolationHold: 0.5,
      watchdogTimeout: 0.4,        // 먹통 감지 기준도 더 엄격함
      maxGimbalAngle: 15.0,
      tiltWarnLimit: 10.0,         // 보수적인 기울기 경고 기준
      tiltAbortLimit: 16.0,        // 보수적인 기울기 비상정지 기준
      tempWarnLimit: 3000,         // 보수적인 온도 경고 기준
      tempAbortLimit: 3300,        // 보수적인 온도 비상정지 기준
      multiWarningAbortCount: 2,   // 경고 2개 이상 동시 발생 시 무리하지 않고 즉시 비상정지!
      strictSensorValidation: false,
      adaptiveSafetyMargin: false,
      kp: 1.25,
      kd: 0.9
    }
  };

  // 목표 1단 분리 고도 (실제 궤도 발사체 1단 분리 고도인 70,000 미터 = 70km)
  const TARGET_SEPARATION_ALTITUDE = 70000;
  // 비행 컴퓨터 제어 주기 (0.1초 = 초당 10회 투표 및 제어)
  const OBC_CYCLE_INTERVAL = 0.1;
  // 기본 연소실 정상 운전 온도(섭씨)
  const NOMINAL_CHAMBER_TEMP = 2780;
  // 지상 대기 온도(섭씨)
  const AMBIENT_TEMP = 24;

  // 숫자 범위를 [min, max] 사이로 제한하는 도우미 함수
  function clamp(value, min, max) {
    return Math.max(min, Math.min(max, value));
  }

  // 소수점 1자리로 깔끔하게 반올림하는 도우미 함수
  function round1(value) {
    return Math.round(value * 10) / 10;
  }

  // ==========================================================================
  // 2. 개별 가상 비행 컴퓨터 (CPU 노드) 클래스
  // ==========================================================================

  /**
   * 3중화 시스템의 개별 컴퓨터 1대(CPU-1, CPU-2, CPU-3)를 표현합니다.
   * 각 CPU는 독립적으로 자세를 계산하고, 매 주기 심장박동(Heartbeat) 신호를 보냅니다.
   */
  class FlightCPU {
    constructor(id) {
      this.id = id;
      this.name = `CPU-${id}`;
      this.reset();
    }

    reset() {
      this.status = CPU_STATUS.NORMAL;
      this.computedAngle = 0.0;        // 이 CPU가 계산한 노즐 꺾임 각도(도)
      this.radiationOffset = 0.0;      // 우주 방사선(비트 반전)으로 오염된 오차 값
      this.faultFrozen = false;        // 내부 프리징 주입 여부 (워치독은 이 값을 직접 보지 않음)
      this.heartbeatCount = 0;         // 누적 심장박동 횟수
      this.lastSeenHeartbeat = 0;      // 직전 주기에서 워치독이 관측한 심장박동 수
      this.heartbeatStalled = false;   // 관측된 심장박동 정지 여부
      this.heartbeatPulse = false;     // 화면 깜빡임 애니메이션용 토글 신호
      this.watchdogSilentTime = 0.0;   // 심장박동이 끊긴 경과 시간(초)
      this.isolationTimer = 0.0;       // 방사선 오류 확인 후 재부팅 전환 대기 시간(초)
      this.rebootRemaining = 0.0;      // 재부팅 완료까지 남은 시간(초)
      this.rebootTotal = 2.0;          // 재부팅 총 소요 시간(초)
      this.isIsolated = false;         // 다수결 투표에서 격리되었는지 여부
      this.lastVoteRole = '일치';       // 마지막 투표에서의 역할 (일치 / 소수 격리 / 무응답 / 복구중)
    }

    /**
     * 0.1초마다 호출되는 개별 CPU의 노즐 각도 계산 함수
     * @param {number} measuredTilt      센서가 측정한 현재 로켓 기울기(도)
     * @param {number} measuredTiltRate  센서가 측정한 기울어지는 속도(도/초)
     * @param {object} mode              현재 선택된 회사 철학 모드 설정
     * @param {boolean} engineActive     엔진이 켜져 상승 중인지 여부
     * @returns {number|null}            계산된 노즐 꺾임 각도(도), 응답 불가 시 null
     */
    computeCommand(measuredTilt, measuredTiltRate, mode, engineActive) {
      // 1) 재부팅 중인 상태: 운영체제와 제어 로직을 다시 불러오는 중
      if (this.status === CPU_STATUS.REBOOTING) {
        this.computedAngle = null;
        this.lastVoteRole = '재부팅 중';
        return null;
      }

      // 2) 먹통(프리징) 상태: 심장박동도 멈추고 계산 명령도 보내지 못함
      if (this.faultFrozen) {
        this.computedAngle = null;
        this.lastVoteRole = '응답 없음';
        return null;
      }

      // 3) 살아있는 CPU: 심장박동 송출
      this.heartbeatCount += 1;
      this.heartbeatPulse = !this.heartbeatPulse;

      // 상승 중일 때는 자동 균형 제어(PD 제어)로 로켓 기울기의 반대 방향으로 노즐을 꺾음
      let idealAngle = 0.0;
      if (engineActive) {
        // 스토크 스페이스 모드: 큰 기울기(4도 이상)에서 자세 복원 제어 이득을 15% 강화
        const gainBoost = mode.adaptiveSafetyMargin && Math.abs(measuredTilt) >= 4.0 ? 1.15 : 1.0;
        const kpEff = mode.kp * gainBoost;
        const kdEff = mode.kd * gainBoost;
        const rawCmd = -(kpEff * measuredTilt + kdEff * measuredTiltRate);
        idealAngle = round1(clamp(rawCmd, -mode.maxGimbalAngle, mode.maxGimbalAngle));
      }

      // 내부 status와 무관하게 실제 메모리 오염(radiationOffset)이 있으면 잘못된 값을 출력
      if (this.radiationOffset !== 0.0) {
        const corrupted = clamp(
          idealAngle + this.radiationOffset,
          -mode.maxGimbalAngle,
          mode.maxGimbalAngle
        );
        this.computedAngle = round1(corrupted);
        return this.computedAngle;
      }

      // 정상 계산 결과 반환
      this.computedAngle = idealAngle;
      return this.computedAngle;
    }
  }

  // ==========================================================================
  // 3. 통합 로켓 비행 컴퓨터(OBC) & 시뮬레이션 엔진 클래스
  // ==========================================================================

  class RocketOBCSimulator {
    constructor() {
      // 기본 모드는 스페이스X 모드
      this.modeId = 'spacex';
      this.mode = PHILOSOPHY_MODES[this.modeId];

      // 3중화 컴퓨터(CPU-1, CPU-2, CPU-3) 생성
      this.cpus = [new FlightCPU(1), new FlightCPU(2), new FlightCPU(3)];

      // UI로 이벤트/로그를 전달하기 위한 콜백 저장소
      this.listeners = {
        log: [],
        missionEnd: [],
        stateChange: [],
        blockedCommand: []
      };

      this.reset();
    }

    /**
     * 이벤트 리스너 등록 (ui.js에서 로그나 팝업을 띄울 때 구독)
     */
    on(eventName, callback) {
      if (this.listeners[eventName]) {
        this.listeners[eventName].push(callback);
      }
    }

    emit(eventName, payload) {
      if (!this.listeners[eventName]) return;
      this.listeners[eventName].forEach((cb) => cb(payload));
    }

    /**
     * 전체 시뮬레이션 및 비행 컴퓨터 초기화 (리셋)
     */
    reset() {
      this.state = MISSION_STATES.PAD_IDLE;
      this.paused = false;

      // 시간 관련 변수
      this.missionTime = 0.0;         // 총 비행(임무) 경과 시간(초)
      this.countdownRemaining = 3.0;  // 카운트다운 3초
      this.obcAccumulator = 0.0;      // 0.1초 주기 타이머 누적기
      this.stageSepAnimTime = 0.0;    // 1단 분리 후 애니메이션 경과 시간

      // 로켓 물리 상태 (고도, 속도, 연료, 자세, 온도)
      this.altitude = 0.0;            // 고도 (미터)
      this.maxAltitude = 0.0;         // 최고 도달 고도 (미터)
      this.velocity = 0.0;            // 상승 속도 (초속 미터)
      this.maxVelocity = 0.0;         // 최고 비행 속도 (초속 미터)
      this.fuel = 100.0;              // 연료 잔량 (%)
      this.throttle = 0.0;            // 엔진 출력 비율 (0.0 ~ 1.0)
      this.chamberTemp = AMBIENT_TEMP; // 연소실 온도 (섭씨)

      // 자세 및 노즐 제어 상태
      this.tiltAngle = 0.0;           // 로켓 기울기 (도, +오른쪽 / -왼쪽)
      this.tiltVelocity = 0.0;        // 로켓 기울기 각속도 (도/초)
      this.adoptedNozzleAngle = 0.0;  // 다수결 투표로 최종 채택된 노즐 각도 (도)
      this.actualNozzleAngle = 0.0;   // 유압 구동기 반응 후 실제 노즐 각도 (도)

      // 외란 및 비상 대응 상태
      this.windTorque = 0.0;          // 현재 작용 중인 돌풍 토크
      this.windDirection = 1;         // 돌풍 방향 (+1: 오른쪽으로 밀침, -1: 왼쪽으로 밀침)
      this.gustVisualTimer = 0.0;     // 캔버스 돌풍 시각화 타이머
      this.gustRecoveryTracking = false; // 돌풍 후 수직 복구 추적 플래그
      this.overheatActive = false;    // 연소실 과열 고장 활성 여부
      this.coolantRemaining = 100;    // 비상 냉각수 잔량 (%)
      this.coolantSprayTimer = 0.0;   // 냉각수 분사 지속 시간(초)

      // 스토크 스페이스 모드용 센서 이중화 및 안전 여유폭 상태
      this.primarySensorHealth = '정상';   // '정상' | '이상 감지(격리)'
      this.backupSensorHealth = '대기';    // '대기' | '활성(운용중)'
      this.activeSensorName = '주 센서';
      this.primarySensorFaultBias = 0.0;  // 주 자세 센서 오류(스파이크) 모사 값
      this.lastValidatedTilt = 0.0;       // 직전 주기 정상 검증 기울기(도)
      this.hasHadGust = false;            // 돌풍 좌우 교대 방향 플래그
      this.adaptiveMarginActive = false;  // 능동 안전 여유폭 조절 가동 여부
      this.adaptiveMarginNote = '기본 여유폭 유지';
      this.effectiveTiltAbort = this.mode.tiltAbortLimit;
      this.effectiveTempAbort = this.mode.tempAbortLimit;

      // 다수결 투표(TMR) 최신 결과 요약
      this.lastVote = {
        status: '만장일치',          // '만장일치' | '다수결 채택' | '투표 불일치' | '점검 보류'
        level: 'normal',            // 'normal' | 'warning' | 'danger'
        adoptedAngle: 0.0,
        agreedCpus: ['CPU-1', 'CPU-2', 'CPU-3'],
        isolatedCpu: null,
        summary: '3대 모두 일치 (0.0 도) — 발사대기 정상 점검 중'
      };

      // 현재 활성 경고 목록 (정통 항공우주 모드의 '2개 이상 경고 시 비상정지' 판단에 사용)
      this.activeWarnings = [];
      this.lastWarningSignature = '';

      // 블랙박스 임무 리포트용 통계 및 결과 데이터
      this.missionEnded = false;
      this.missionOutcome = null; // 'SUCCESS' | 'ABORT'
      this.endReason = '';
      this.endDetail = '';
      this.stats = {
        faultsInjected: 0,
        faultsDefended: 0,
        radiationDefended: 0,
        watchdogDefended: 0,
        sensorSwitchCount: 0,
        gustRecovered: 0,
        coolantDefended: 0,
        blockedCommands: 0
      };

      // 비행 컴퓨터 블랙박스 로그 배열
      this.logs = [];

      // CPU 3대 초기화
      this.cpus.forEach((cpu) => cpu.reset());

      this.addLog(
        '정상',
        `비행 컴퓨터 초기화 완료 · 현재 철학: [${this.mode.name}] (제어 주기 0.1초)`
      );
      this.emit('stateChange', { from: null, to: this.state });
    }

    /**
     * 회사별 비행 컴퓨터 철학 모드 전환 (발사대기 상태에서만 허용)
     */
    setMode(modeId) {
      if (!PHILOSOPHY_MODES[modeId]) return false;
      if (this.state !== MISSION_STATES.PAD_IDLE) {
        this.blockCommand(
          '철학 모드 변경',
          `비행 컴퓨터 철학은 '발사대기' 단계에서만 변경할 수 있습니다. (현재: ${this.state})`
        );
        return false;
      }
      if (this.modeId === modeId) return true;

      this.modeId = modeId;
      this.mode = PHILOSOPHY_MODES[modeId];
      this.effectiveTiltAbort = this.mode.tiltAbortLimit;
      this.effectiveTempAbort = this.mode.tempAbortLimit;

      // 스토크 모드가 아니면 능동 조절 표시 초기화
      if (!this.mode.adaptiveSafetyMargin) {
        this.adaptiveMarginActive = false;
        this.adaptiveMarginNote = '고정 안전 기준 적용';
      } else {
        this.adaptiveMarginNote = '이상 감지 시 자동 여유폭 조절 대기';
      }

      this.addLog(
        '철학',
        `비행 컴퓨터 철학을 [${this.mode.name}]로 변경했습니다. (${this.mode.badge})`
      );
      return true;
    }

    /**
     * 일시정지 / 재개 전환
     */
    togglePause() {
      if (
        this.state === MISSION_STATES.PAD_IDLE ||
        this.state === MISSION_STATES.STAGE_SEPARATION ||
        this.state === MISSION_STATES.EMERGENCY_ABORT
      ) {
        this.blockCommand(
          '일시정지',
          `현재 '${this.state}' 단계에서는 일시정지할 수 없습니다.`
        );
        return false;
      }
      this.paused = !this.paused;
      this.addLog(
        '정상',
        this.paused ? '시뮬레이션을 일시정지했습니다.' : '시뮬레이션을 다시 재개합니다.'
      );
      return true;
    }

    // ========================================================================
    // 4. [원리 1] 상태 머신 (State Machine) — 엄격한 단계 전환 & 명령 차단
    // ========================================================================

    /**
     * 허용된 순서인지 검사한 뒤에만 상태를 전환합니다.
     */
    transitionState(nextState, reason) {
      const allowed = ALLOWED_TRANSITIONS[this.state] || [];
      if (!allowed.includes(nextState)) {
        this.blockCommand(
          `${nextState} 전환`,
          `상태 규칙 위반: '${this.state}' 단계에서 '${nextState}' 단계로 직접 이동할 수 없습니다.`
        );
        return false;
      }

      const prevState = this.state;
      this.state = nextState;
      this.addLog('상태', `비행 단계 전환: [${prevState}] → [${nextState}] (${reason})`);
      this.emit('stateChange', { from: prevState, to: nextState, reason });
      return true;
    }

    /**
     * 잘못된 비행 단계에서 들어온 명령을 차단하고 블랙박스에 기록합니다.
     */
    blockCommand(commandName, message) {
      this.stats.blockedCommands += 1;
      this.addLog('차단', `[명령 차단 · ${commandName}] ${message}`);
      this.emit('blockedCommand', { commandName, message });
    }

    /**
     * [발사 시작] 버튼 명령 처리
     */
    startLaunch() {
      if (this.state !== MISSION_STATES.PAD_IDLE) {
        this.blockCommand(
          '발사 시작',
          `현재 '${this.state}' 단계이므로 발사를 다시 시작할 수 없습니다.`
        );
        return false;
      }

      // 발사 전 3중화 CPU 건강 상태 확인 (최소 2대 정상이어야 발사 허용)
      const normalCount = this.cpus.filter((c) => c.status === CPU_STATUS.NORMAL).length;
      if (normalCount < 2) {
        this.blockCommand(
          '발사 시작',
          `정상 작동 중인 CPU가 ${normalCount}대뿐입니다. CPU 자동 복구 후 다시 발사하세요.`
        );
        return false;
      }

      this.countdownRemaining = 3.0;
      this.paused = false;
      this.transitionState(MISSION_STATES.COUNTDOWN, '사용자 발사 승인 · 3초 카운트다운 시작');
      return true;
    }

    /**
     * 안전한 비상정지(Safe Abort) 발동 — 엔진 즉시 차단 및 리포트 생성
     */
    triggerSafeAbort(reason, detail) {
      if (
        this.state === MISSION_STATES.EMERGENCY_ABORT ||
        this.state === MISSION_STATES.STAGE_SEPARATION
      ) {
        return;
      }

      // 발사대기 중에는 카운트다운 없이 비상정지로 바로 가지 않도록 상태 머신 준수
      if (this.state === MISSION_STATES.PAD_IDLE) {
        this.addLog('경고', `[지상 점검 보류] ${reason} — 발사대기 상태에서 복구를 대기합니다.`);
        return;
      }

      this.throttle = 0.0;
      this.overheatActive = false;
      this.adoptedNozzleAngle = 0.0;
      this.actualNozzleAngle = 0.0;
      this.transitionState(MISSION_STATES.EMERGENCY_ABORT, reason);
      this.addLog('위험', `🚨 비상정지(엔진 강제 차단) 발동! 사유: ${reason}`);

      this.finishMission('ABORT', reason, detail || reason);
    }

    /**
     * 임무 성공(1단 분리 완료) 처리
     */
    completeStageSeparation() {
      if (this.state !== MISSION_STATES.ASCENT) return;

      this.altitude = TARGET_SEPARATION_ALTITUDE;
      this.maxAltitude = Math.max(this.maxAltitude, this.altitude);
      this.throttle = 0.0;
      this.overheatActive = false;
      this.adoptedNozzleAngle = 0.0;

      this.transitionState(
        MISSION_STATES.STAGE_SEPARATION,
        `목표 고도 ${TARGET_SEPARATION_ALTITUDE.toLocaleString()} 미터 도달 · 주 엔진 정지 및 1단 분리`
      );
      this.addLog(
        '정상',
        `🎉 1단 분리 성공! 총 ${this.stats.faultsDefended}건의 고장/위험을 방어하며 궤도 투입 단계에 진입했습니다.`
      );

      const detail =
        this.stats.faultsDefended > 0
          ? `[${this.mode.name}]의 보호 체계가 총 ${this.stats.faultsDefended}회의 고장·외란을 성공적으로 극복하고 목표 고도 ${TARGET_SEPARATION_ALTITUDE.toLocaleString()} 미터에서 1단 분리를 완수했습니다.`
          : `[${this.mode.name}]로 비행 컴퓨터 3중화 제어와 자세 균형을 완벽하게 유지하며 목표 고도 ${TARGET_SEPARATION_ALTITUDE.toLocaleString()} 미터에서 1단 분리를 완수했습니다.`;

      this.finishMission('SUCCESS', '목표 고도 도달 및 1단 분리 성공', detail);
    }

    /**
     * 임무 종료 시 블랙박스 리포트 데이터를 확정하고 UI에 알림
     */
    finishMission(outcome, reason, detail) {
      if (this.missionEnded) return;
      this.missionEnded = true;
      this.missionOutcome = outcome;
      this.endReason = reason;
      this.endDetail = detail;

      this.emit('missionEnd', this.getReportData());
    }

    // ========================================================================
    // 5. 고장 주입 실험실 (사용자가 직접 로켓을 괴롭혀보는 4개 고장 + 냉각수)
    // ========================================================================

    /**
     * [실험 1] ☢️ 우주 방사선 공격 — 랜덤 CPU 1대에 계산 오류(비트 반전) 유발
     */
    injectRadiationFault() {
      if (
        this.state === MISSION_STATES.STAGE_SEPARATION ||
        this.state === MISSION_STATES.EMERGENCY_ABORT
      ) {
        this.blockCommand(
          '우주 방사선 공격',
          `임무가 종료('${this.state}')되어 고장을 주입할 수 없습니다. [리셋] 후 시도하세요.`
        );
        return false;
      }

      const healthyCpus = this.cpus.filter((c) => c.status === CPU_STATUS.NORMAL);
      if (healthyCpus.length === 0) {
        this.addLog('경고', '이미 모든 CPU가 고장 또는 재부팅 중입니다.');
        return false;
      }

      // 무작위로 정상 CPU 1대 선택
      const target = healthyCpus[Math.floor(Math.random() * healthyCpus.length)];
      // 정상 명령과 확실히 구별되도록 ±9도 ~ ±14.5도 수준의 큰 오류 주입
      const sign = Math.random() < 0.5 ? 1 : -1;
      target.radiationOffset = round1(sign * (9.5 + Math.random() * 5.0));
      target.status = CPU_STATUS.RADIATION_FAULT;
      target.isolationTimer = this.mode.isolationHold;
      target.isIsolated = false;

      this.stats.faultsInjected += 1;
      this.addLog(
        '경고',
        `☢️ 우주 방사선 피격! ${target.name} 메모리 비트 반전 발생 (오차 ${target.radiationOffset > 0 ? '+' : ''}${target.radiationOffset} 도)`
      );

      // 스토크 스페이스 모드: 방사선 간섭 시 주 자세 센서에 실제 스파이크 오차를 주입
      // (전환과 방어 횟수 집계는 다음 제어 주기의 readValidatedAttitude()가 실제로 검출해 수행)
      if (this.mode.strictSensorValidation && this.primarySensorHealth === '정상') {
        const biasSign = Math.random() < 0.5 ? 1 : -1;
        this.primarySensorFaultBias = biasSign * 28.0;
      }

      // 즉시 다음 제어 주기(0.1초)가 자연스럽게 처리되도록 유지하되, 체감 반응성을 높이기 위해 누적기 보정
      this.obcAccumulator = Math.max(this.obcAccumulator, OBC_CYCLE_INTERVAL - 0.02);
      return true;
    }

    /**
     * [실험 2] ❄️ CPU 먹통(프리징) 유발 — 심장박동 정지 & 워치독 재부팅 테스트
     */
    injectCpuFreeze() {
      if (
        this.state === MISSION_STATES.STAGE_SEPARATION ||
        this.state === MISSION_STATES.EMERGENCY_ABORT
      ) {
        this.blockCommand(
          'CPU 먹통 유발',
          `임무가 종료('${this.state}')되어 고장을 주입할 수 없습니다. [리셋] 후 시도하세요.`
        );
        return false;
      }

      const healthyCpus = this.cpus.filter((c) => c.status === CPU_STATUS.NORMAL);
      if (healthyCpus.length === 0) {
        this.addLog('경고', '먹통으로 만들 정상 CPU가 남아있지 않습니다.');
        return false;
      }

      const target = healthyCpus[Math.floor(Math.random() * healthyCpus.length)];
      target.faultFrozen = true;
      target.heartbeatStalled = true;
      target.status = CPU_STATUS.FROZEN;
      target.computedAngle = null;
      target.watchdogSilentTime = 0.0;
      target.lastVoteRole = '응답 없음';

      this.stats.faultsInjected += 1;
      this.addLog(
        '경고',
        `❄️ ${target.name} 소프트웨어 먹통(프리징) 발생! 심장박동 신호가 멈췄습니다. 워치독 감시 시작...`
      );
      return true;
    }

    /**
     * [실험 3] 💨 강한 돌풍 발생 — 로켓을 크게 기울여 자동 노즐 균형 제어 테스트
     */
    injectWindGust() {
      if (this.state !== MISSION_STATES.ASCENT) {
        const hint =
          this.state === MISSION_STATES.PAD_IDLE || this.state === MISSION_STATES.COUNTDOWN
            ? '로켓이 발사대에 고정되어 있어 비행(상승중) 단계에서만 돌풍 실험이 가능합니다.'
            : '이미 비행이 종료되었습니다. [리셋] 후 다시 시도하세요.';
        this.blockCommand('강한 돌풍 발생', hint);
        return false;
      }

      // 번갈아 가며 좌우로 강한 돌풍 발생 (한쪽으로만 계속 누적되지 않도록 교대)
      if (!this.hasHadGust) {
        this.windDirection = Math.random() < 0.5 ? 1 : -1;
        this.hasHadGust = true;
      } else {
        this.windDirection = -this.windDirection;
      }

      // 로켓에 강한 회전 충격과 순간 횡풍 토크 주입
      // 정통 항공우주 모드(경고 10도, 중단 16도)에서는 경고가 뜨되 단독 돌풍 1회로는 복구 가능하게 정교히 튜닝
      const gustStrength = this.mode.adaptiveSafetyMargin ? 12.2 : 13.8;
      this.tiltAngle += this.windDirection * 4.4;
      this.tiltVelocity += this.windDirection * gustStrength;
      this.windTorque = this.windDirection * 18.0;
      this.gustVisualTimer = 2.2;
      this.gustRecoveryTracking = true;

      this.stats.faultsInjected += 1;
      const dirText = this.windDirection > 0 ? '오른쪽' : '왼쪽';
      this.addLog(
        '경고',
        `💨 강한 돌풍 발생! 로켓이 ${dirText}으로 급격히 기울어집니다. 자동 노즐 균형 제어 작동!`
      );

      // 스토크 스페이스 모드: 중단 한계를 느슨하게 풀지 않고 자세 복원 제어 이득을 자동 강화
      if (this.mode.adaptiveSafetyMargin) {
        this.adaptiveMarginActive = true;
        this.adaptiveMarginNote = '돌풍 대응: 자세 복원 제어 이득 15% 자동 강화';
        this.addLog(
          '철학',
          '[스토크 능동 제어] 돌풍 감지 → 중단 한계는 유지한 채 자세 복원 제어 응답을 강화합니다.'
        );
      }

      return true;
    }

    /**
     * [실험 4] 🔥 연소실 과열 유도 — 자동 비상정지 또는 비상 냉각수 대응 테스트
     */
    injectOverheat() {
      if (this.state !== MISSION_STATES.ASCENT) {
        const hint =
          this.state === MISSION_STATES.PAD_IDLE || this.state === MISSION_STATES.COUNTDOWN
            ? '엔진이 점화되어 상승 중일 때만 연소실 과열 실험을 실행할 수 있습니다.'
            : '이미 비행이 종료되었습니다. [리셋] 후 다시 시도하세요.';
        this.blockCommand('연소실 과열 유도', hint);
        return false;
      }

      this.stats.faultsInjected += 1;

      if (this.overheatActive) {
        // 이미 과열 중일 때 한 번 더 누르면 열 폭주 가속
        this.chamberTemp += 220;
        this.addLog(
          '위험',
          `🔥 추가 연소실 과열 충격! 현재 온도 ${Math.round(this.chamberTemp).toLocaleString()} 섭씨!`
        );
      } else {
        this.overheatActive = true;
        this.chamberTemp = Math.max(this.chamberTemp, this.mode.tempWarnLimit - 140);
        this.addLog(
          '경고',
          `🔥 연소실 냉각 계통 이상! 온도가 급상승 중입니다. [비상 냉각수 투입]이 필요합니다!`
        );
      }

      // 스토크 스페이스 모드: 과열 감지 시 자동으로 엔진 출력을 낮춰 온도 상승 완화
      if (this.mode.adaptiveSafetyMargin) {
        this.adaptiveMarginActive = true;
        this.throttle = 0.78;
        this.adaptiveMarginNote = '과열 대응: 엔진 출력 78% 자동 감속 · 열 여유폭 확보';
        this.addLog(
          '철학',
          '[스토크 능동 제어] 연소실 과열 감지 → 엔진 출력을 78%로 자동 감속해 안전 여유폭을 확보합니다.'
        );
      }

      return true;
    }

    /**
     * [대응 버튼] 💧 비상 냉각수 투입 — 과열된 연소실을 긴급 냉각
     */
    activateCoolant() {
      if (this.state !== MISSION_STATES.ASCENT) {
        this.blockCommand(
          '비상 냉각수 투입',
          `현재 '${this.state}' 단계에서는 비상 냉각수를 투입할 수 없습니다.`
        );
        return false;
      }

      if (this.coolantRemaining <= 0) {
        this.addLog('경고', '💧 비상 냉각수가 모두 소진되었습니다!');
        return false;
      }

      const wasOverheating =
        this.overheatActive || this.chamberTemp >= this.mode.tempWarnLimit;

      this.coolantRemaining = Math.max(0, this.coolantRemaining - 35);
      this.overheatActive = false;
      this.coolantSprayTimer = 2.4;

      // 스토크 모드에서 감속 중이었다면 출력 정상 회복
      if (this.mode.adaptiveSafetyMargin && this.throttle < 1.0) {
        this.throttle = 1.0;
        this.adaptiveMarginNote = '냉각 완료 · 엔진 출력 100% 복귀';
      }

      if (wasOverheating) {
        this.stats.coolantDefended += 1;
        this.stats.faultsDefended += 1;
        this.addLog(
          '냉각',
          `💧 비상 냉각수 투입 성공! 연소실 과열을 진압했습니다. (냉각수 잔량 ${this.coolantRemaining}%)`
        );
      } else {
        this.addLog(
          '냉각',
          `💧 예방적 비상 냉각수를 분사했습니다. (냉각수 잔량 ${this.coolantRemaining}%)`
        );
      }

      return true;
    }

    // ========================================================================
    // 6. 메인 시뮬레이션 루프 (매 프레임 물리 계산 + 0.1초마다 OBC 제어 실행)
    // ========================================================================

    /**
     * 브라우저 애니메이션 프레임마다 호출됩니다.
     * @param {number} dt 이전 프레임으로부터 지난 시간(초)
     */
    step(dt) {
      if (this.paused) return;

      // 프레임 드롭으로 물리 계산이 튀는 것을 방지하기 위해 dt 상한 설정
      const safeDt = Math.min(dt, 0.05);

      // 1단 분리 완료 후 분리 애니메이션 시간 진행
      if (this.state === MISSION_STATES.STAGE_SEPARATION) {
        this.stageSepAnimTime += safeDt;
        return;
      }

      // 비상정지 후에는 물리 시뮬레이션 정지
      if (this.state === MISSION_STATES.EMERGENCY_ABORT) {
        return;
      }

      // 카운트다운 진행
      if (this.state === MISSION_STATES.COUNTDOWN) {
        const prevSec = Math.ceil(this.countdownRemaining);
        this.countdownRemaining -= safeDt;
        const currSec = Math.ceil(this.countdownRemaining);

        if (currSec < prevSec && currSec > 0) {
          this.addLog('상태', `카운트다운 T-${currSec}초... 점화 시퀀스 정상`);
        }

        // 점화 직전 예열 효과
        if (this.countdownRemaining <= 0.8) {
          this.chamberTemp = Math.min(1200, this.chamberTemp + 1500 * safeDt);
        }

        if (this.countdownRemaining <= 0) {
          this.countdownRemaining = 0;
          this.throttle = 1.0;
          this.chamberTemp = NOMINAL_CHAMBER_TEMP - 120;
          this.transitionState(MISSION_STATES.ASCENT, '주 엔진 점화 완료 · 이륙(Liftoff)!');
        }
      }

      // 상승 중 물리 시뮬레이션 (고도, 속도, 연료, 기울기, 연소실 온도)
      if (this.state === MISSION_STATES.ASCENT) {
        this.missionTime += safeDt;
        this.updateRocketPhysics(safeDt);
      }

      // 워치독 타이머 및 재부팅 타이머는 발사대기/카운트다운/상승중 모두에서 실시간 진행
      this.updateCpuTimers(safeDt);

      // 0.1초(OBC_CYCLE_INTERVAL)마다 비행 컴퓨터 3중화 투표 및 안전 감시 실행
      this.obcAccumulator += safeDt;
      while (this.obcAccumulator >= OBC_CYCLE_INTERVAL) {
        this.obcAccumulator -= OBC_CYCLE_INTERVAL;
        this.runObcControlCycle();

        // 제어 주기 도중 비상정지나 분리가 일어났다면 즉시 중단
        if (
          this.state === MISSION_STATES.EMERGENCY_ABORT ||
          this.state === MISSION_STATES.STAGE_SEPARATION
        ) {
          break;
        }
      }
    }

    /**
     * 로켓의 물리 법칙(추력, 고도, 자세 기울기, 연소실 온도)을 계산합니다.
     */
    updateRocketPhysics(dt) {
      // 1) 연료 소모 및 가속도 계산 (연료가 줄어들어 가벼워질수록 가속도 증가)
      const burnRate = 1.85 * this.throttle;
      this.fuel = Math.max(0, this.fuel - burnRate * dt);

      if (this.fuel <= 0) {
        this.triggerSafeAbort(
          '추진제(연료) 조기 소진',
          '목표 고도에 도달하기 전에 연료가 모두 소진되어 엔진을 안전 차단했습니다.'
        );
        return;
      }

      // 추진 가속도 - 중력 가속도(9.8)
      const tiltRad = (this.tiltAngle * Math.PI) / 180;
      const thrustAccel = (26.0 + (100 - this.fuel) * 1.45) * this.throttle;
      const verticalAccel = Math.max(2.0, thrustAccel * Math.cos(tiltRad) - 9.8);

      this.velocity += verticalAccel * dt;
      this.altitude += this.velocity * dt;
      this.maxVelocity = Math.max(this.maxVelocity, this.velocity);
      this.maxAltitude = Math.max(this.maxAltitude, this.altitude);

      // 2) 유압 구동기가 투표로 채택된 목표 노즐 각도를 빠르게 추종
      const nozzleSlewRate = 85.0; // 초당 85도 회전 속도
      const angleDiff = this.adoptedNozzleAngle - this.actualNozzleAngle;
      const maxStep = nozzleSlewRate * dt;
      this.actualNozzleAngle += clamp(angleDiff, -maxStep, maxStep);

      // 3) 대기 난기류 (저고도 대류권에서 미세한 흔들림 발생 -> 노즐 미세 제어 시연)
      const atmosphericDensity = Math.max(0, 1 - this.altitude / 28000);
      const microTurbulence =
        atmosphericDensity *
        (Math.sin(this.missionTime * 2.7) * 0.9 + Math.cos(this.missionTime * 4.3) * 0.6);

      // 돌풍 토크는 시간에 따라 자연 감쇠
      this.windTorque *= Math.exp(-3.2 * dt);
      if (Math.abs(this.windTorque) < 0.05) this.windTorque = 0;
      if (this.gustVisualTimer > 0) this.gustVisualTimer = Math.max(0, this.gustVisualTimer - dt);

      // 회전 각가속도 = 노즐 복원 토크 + 돌풍 + 미세 대기 난기류 - 공기 감쇠
      // 노즐 각도가 음수(-)일 때 반시계(-) 토크를 만들어 오른쪽(+) 기울기를 수직(0도)으로 바로잡음
      const nozzleRestoreTorque = this.actualNozzleAngle * 3.8;
      const aeroDamping = -0.38 * this.tiltVelocity;
      const angularAccel = nozzleRestoreTorque + this.windTorque + microTurbulence + aeroDamping;

      this.tiltVelocity += angularAccel * dt;
      this.tiltAngle += this.tiltVelocity * dt;

      // 돌풍 후 수직 복구 성공 여부 기록
      if (
        this.gustRecoveryTracking &&
        this.gustVisualTimer < 1.2 &&
        Math.abs(this.tiltAngle) < 1.5 &&
        Math.abs(this.tiltVelocity) < 1.8
      ) {
        this.gustRecoveryTracking = false;
        this.stats.gustRecovered += 1;
        this.stats.faultsDefended += 1;
        this.addLog('정상', '✅ 자동 노즐 제어로 돌풍을 이겨내고 수직 자세(0도)를 회복했습니다!');
      }

      // 4) 연소실 온도 모델
      if (this.coolantSprayTimer > 0) {
        this.coolantSprayTimer = Math.max(0, this.coolantSprayTimer - dt);
        // 비상 냉각수 분사 중에는 급속 냉각
        const coolingTarget = NOMINAL_CHAMBER_TEMP - 120;
        this.chamberTemp += (coolingTarget - this.chamberTemp) * Math.min(1, 3.2 * dt);
      } else if (this.overheatActive) {
        // 스토크 스페이스 모드의 능동 감속(78% 스로틀)은 열 상승 속도를 크게 늦춤
        const heatRiseRate = this.mode.adaptiveSafetyMargin ? 110 : 185;
        this.chamberTemp += heatRiseRate * dt;
      } else {
        // 정상 비행 시 연소실 온도(약 2,780 섭씨)로 안정 유지 + 미세 요동
        const targetTemp =
          NOMINAL_CHAMBER_TEMP * (0.85 + 0.15 * this.throttle) +
          Math.sin(this.missionTime * 5.0) * 18;
        this.chamberTemp += (targetTemp - this.chamberTemp) * Math.min(1, 2.2 * dt);
      }

      // 5) 목표 고도(70,000 미터) 도달 시 1단 분리 완료!
      if (this.altitude >= TARGET_SEPARATION_ALTITUDE) {
        this.completeStageSeparation();
      }
    }

    /**
     * [원리 3] 워치독(Watchdog) 감시 타이머 및 자동 격리/재부팅 진행
     */
    updateCpuTimers(dt) {
      this.cpus.forEach((cpu) => {
        // A. 관측 기반 워치독 감시: 심장박동이 멈춘(heartbeatStalled) 시간을 측정
        if (cpu.status !== CPU_STATUS.REBOOTING && cpu.heartbeatStalled) {
          cpu.watchdogSilentTime += dt;
          if (cpu.watchdogSilentTime >= this.mode.watchdogTimeout) {
            // 워치독 발동! 먹통이 된 CPU를 즉시 강제 재부팅
            cpu.status = CPU_STATUS.REBOOTING;
            cpu.faultFrozen = false;
            cpu.heartbeatStalled = false;
            cpu.rebootTotal = this.mode.rebootDuration;
            cpu.rebootRemaining = this.mode.rebootDuration;
            cpu.watchdogSilentTime = 0;
            cpu.isIsolated = true;
            cpu.lastVoteRole = '강제 재부팅';

            this.stats.watchdogDefended += 1;
            this.stats.faultsDefended += 1;
            this.addLog(
              '워치독',
              `🐕 [워치독 발동] ${cpu.name} 심장박동 중단(${this.mode.watchdogTimeout}초 초과) 감지 → 즉시 강제 재부팅 (${this.mode.rebootDuration.toFixed(1)}초 소요)`
            );
          }
        }

        // B. 투표 불일치 격리 후 재부팅 진입 타이머
        if (cpu.status === CPU_STATUS.RADIATION_FAULT && cpu.isIsolated) {
          cpu.isolationTimer -= dt;
          if (cpu.isolationTimer <= 0) {
            const remainingBoot = Math.max(
              0.5,
              this.mode.rebootDuration - this.mode.isolationHold
            );
            cpu.status = CPU_STATUS.REBOOTING;
            cpu.rebootTotal = this.mode.rebootDuration;
            cpu.rebootRemaining = remainingBoot;
            cpu.computedAngle = null;
            cpu.radiationOffset = 0;
            cpu.faultFrozen = false;
            cpu.heartbeatStalled = false;
            cpu.lastVoteRole = '재부팅 중';

            this.addLog(
              '투표',
              `🔄 격리된 ${cpu.name} 자동 재부팅 시작 (총 ${this.mode.rebootDuration.toFixed(1)}초 내 복구 예정)`
            );
          }
        }

        // C. 재부팅 카운트다운 완료 시 정상 복귀
        if (cpu.status === CPU_STATUS.REBOOTING) {
          cpu.rebootRemaining -= dt;
          if (cpu.rebootRemaining <= 0) {
            cpu.status = CPU_STATUS.NORMAL;
            cpu.rebootRemaining = 0;
            cpu.radiationOffset = 0;
            cpu.faultFrozen = false;
            cpu.heartbeatStalled = false;
            cpu.isIsolated = false;
            cpu.watchdogSilentTime = 0;
            cpu.lastSeenHeartbeat = cpu.heartbeatCount;
            cpu.lastVoteRole = '복구 완료';

            this.addLog('정상', `✅ ${cpu.name} 재부팅 및 자가진단 완료! 3중화 투표 대열에 복귀했습니다.`);
          }
        }
      });
    }

    /**
     * 이중화 자세 센서(주 센서 vs 예비 센서) 값 검증 및 자동 전환
     */
    readValidatedAttitude() {
      const primaryTilt = this.tiltAngle + this.primarySensorFaultBias;
      const primaryRate = this.tiltVelocity + this.primarySensorFaultBias * 0.5;
      const backupTilt = this.tiltAngle;
      const backupRate = this.tiltVelocity;

      if (this.mode.strictSensorValidation && this.primarySensorHealth === '정상') {
        const suddenJump = Math.abs(primaryTilt - this.lastValidatedTilt) > 15.0;
        const mismatchBackup = Math.abs(primaryTilt - backupTilt) > 5.0;
        if (suddenJump || mismatchBackup) {
          this.primarySensorHealth = '이상 감지(격리)';
          this.backupSensorHealth = '활성(운용중)';
          this.activeSensorName = '예비 센서';
          this.stats.sensorSwitchCount += 1;
          this.stats.faultsDefended += 1;
          this.addLog(
            '철학',
            `[스토크 센서 검증] 주 자세 센서 이상치(${primaryTilt.toFixed(1)} 도) 감지 → 예비 센서(${backupTilt.toFixed(1)} 도)로 즉시 전환 완료!`
          );
        }
      }

      const useBackup = this.activeSensorName === '예비 센서';
      const chosenTilt = useBackup ? backupTilt : primaryTilt;
      const chosenRate = useBackup ? backupRate : primaryRate;
      this.lastValidatedTilt = chosenTilt;
      return { tilt: chosenTilt, rate: chosenRate };
    }

    /**
     * [원리 2 & 4] 0.1초마다 실행되는 비행 컴퓨터(OBC) 핵심 제어 주기
     *   1) 이중화 센서 검증 및 선택
     *   2) CPU 3대의 노즐 각도 독립 계산 + 심장박동 관측
     *   3) 3중화 다수결 투표 (TMR) — 이행성 보정 & 관측 기반 격리
     *   4) 자동 균형·온도 안전 감시 및 회사별 철학 규칙 적용
     */
    runObcControlCycle() {
      const engineActive = this.state === MISSION_STATES.ASCENT;
      const sensed = this.readValidatedAttitude();

      // 1단계: 3대의 가상 CPU가 각각 센서 값을 읽고 노즐 꺾임 각도를 독립 계산
      this.cpus.forEach((cpu) => {
        cpu.computeCommand(sensed.tilt, sensed.rate, this.mode, engineActive);
      });

      // 1.5단계: 관측 기반 심장박동 감독 (내부 faultFrozen/FROZEN 플래그를 직접 읽지 않음)
      const observedCmds = this.cpus.map((cpu) => {
        if (cpu.status === CPU_STATUS.REBOOTING) return null;
        if (cpu.heartbeatCount !== cpu.lastSeenHeartbeat) {
          cpu.lastSeenHeartbeat = cpu.heartbeatCount;
          cpu.watchdogSilentTime = 0.0;
          cpu.heartbeatStalled = false;
          return cpu.computedAngle;
        }
        cpu.heartbeatStalled = true;
        cpu.computedAngle = null;
        if (cpu.status === CPU_STATUS.NORMAL) {
          cpu.status = CPU_STATUS.FROZEN;
          cpu.lastVoteRole = '응답 없음';
        }
        return null;
      });

      const [c1, c2, c3] = observedCmds;

      // 2단계: 3중화 다수결 투표 (TMR: Triple Modular Redundancy)
      //   if (cpu1_cmd == cpu2_cmd) execute(cpu1_cmd);
      //   else if (cpu2_cmd == cpu3_cmd) execute(cpu2_cmd);
      //   else if (cpu1_cmd == cpu3_cmd) execute(cpu1_cmd);
      //   else trigger_safe_abort();
      const isValid = (v) => typeof v === 'number' && !Number.isNaN(v);
      const eq = (a, b) => isValid(a) && isValid(b) && Math.abs(a - b) <= 0.1 + 1e-6;

      const match12 = eq(c1, c2);
      const match23 = eq(c2, c3);
      const match13 = eq(c1, c3);

      let adopted = null;

      if ((match12 && match23) || (match12 && match13) || (match23 && match13)) {
        // 3대 모두 만장일치 (이행 경계 시 양쪽과 모두 일치하는 중앙값 채택)
        adopted = match12 && match23 ? c2 : match12 && match13 ? c1 : c3;
        this.cpus.forEach((cpu) => {
          cpu.lastVoteRole = '만장일치';
        });
        this.lastVote = {
          status: '3대 만장일치',
          level: 'normal',
          adoptedAngle: adopted,
          agreedCpus: ['CPU-1', 'CPU-2', 'CPU-3'],
          isolatedCpu: null,
          summary: `CPU-1, CPU-2, CPU-3 모두 ${adopted.toFixed(1)} 도 범위로 일치하여 명령을 채택했습니다.`
        };
      } else if (match12) {
        adopted = c1;
        this.cpus[0].lastVoteRole = '다수 채택';
        this.cpus[1].lastVoteRole = '다수 채택';
        this.handleMinorityCpu(2, adopted, ['CPU-1', 'CPU-2']);
      } else if (match23) {
        adopted = c2;
        this.cpus[1].lastVoteRole = '다수 채택';
        this.cpus[2].lastVoteRole = '다수 채택';
        this.handleMinorityCpu(0, adopted, ['CPU-2', 'CPU-3']);
      } else if (match13) {
        adopted = c1;
        this.cpus[0].lastVoteRole = '다수 채택';
        this.cpus[2].lastVoteRole = '다수 채택';
        this.handleMinorityCpu(1, adopted, ['CPU-1', 'CPU-3']);
      } else {
        this.lastVote = {
          status: '투표 불일치',
          level: 'danger',
          adoptedAngle: 0.0,
          agreedCpus: [],
          isolatedCpu: '전원 불일치',
          summary: '과반수(2대 이상) 일치 명령을 확보하지 못했습니다! 안전 비상정지 발동.'
        };

        if (this.state === MISSION_STATES.PAD_IDLE) {
          this.lastVote.status = '점검 보류';
          this.lastVote.summary = '발사대기 점검 중 2대 이상 이상 감지 — 자동 복구 완료까지 발사 보류';
          this.cpus.forEach((cpu) => {
            const hasNumeric = typeof cpu.computedAngle === 'number' && !Number.isNaN(cpu.computedAngle);
            if (hasNumeric && !cpu.isIsolated && cpu.status !== CPU_STATUS.REBOOTING) {
              cpu.status = CPU_STATUS.RADIATION_FAULT;
              cpu.isIsolated = true;
              cpu.isolationTimer = this.mode.isolationHold;
              cpu.lastVoteRole = '오류 격리';
            }
          });
        } else {
          this.triggerSafeAbort(
            '3중화 CPU 다수결 투표 불일치 (과반수 확보 실패)',
            'CPU-1, CPU-2, CPU-3 중 2대 이상 일치하는 제어 명령을 얻지 못해 잘못된 조종을 막고자 즉시 엔진을 차단했습니다.'
          );
          return;
        }
      }

      if (adopted !== null) {
        this.adoptedNozzleAngle = adopted;
      }

      // 스토크 모드 능동 여유폭 자동 복귀 (돌풍/과열 해소 시 정상 상태로 환원)
      if (
        this.mode.adaptiveSafetyMargin &&
        this.adaptiveMarginActive &&
        !this.overheatActive &&
        this.chamberTemp < this.mode.tempWarnLimit - 80 &&
        Math.abs(this.tiltAngle) < 2.0 &&
        this.gustVisualTimer <= 0
      ) {
        this.adaptiveMarginActive = false;
        this.throttle = 1.0;
        this.adaptiveMarginNote = '정상 범위 복귀 · 기본 여유폭 유지';
      }

      // 3단계: 안전 감시 (기울기 한계, 연소실 온도 한계, 정통 항공우주 모드의 복합 경고 판단)
      if (engineActive) {
        this.evaluateSafetyLimits();
      } else {
        this.activeWarnings = this.collectActiveWarnings(false);
      }
    }

    /**
     * 다수결 투표에서 소수 의견(관측된 이상 값) 또는 무응답(먹통/재부팅)인 CPU 1대 처리
     */
    handleMinorityCpu(cpuIndex, adoptedAngle, agreedNames) {
      const badCpu = this.cpus[cpuIndex];
      const hasNumericOutput =
        typeof badCpu.computedAngle === 'number' && !Number.isNaN(badCpu.computedAngle);

      if (hasNumericOutput) {
        badCpu.status = CPU_STATUS.RADIATION_FAULT;
        badCpu.lastVoteRole = '오류 격리';
        if (!badCpu.isIsolated) {
          badCpu.isIsolated = true;
          badCpu.isolationTimer = this.mode.isolationHold;
          this.stats.radiationDefended += 1;
          this.stats.faultsDefended += 1;
          this.addLog(
            '투표',
            `🛡️ [다수결 방어 성공] ${agreedNames.join('·')} 일치(${adoptedAngle.toFixed(1)} 도) → 이상치(${badCpu.computedAngle} 도)를 낸 ${badCpu.name} 자동 격리!`
          );
        }
        this.lastVote = {
          status: '2대 다수결 채택',
          level: 'warning',
          adoptedAngle: adoptedAngle,
          agreedCpus: agreedNames,
          isolatedCpu: badCpu.name,
          summary: `${agreedNames.join(', ')} 일치(${adoptedAngle.toFixed(1)} 도) 채택 · 이상 값을 낸 ${badCpu.name} 격리 후 재부팅 예정`
        };
      } else {
        badCpu.lastVoteRole = badCpu.status === CPU_STATUS.REBOOTING ? '재부팅 중' : '응답 없음';
        this.lastVote = {
          status: '2대 다수결 채택',
          level: 'warning',
          adoptedAngle: adoptedAngle,
          agreedCpus: agreedNames,
          isolatedCpu: badCpu.name,
          summary: `${badCpu.name}(${badCpu.status}) 제외 후 ${agreedNames.join(', ')} 일치(${adoptedAngle.toFixed(1)} 도)로 정상 비행 유지`
        };
      }
    }

    /**
     * 현재 발생 중인 경고 목록을 수집합니다.
     */
    collectActiveWarnings(includeFlightMetrics) {
      const warnings = [];

      // 1) CPU 이상 경고
      const impairedCpus = this.cpus.filter((c) => c.status !== CPU_STATUS.NORMAL);
      if (impairedCpus.length > 0) {
        warnings.push({
          type: 'CPU',
          label: `비행 컴퓨터 이상 (${impairedCpus.map((c) => c.name).join(', ')})`
        });
      }

      if (includeFlightMetrics) {
        // 2) 기울기 경고
        if (Math.abs(this.tiltAngle) >= this.mode.tiltWarnLimit) {
          warnings.push({
            type: 'TILT',
            label: `기울기 경고 (${Math.abs(this.tiltAngle).toFixed(1)} 도)`
          });
        }

        // 3) 연소실 고온 경고
        if (this.chamberTemp >= this.mode.tempWarnLimit) {
          warnings.push({
            type: 'TEMP',
            label: `연소실 고온 경고 (${Math.round(this.chamberTemp).toLocaleString()} 섭씨)`
          });
        }
      }

      return warnings;
    }

    /**
     * [원리 4] 기울기·온도 안전 한계치 감시 및 정통 항공우주 모드 복합 경고 판정
     */
    evaluateSafetyLimits() {
      const tiltLimit = this.mode.adaptiveSafetyMargin
        ? this.effectiveTiltAbort
        : this.mode.tiltAbortLimit;
      const tempLimit = this.mode.tempAbortLimit;

      // 1) 연소실 온도 안전 한계 초과 검사
      if (this.chamberTemp >= tempLimit) {
        this.triggerSafeAbort(
          `연소실 온도 안전 한계(${tempLimit.toLocaleString()} 섭씨) 초과`,
          `연소실 온도가 ${Math.round(this.chamberTemp).toLocaleString()} 섭씨까지 치솟아 엔진 폭발을 방지하고자 자동 차단했습니다.`
        );
        return;
      }

      // 2) 로켓 기울기 위험 각도 초과 검사
      if (Math.abs(this.tiltAngle) >= tiltLimit) {
        this.triggerSafeAbort(
          `로켓 기울기 위험 각도(${tiltLimit.toFixed(0)} 도) 초과`,
          `로켓 기울기가 ${Math.abs(this.tiltAngle).toFixed(1)} 도에 도달하여 기체 파손을 막기 위해 엔진을 자동 차단했습니다.`
        );
        return;
      }

      // 3) 현재 활성 경고 수집
      this.activeWarnings = this.collectActiveWarnings(true);

      // 정통 항공우주 모드(블루오리진·한화 스타일): 2개 이상 경고 동시 발생 시 즉시 안전 비상정지!
      if (this.activeWarnings.length >= this.mode.multiWarningAbortCount) {
        const warningText = this.activeWarnings.map((w) => w.label).join(' + ');
        this.triggerSafeAbort(
          `보수적 안전 규칙 발동 (복합 경고 ${this.activeWarnings.length}건 동시 발생)`,
          `[${this.mode.name}]의 무리한 비행 금지 원칙에 따라 '${warningText}' 복합 경고가 감지되자마자 즉시 안전 비상정지를 실행했습니다.`
        );
        return;
      }

      // 새 경고가 추가되었을 때 블랙박스에 1회 안내 기록
      const sig = this.activeWarnings.map((w) => w.type).join(',');
      if (sig && sig !== this.lastWarningSignature) {
        const newest = this.activeWarnings.map((w) => w.label).join(', ');
        if (this.mode.multiWarningAbortCount < Infinity) {
          this.addLog(
            '경고',
            `⚠️ 활성 경고 ${this.activeWarnings.length}/${this.mode.multiWarningAbortCount}건: ${newest} (추가 경고 시 즉시 비상정지)`
          );
        }
      }
      this.lastWarningSignature = sig;
    }

    // ========================================================================
    // 7. 블랙박스 로그 기록 및 리포트 데이터 생성
    // ========================================================================

    addLog(category, message) {
      const entry = {
        time: this.formatTime(this.missionTime),
        rawTime: this.missionTime,
        category,
        message
      };
      this.logs.push(entry);
      // 메모리 절약을 위해 최대 160개 보관
      if (this.logs.length > 160) {
        this.logs.shift();
      }
      this.emit('log', entry);
    }

    formatTime(seconds) {
      const mins = Math.floor(seconds / 60);
      const secs = (seconds % 60).toFixed(1).padStart(4, '0');
      return `${String(mins).padStart(2, '0')}:${secs}`;
    }

    /**
     * 임무 종료 블랙박스 분석 리포트용 요약 객체 반환
     */
    getReportData() {
      return {
        outcome: this.missionOutcome,
        state: this.state,
        mode: this.mode,
        flightTime: this.missionTime,
        maxAltitude: Math.round(this.maxAltitude),
        maxVelocity: Math.round(this.maxVelocity),
        fuelRemaining: Math.round(this.fuel),
        stats: { ...this.stats },
        reason: this.endReason,
        detail: this.endDetail,
        recentLogs: this.logs.slice(-6)
      };
    }

    /**
     * 화면(ui.js)이 현재 시뮬레이션 전체 상태를 읽기 쉽게 스냅샷으로 반환
     */
    getSnapshot() {
      return {
        state: this.state,
        paused: this.paused,
        mode: this.mode,
        missionTime: this.missionTime,
        countdownRemaining: this.countdownRemaining,
        stageSepAnimTime: this.stageSepAnimTime,
        altitude: this.altitude,
        targetAltitude: TARGET_SEPARATION_ALTITUDE,
        velocity: this.velocity,
        fuel: this.fuel,
        throttle: this.throttle,
        chamberTemp: this.chamberTemp,
        tiltAngle: this.tiltAngle,
        tiltVelocity: this.tiltVelocity,
        adoptedNozzleAngle: this.adoptedNozzleAngle,
        actualNozzleAngle: this.actualNozzleAngle,
        gustVisualTimer: this.gustVisualTimer,
        windDirection: this.windDirection,
        overheatActive: this.overheatActive,
        coolantRemaining: this.coolantRemaining,
        coolantSprayTimer: this.coolantSprayTimer,
        primarySensorHealth: this.primarySensorHealth,
        backupSensorHealth: this.backupSensorHealth,
        activeSensorName: this.activeSensorName,
        adaptiveMarginActive: this.adaptiveMarginActive,
        adaptiveMarginNote: this.adaptiveMarginNote,
        effectiveTiltAbort: this.mode.adaptiveSafetyMargin
          ? this.effectiveTiltAbort
          : this.mode.tiltAbortLimit,
        effectiveTempAbort: this.mode.tempAbortLimit,
        activeWarnings: this.activeWarnings,
        lastVote: this.lastVote,
        stats: this.stats,
        missionEnded: this.missionEnded,
        cpus: this.cpus.map((cpu) => ({
          id: cpu.id,
          name: cpu.name,
          status: cpu.status,
          computedAngle: cpu.computedAngle,
          heartbeatCount: cpu.heartbeatCount,
          heartbeatPulse: cpu.heartbeatPulse,
          watchdogSilentTime: cpu.watchdogSilentTime,
          watchdogTimeout: this.mode.watchdogTimeout,
          rebootRemaining: cpu.rebootRemaining,
          rebootTotal: cpu.rebootTotal,
          isIsolated: cpu.isIsolated,
          lastVoteRole: cpu.lastVoteRole
        }))
      };
    }
  }

  // 브라우저(window)와 Node.js 테스트 환경(globalThis) 모두에서 그대로 로드 가능
  global.RocketOBC = {
    MISSION_STATES,
    ALLOWED_TRANSITIONS,
    CPU_STATUS,
    PHILOSOPHY_MODES,
    TARGET_SEPARATION_ALTITUDE,
    RocketOBCSimulator
  };
})(typeof window !== 'undefined' ? window : globalThis);
