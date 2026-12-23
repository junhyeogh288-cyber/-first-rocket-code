//! ============================================================================
//! state.rs — 스토크 스페이스 스타일 엄격한 비행 상태 머신 (State Machine)
//! ============================================================================
//!
//! 로켓 비행 컴퓨터는 반드시 정해진 비행 단계 순서로만 상태를 바꿀 수 있습니다.
//!   [발사대기] -> [궤도비행] -> [대기권재진입] -> [착륙연소] -> [착륙완료]
//!   (어느 비행 단계에서든 치명적 위험이 감지되면 -> [비상안전모드] 진입 가능)
//!
//! 이 모듈은 Rust의 `enum`과 `Result`를 활용해 `.unwrap()` 없이도
//! 잘못된 상태 전환(예: 궤도비행 중 착륙완료로 점프)을 안전하게 차단합니다.

use std::fmt;

/// 2단 재사용 로켓의 비행 단계 목록
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlightState {
    /// 지상 발사대 대기 상태
    PadIdle,
    /// 궤도에서 임무 수행 중인 상태
    OrbitalFlight,
    /// 고도 약 50,000미터 대기권으로 진입하여 열차폐막이 발열하는 상태
    AtmosphericReentry,
    /// 지면 수직 착륙 직전, 추력기로 속도를 줄이는 연소 상태
    LandingBurn,
    /// 지면 수직 착륙이 안전하게 끝난 종료 상태
    Landed,
    /// 이중 센서 고장, 열차폐막 과열, 추력기 부족 등 치명적 위험 시 진입하는 안전 보호 상태
    EmergencySafeMode,
}

impl FlightState {
    /// 화면 로그에 표시할 직관적인 한국어 단계 이름
    pub fn label(self) -> &'static str {
        match self {
            FlightState::PadIdle => "발사대기",
            FlightState::OrbitalFlight => "궤도비행",
            FlightState::AtmosphericReentry => "대기권재진입",
            FlightState::LandingBurn => "착륙연소",
            FlightState::Landed => "착륙완료",
            FlightState::EmergencySafeMode => "비상안전모드",
        }
    }
}

impl fmt::Display for FlightState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.label())
    }
}

/// 상태 전환 규칙 위반 시 반환하는 오류 타입
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StateError {
    /// 허용되지 않은 단계 건너뛰기 또는 종료 상태에서 탈출 시도
    InvalidTransition {
        from: FlightState,
        to: FlightState,
    },
}

impl fmt::Display for StateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StateError::InvalidTransition { from, to } => write!(
                f,
                "잘못된 비행 단계 전환 차단: [{}] → [{}] 이동은 허용되지 않습니다.",
                from.label(),
                to.label()
            ),
        }
    }
}

/// 외부에서 상태를 임의로 덮어쓰지 못하도록 `current` 필드를 비공개로 보호하는 상태 머신
#[derive(Debug, Clone)]
pub struct FlightStateMachine {
    current: FlightState,
}

impl Default for FlightStateMachine {
    fn default() -> Self {
        Self::new()
    }
}

impl FlightStateMachine {
    /// 발사대기 상태로 비행 상태 머신을 초기화합니다.
    pub fn new() -> Self {
        Self {
            current: FlightState::PadIdle,
        }
    }

    /// 현재 비행 단계를 읽기 전용으로 확인합니다.
    pub fn current(&self) -> FlightState {
        self.current
    }

    /// 출발 단계(`from`)에서 목표 단계(`to`)로의 전환이 안전한 규칙에 맞는지 검사합니다.
    pub fn is_transition_allowed(from: FlightState, to: FlightState) -> bool {
        match from {
            FlightState::PadIdle => {
                matches!(to, FlightState::OrbitalFlight | FlightState::EmergencySafeMode)
            }
            FlightState::OrbitalFlight => matches!(
                to,
                FlightState::AtmosphericReentry | FlightState::EmergencySafeMode
            ),
            FlightState::AtmosphericReentry => {
                matches!(to, FlightState::LandingBurn | FlightState::EmergencySafeMode)
            }
            FlightState::LandingBurn => {
                matches!(to, FlightState::Landed | FlightState::EmergencySafeMode)
            }
            // 착륙완료와 비상안전모드는 최종 종료 상태이므로 어떤 단계로도 빠져나갈 수 없습니다.
            FlightState::Landed | FlightState::EmergencySafeMode => false,
        }
    }

    /// 허용된 순서인 경우에만 상태를 변경하고, 아니면 `Err(StateError)`로 차단합니다.
    pub fn transition(&mut self, next: FlightState) -> Result<FlightState, StateError> {
        if Self::is_transition_allowed(self.current, next) {
            self.current = next;
            Ok(self.current)
        } else {
            Err(StateError::InvalidTransition {
                from: self.current,
                to: next,
            })
        }
    }

    /// 위험 상황에서 비상안전모드로 전환합니다. 이미 비상안전모드라면 중복 오류 없이 유지합니다.
    pub fn enter_emergency_safe_mode(&mut self) -> Result<FlightState, StateError> {
        if self.current == FlightState::EmergencySafeMode {
            Ok(FlightState::EmergencySafeMode)
        } else {
            self.transition(FlightState::EmergencySafeMode)
        }
    }
}
