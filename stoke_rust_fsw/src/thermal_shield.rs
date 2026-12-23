//! ============================================================================
//! thermal_shield.rs — 능동 냉각 금속 열차폐막 온도 제어기 (누설 절약 모드 포함)
//! ============================================================================
//!
//! 스토크 스페이스의 2단 로켓은 매번 교체해야 하는 타일 대신,
//! 내부로 차가운 냉각제(수소)를 순환시키는 '능동 냉각 금속 열차폐막'을 사용합니다.
//! 대기권 재진입 시 공기 마찰로 온도가 급상승하면 냉각 유량 밸브를
//! 0% ~ 100%까지 자동으로 더 크게 열어 열차폐막을 섭씨 1,200도 이하로 방어합니다.
//!
//! 냉각제 배관 누설 등으로 잔량이 30% 미만으로 떨어지면 '냉각제 절약 방어 모드'로
//! 자동 전환해 냉각제 소모를 줄이면서 안전 한계(섭씨 1,200도) 아래로 버텨냅니다.

use std::fmt;

/// 금속 열차폐막 안전 한계 온도 (섭씨 1,200도 초과 시 즉시 비상안전모드)
pub const SAFE_TEMP_LIMIT_C: f64 = 1200.0;
/// 능동 냉각 밸브를 점진적으로 열기 시작하는 온도 (섭씨 300도)
pub const COOLING_START_TEMP_C: f64 = 300.0;
/// 능동 냉각 밸브를 100% 전면 개방하는 고온 구간 기준 (섭씨 1,000도)
pub const FULL_COOLING_TEMP_C: f64 = 1000.0;
/// 물리적 절대영도 한계 (섭씨 -273.15도 미만은 불가능한 센서/입력 오류)
pub const ABSOLUTE_ZERO_C: f64 = -273.15;
/// 냉각제 절약 방어 모드가 자동으로 켜지는 잔량 기준 (%)
pub const CONSERVATION_THRESHOLD_PCT: f64 = 30.0;

/// 열차폐막 제어 모드
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThermalMode {
    /// 저온 대기 (냉각 최소/차단)
    Standby,
    /// 온도에 비례해 유량을 조절하는 능동 냉각 상태
    ActiveCooling,
    /// 재진입 최고 발열 구간 방어를 위해 밸브를 100% 연 상태
    MaxCoolingDefense,
    /// 냉각제 잔량 30% 미만에서 유량을 아껴 안전 한계 아래로 버티는 절약 방어 모드
    ConservationMode,
}

impl ThermalMode {
    pub fn label(self) -> &'static str {
        match self {
            ThermalMode::Standby => "냉각 대기",
            ThermalMode::ActiveCooling => "능동 냉각",
            ThermalMode::MaxCoolingDefense => "최대 냉각 방어",
            ThermalMode::ConservationMode => "냉각제 절약 방어",
        }
    }
}

/// 열차폐막 제어 오류
#[derive(Debug, Clone, PartialEq)]
pub enum ThermalError {
    /// 온도 값이 숫자가 아니거나 절대영도(-273.15 섭씨) 미만임
    InvalidTemperature(f64),
    /// 냉각제가 완전히 고갈되어 더 이상 열차폐막을 식힐 수 없음
    CoolantDepleted,
    /// 안전 한계(섭씨 1,200도)를 초과한 과열 비상 상황
    OverheatEmergency {
        measured_temp_c: f64,
        safe_limit_c: f64,
    },
}

impl fmt::Display for ThermalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ThermalError::InvalidTemperature(t) => {
                write!(f, "유효하지 않은 열차폐막 온도 값: {}", t)
            }
            ThermalError::CoolantDepleted => {
                write!(f, "열차폐막 냉각제 고갈 — 능동 냉각 유지 불가")
            }
            ThermalError::OverheatEmergency {
                measured_temp_c,
                safe_limit_c,
            } => write!(
                f,
                "열차폐막 과열 비상! 측정 온도 {:.1} 섭씨 (안전 한계 {:.1} 섭씨 초과)",
                measured_temp_c, safe_limit_c
            ),
        }
    }
}

/// 열차폐막 제어 계산 결과
#[derive(Debug, Clone)]
pub struct ThermalControlOutput {
    /// 계산된 냉각 유량 밸브 개방률 (0% ~ 100%)
    pub valve_open_pct: f64,
    /// 이번 단계에서 냉각 순환이 실제로 제거할 수 있는 열량 (섭씨 환산)
    pub cooling_power_c: f64,
    /// 남은 냉각제 잔량 (0% ~ 100%)
    pub coolant_remaining_pct: f64,
    /// 현재 열차폐막 제어 모드
    pub mode: ThermalMode,
    /// 냉각제 절약 방어 모드 활성화 여부
    pub conservation_active: bool,
    /// 이번 단계에서 배관 누설로 빠져나간 냉각제 손실 (%)
    pub leak_loss_pct: f64,
}

/// 능동 냉각 금속 열차폐막 제어기
#[derive(Debug, Clone)]
pub struct ThermalShieldController {
    valve_open_pct: f64,
    coolant_remaining_pct: f64,
    leak_rate_pct_per_step: f64,
}

impl Default for ThermalShieldController {
    fn default() -> Self {
        Self::new()
    }
}

impl ThermalShieldController {
    pub fn new() -> Self {
        Self {
            valve_open_pct: 0.0,
            coolant_remaining_pct: 100.0,
            leak_rate_pct_per_step: 0.0,
        }
    }

    pub fn valve_open_pct(&self) -> f64 {
        self.valve_open_pct
    }

    pub fn coolant_remaining_pct(&self) -> f64 {
        self.coolant_remaining_pct
    }

    /// 배관 누설을 주입합니다 (단계당 누설량 %, 최대 15% 제한).
    pub fn inject_coolant_leak(&mut self, leak_rate_pct_per_step: f64) {
        if leak_rate_pct_per_step.is_finite() {
            self.leak_rate_pct_per_step = leak_rate_pct_per_step.clamp(0.0, 15.0);
        }
    }

    pub fn leak_rate_pct(&self) -> f64 {
        self.leak_rate_pct_per_step
    }

    /// 단위 테스트 및 커스텀 초기 잔량 설정 메서드
    pub fn set_coolant_remaining_pct(&mut self, pct: f64) {
        if pct.is_finite() {
            self.coolant_remaining_pct = pct.clamp(0.0, 100.0);
        }
    }

    /// 측정된 열차폐막 온도(섭씨)와 재진입 여부에 따라 냉각 밸브 개방률을 결정합니다.
    pub fn update(
        &mut self,
        measured_temp_c: f64,
        is_reentry: bool,
    ) -> Result<ThermalControlOutput, ThermalError> {
        if !measured_temp_c.is_finite() || measured_temp_c < ABSOLUTE_ZERO_C {
            return Err(ThermalError::InvalidTemperature(measured_temp_c));
        }

        // 안전 한계치(섭씨 1,200도)를 먼저 검사해, 초과 시 밸브를 100%로 열고 비상 오류 반환
        if measured_temp_c > SAFE_TEMP_LIMIT_C {
            self.valve_open_pct = 100.0;
            return Err(ThermalError::OverheatEmergency {
                measured_temp_c,
                safe_limit_c: SAFE_TEMP_LIMIT_C,
            });
        }

        // 배관 누설이 발생한 경우 실제 누설 손실을 먼저 차감
        let leak_loss_pct = if self.leak_rate_pct_per_step > 0.0 {
            let loss = self.leak_rate_pct_per_step.min(self.coolant_remaining_pct);
            self.coolant_remaining_pct = (self.coolant_remaining_pct - loss).max(0.0);
            loss
        } else {
            0.0
        };

        // 잔량이 30% 미만이고 누설 중(또는 최고 온도 미만)이면 냉각제 절약 방어 모드 가동
        let conservation_active = self.coolant_remaining_pct < CONSERVATION_THRESHOLD_PCT
            && (self.leak_rate_pct_per_step > 0.0 || measured_temp_c < FULL_COOLING_TEMP_C);

        let (valve_open_pct, mode) = if conservation_active {
            if measured_temp_c < 550.0 {
                (0.0, ThermalMode::ConservationMode)
            } else if measured_temp_c >= 1140.0 {
                // 안전 한계(1,200 섭씨) 직전에는 절약 중이라도 100% 긴급 방어
                (100.0, ThermalMode::ConservationMode)
            } else {
                // 550 섭씨(15%) ~ 1,140 섭씨(85%) 절약형 곡선 제어
                let ratio = (measured_temp_c - 550.0) / (1140.0 - 550.0);
                let open = (15.0 + ratio * 70.0).clamp(15.0, 85.0);
                (open, ThermalMode::ConservationMode)
            }
        } else if !is_reentry && measured_temp_c < COOLING_START_TEMP_C {
            (0.0, ThermalMode::Standby)
        } else if measured_temp_c <= COOLING_START_TEMP_C {
            if is_reentry {
                (10.0, ThermalMode::ActiveCooling)
            } else {
                (0.0, ThermalMode::Standby)
            }
        } else if measured_temp_c >= FULL_COOLING_TEMP_C {
            (100.0, ThermalMode::MaxCoolingDefense)
        } else {
            // 섭씨 300도(10%) ~ 1,000도(100%) 구간을 선형 비례로 매끄럽게 개방
            let ratio = (measured_temp_c - COOLING_START_TEMP_C)
                / (FULL_COOLING_TEMP_C - COOLING_START_TEMP_C);
            let open = (10.0 + ratio * 90.0).clamp(10.0, 100.0);
            (open, ThermalMode::ActiveCooling)
        };

        if valve_open_pct > 0.0 && self.coolant_remaining_pct <= 0.0 {
            return Err(ThermalError::CoolantDepleted);
        }

        // 절약 모드에서는 밸브 개방당 소비 계수를 낮춰 남은 냉각제로 최대한 오래 방어
        let usage_factor = if conservation_active { 2.4 } else { 3.8 };
        let requested_usage = (valve_open_pct / 100.0) * usage_factor;
        let available_ratio = if requested_usage > 0.0 {
            (self.coolant_remaining_pct / requested_usage).min(1.0)
        } else {
            1.0
        };
        self.coolant_remaining_pct = (self.coolant_remaining_pct - requested_usage).max(0.0);
        self.valve_open_pct = valve_open_pct;

        let cooling_power_c = (valve_open_pct / 100.0) * 260.0 * available_ratio;

        Ok(ThermalControlOutput {
            valve_open_pct,
            cooling_power_c,
            coolant_remaining_pct: self.coolant_remaining_pct,
            mode,
            conservation_active,
            leak_loss_pct,
        })
    }
}
