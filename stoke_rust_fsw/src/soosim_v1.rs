//! ============================================================================
//! soosim_v1.rs — 수심(SOOSIM-V1) 엔진 전용 감시·제어 모듈
//! ============================================================================
//!
//! 스토크 스타일의 Rust 무-패닉 안전 프레임워크(엄격한 상태 머신 + 이중화 센서 +
//! 영구 차단 래치)를 그대로 적용해 수심(SOOSIM-V1) 엔진의 핵심 부품을 실시간 보호합니다:
//!   • PART-01 양극 연소실 배럴 온도 (섭씨)
//!   • 나선형 물 냉각 유로 유량 (% 및 분당 리터)
//!   • 중앙 음극 방전 전류 (정상 기준: 500 암페어)
//!   • 초전도 자기 노즐 코일 자기장 세기 (정상 기준: 3.00 테슬라)

use std::fmt;

use crate::sensors::{DualRedundantSensor, FaultInjection};

/// 정상 기준 상수 (한국어 친화 단위)
pub const NOMINAL_CURRENT_AMP: f64 = 500.0;
pub const NOMINAL_MAGNETIC_TESLA: f64 = 3.0;
pub const NOMINAL_FLOW_LPM: f64 = 40.0; // 유량 100% = 분당 40.0 리터

/// 경미한 이상 (단계적 안전 감속 진입 기준)
pub const WARN_BARREL_TEMP_C: f64 = 800.0;
pub const WARN_COOLING_FLOW_PCT: f64 = 75.0;
pub const WARN_CURRENT_AMP: f64 = 560.0;
pub const WARN_MAGNETIC_LOW_TESLA: f64 = 2.70;
pub const WARN_MAGNETIC_HIGH_TESLA: f64 = 3.30;

/// 치명적 이상 (즉시 방전·추진 차단 및 래치 잠금 기준)
pub const CRIT_BARREL_TEMP_C: f64 = 950.0;
pub const CRIT_COOLING_FLOW_PCT: f64 = 45.0;
pub const CRIT_CURRENT_AMP: f64 = 650.0;
pub const CRIT_MAGNETIC_LOW_TESLA: f64 = 2.20;
pub const CRIT_MAGNETIC_HIGH_TESLA: f64 = 3.60;

/// 수심(SOOSIM-V1) 엔진 상태 단계
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SoosimState {
    Standby,
    PreCoolMagnet,
    PlasmaIgnition,
    NominalThrust,
    SafeDerated,
    #[allow(dead_code)]
    ShutdownComplete,
    EmergencyCutoff,
}

impl SoosimState {
    pub fn label(self) -> &'static str {
        match self {
            SoosimState::Standby => "대기",
            SoosimState::PreCoolMagnet => "초전도 코일 예냉",
            SoosimState::PlasmaIgnition => "플라즈마 점화",
            SoosimState::NominalThrust => "정상 추진",
            SoosimState::SafeDerated => "안전 감속",
            SoosimState::ShutdownComplete => "정상 정지",
            SoosimState::EmergencyCutoff => "비상 차단 잠금",
        }
    }
}

impl fmt::Display for SoosimState {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.label())
    }
}

/// 수심 엔진 상태 전환 오류
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SoosimStateError {
    pub from: SoosimState,
    pub to: SoosimState,
}

impl fmt::Display for SoosimStateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "수심 엔진 상태 전환 차단: [{}] → [{}] 이동 불가",
            self.from.label(),
            self.to.label()
        )
    }
}

/// 엄격한 수심(SOOSIM-V1) 엔진 상태 머신
#[derive(Debug, Clone)]
pub struct SoosimStateMachine {
    current: SoosimState,
}

impl Default for SoosimStateMachine {
    fn default() -> Self {
        Self::new()
    }
}

impl SoosimStateMachine {
    pub fn new() -> Self {
        Self {
            current: SoosimState::Standby,
        }
    }

    pub fn current(&self) -> SoosimState {
        self.current
    }

    pub fn is_transition_allowed(from: SoosimState, to: SoosimState) -> bool {
        match from {
            SoosimState::Standby => {
                matches!(to, SoosimState::PreCoolMagnet | SoosimState::EmergencyCutoff)
            }
            SoosimState::PreCoolMagnet => {
                matches!(to, SoosimState::PlasmaIgnition | SoosimState::EmergencyCutoff)
            }
            SoosimState::PlasmaIgnition => {
                matches!(to, SoosimState::NominalThrust | SoosimState::EmergencyCutoff)
            }
            SoosimState::NominalThrust => matches!(
                to,
                SoosimState::SafeDerated
                    | SoosimState::ShutdownComplete
                    | SoosimState::EmergencyCutoff
            ),
            SoosimState::SafeDerated => matches!(
                to,
                SoosimState::NominalThrust
                    | SoosimState::ShutdownComplete
                    | SoosimState::EmergencyCutoff
            ),
            SoosimState::ShutdownComplete | SoosimState::EmergencyCutoff => false,
        }
    }

    pub fn transition(&mut self, next: SoosimState) -> Result<SoosimState, SoosimStateError> {
        if Self::is_transition_allowed(self.current, next) {
            self.current = next;
            Ok(self.current)
        } else {
            Err(SoosimStateError {
                from: self.current,
                to: next,
            })
        }
    }

    pub fn enter_emergency_cutoff(&mut self) -> Result<SoosimState, SoosimStateError> {
        if self.current == SoosimState::EmergencyCutoff {
            Ok(SoosimState::EmergencyCutoff)
        } else {
            self.transition(SoosimState::EmergencyCutoff)
        }
    }
}

/// 수심 엔진 4종 이중화 센서 묶음
#[derive(Debug, Clone)]
pub struct SoosimSensors {
    pub barrel_temp: DualRedundantSensor,
    pub cooling_flow: DualRedundantSensor,
    pub discharge_current: DualRedundantSensor,
    pub magnetic_field: DualRedundantSensor,
}

impl Default for SoosimSensors {
    fn default() -> Self {
        Self::new()
    }
}

impl SoosimSensors {
    pub fn new() -> Self {
        Self {
            barrel_temp: DualRedundantSensor::new(
                "배럴 온도",
                "섭씨",
                "주 배럴 온도 센서",
                "예비 배럴 온도 센서",
                -50.0,
                2_000.0,
                100.0,
            ),
            cooling_flow: DualRedundantSensor::new(
                "물 냉각 유량",
                "%",
                "주 유량 센서",
                "예비 유량 센서",
                0.0,
                150.0,
                18.0,
            ),
            discharge_current: DualRedundantSensor::new(
                "방전 전류",
                "암페어",
                "주 전류 센서",
                "예비 전류 센서",
                0.0,
                1_500.0,
                90.0,
            ),
            magnetic_field: DualRedundantSensor::new(
                "자기장",
                "테슬라",
                "주 자기장 센서",
                "예비 자기장 센서",
                0.0,
                8.0,
                0.5,
            ),
        }
    }
}

/// 수심 엔진 제어기 입력 측정값
#[derive(Debug, Clone, Copy)]
pub struct SoosimSample {
    pub true_barrel_temp_c: f64,
    pub true_cooling_flow_pct: f64,
    pub true_discharge_amp: f64,
    pub true_magnetic_tesla: f64,
}

/// 웹 대시보드 리플레이용 단일 단계 수심 엔진 스냅샷
#[derive(Debug, Clone)]
pub struct SoosimReplayStep {
    pub step: usize,
    pub time_sec: f64,
    pub state: String,
    pub barrel_temp_c: f64,
    pub cooling_flow_pct: f64,
    pub cooling_flow_lpm: f64,
    pub discharge_current_amp: f64,
    pub magnetic_field_tesla: f64,
    pub power_command_pct: f64,
    pub cutoff_latched: bool,
    pub temp_channel: String,
    pub flow_channel: String,
    pub current_channel: String,
    pub magnet_channel: String,
    pub events: Vec<String>,
}

/// 수심 엔진 시뮬레이션 결과 요약
#[derive(Debug, Clone)]
pub struct SoosimSummary {
    pub final_state: SoosimState,
    pub steps_completed: usize,
    pub cutoff_latched: bool,
    pub derated_steps: usize,
    pub sensor_failovers: u32,
    pub max_barrel_temp_c: f64,
    pub min_cooling_flow_pct: f64,
    pub max_discharge_amp: f64,
    pub min_magnetic_tesla: f64,
    pub cutoff_reason: Option<String>,
}

/// 수심(SOOSIM-V1) 엔진 감시·제어기
pub struct SoosimController {
    pub state_machine: SoosimStateMachine,
    pub sensors: SoosimSensors,
    power_command_pct: f64,
    cutoff_latched: bool,
    last_cutoff_reason: Option<String>,
}

impl Default for SoosimController {
    fn default() -> Self {
        Self::new()
    }
}

impl SoosimController {
    pub fn new() -> Self {
        Self {
            state_machine: SoosimStateMachine::new(),
            sensors: SoosimSensors::new(),
            power_command_pct: 0.0,
            cutoff_latched: false,
            last_cutoff_reason: None,
        }
    }

    pub fn is_cutoff_latched(&self) -> bool {
        self.cutoff_latched
    }

    #[cfg(test)]
    pub fn power_command_pct(&self) -> f64 {
        self.power_command_pct
    }

    fn latch_cutoff(&mut self, reason: String) -> String {
        self.cutoff_latched = true;
        self.power_command_pct = 0.0;
        let _ = self.state_machine.enter_emergency_cutoff();
        self.last_cutoff_reason = Some(reason.clone());
        reason
    }

    /// 1단계 수심(SOOSIM-V1) 엔진 실시간 감시 및 보호 제어
    pub fn step(&mut self, step: usize, sample: SoosimSample) -> Result<SoosimReplayStep, String> {
        let time_sec = step as f64;
        if self.cutoff_latched || self.state_machine.current() == SoosimState::EmergencyCutoff {
            self.power_command_pct = 0.0;
            return Err(
                "비상 차단 잠금 상태: 방전·추진이 영구 차단되어 재점화할 수 없습니다.".to_string(),
            );
        }

        let mut events: Vec<String> = Vec::new();

        // 1) 4종 이중화 센서 읽기 및 자동 전환
        let temp_r = match self.sensors.barrel_temp.read(sample.true_barrel_temp_c) {
            Ok(r) => {
                if let Some(m) = r.failover_notice.clone() {
                    events.push(m);
                }
                r
            }
            Err(e) => return Err(self.latch_cutoff(format!("센서 이중 고장: {}", e))),
        };
        let flow_r = match self.sensors.cooling_flow.read(sample.true_cooling_flow_pct) {
            Ok(r) => {
                if let Some(m) = r.failover_notice.clone() {
                    events.push(m);
                }
                r
            }
            Err(e) => return Err(self.latch_cutoff(format!("센서 이중 고장: {}", e))),
        };
        let curr_r = match self
            .sensors
            .discharge_current
            .read(sample.true_discharge_amp)
        {
            Ok(r) => {
                if let Some(m) = r.failover_notice.clone() {
                    events.push(m);
                }
                r
            }
            Err(e) => return Err(self.latch_cutoff(format!("센서 이중 고장: {}", e))),
        };
        let mag_r = match self.sensors.magnetic_field.read(sample.true_magnetic_tesla) {
            Ok(r) => {
                if let Some(m) = r.failover_notice.clone() {
                    events.push(m);
                }
                r
            }
            Err(e) => return Err(self.latch_cutoff(format!("센서 이중 고장: {}", e))),
        };

        let cur_state = self.state_machine.current();
        let active_propulsion = matches!(
            cur_state,
            SoosimState::PlasmaIgnition | SoosimState::NominalThrust | SoosimState::SafeDerated
        );

        // 2) 치명적 이상 감시 -> 즉시 방전·추진 차단 및 래치 잠금
        if temp_r.value > CRIT_BARREL_TEMP_C {
            return Err(self.latch_cutoff(format!(
                "PART-01 배럴 온도 치명 초과({:.1} 섭씨 > {:.0} 섭씨) → 즉시 방전·추진 차단 잠금!",
                temp_r.value, CRIT_BARREL_TEMP_C
            )));
        }
        if active_propulsion && flow_r.value < CRIT_COOLING_FLOW_PCT {
            return Err(self.latch_cutoff(format!(
                "나선형 물 냉각 유량 치명 저하({:.1}% < {:.0}%) → 즉시 방전·추진 차단 잠금!",
                flow_r.value, CRIT_COOLING_FLOW_PCT
            )));
        }
        if active_propulsion && curr_r.value > CRIT_CURRENT_AMP {
            return Err(self.latch_cutoff(format!(
                "중앙 음극 방전 전류 치명 급등({:.1} 암페어 > {:.0} 암페어) → 즉시 차단 잠금!",
                curr_r.value, CRIT_CURRENT_AMP
            )));
        }
        if active_propulsion
            && (mag_r.value < CRIT_MAGNETIC_LOW_TESLA || mag_r.value > CRIT_MAGNETIC_HIGH_TESLA)
        {
            return Err(self.latch_cutoff(format!(
                "초전도 자기 노즐 코일 이상/퀜치({:.2} 테슬라, 안전 {:.2}~{:.2} 테슬라) → 즉시 방전·추진 차단 잠금!",
                mag_r.value, CRIT_MAGNETIC_LOW_TESLA, CRIT_MAGNETIC_HIGH_TESLA
            )));
        }

        // 3) 경미한 이상 감시 -> 단계적 안전 감속 (100% -> 70% -> 55%)
        let mut mild_reasons: Vec<&str> = Vec::new();
        if temp_r.value > WARN_BARREL_TEMP_C {
            mild_reasons.push("양극 배럴 온도 상승");
        }
        if active_propulsion && flow_r.value < WARN_COOLING_FLOW_PCT {
            mild_reasons.push("나선형 물 냉각 유량 저하");
        }
        if active_propulsion && curr_r.value > WARN_CURRENT_AMP {
            mild_reasons.push("중앙 음극 방전 전류 급등");
        }
        if active_propulsion
            && (mag_r.value < WARN_MAGNETIC_LOW_TESLA || mag_r.value > WARN_MAGNETIC_HIGH_TESLA)
        {
            mild_reasons.push("초전도 코일 자기장 편차");
        }

        match cur_state {
            SoosimState::PreCoolMagnet | SoosimState::Standby | SoosimState::ShutdownComplete => {
                self.power_command_pct = 0.0;
            }
            SoosimState::PlasmaIgnition => {
                self.power_command_pct = 50.0;
            }
            SoosimState::NominalThrust | SoosimState::SafeDerated => {
                if !mild_reasons.is_empty() {
                    let prev = self.power_command_pct;
                    self.power_command_pct = if cur_state == SoosimState::SafeDerated {
                        (prev - 15.0).max(55.0)
                    } else {
                        70.0
                    };
                    if cur_state == SoosimState::NominalThrust {
                        let _ = self.state_machine.transition(SoosimState::SafeDerated);
                    }
                    events.push(format!(
                        "경미 이상({}) → 안전 감속({:.0}% 출력)",
                        mild_reasons.join(" + "),
                        self.power_command_pct
                    ));
                } else {
                    if cur_state == SoosimState::SafeDerated {
                        let _ = self.state_machine.transition(SoosimState::NominalThrust);
                        events.push("모든 감시 항목 정상 회복 → [정상 추진](100%) 복귀".to_string());
                    }
                    self.power_command_pct = 100.0;
                }
            }
            SoosimState::EmergencyCutoff => {
                self.power_command_pct = 0.0;
            }
        }

        Ok(SoosimReplayStep {
            step,
            time_sec,
            state: self.state_machine.current().label().to_string(),
            barrel_temp_c: temp_r.value,
            cooling_flow_pct: flow_r.value,
            cooling_flow_lpm: flow_r.value * (NOMINAL_FLOW_LPM / 100.0),
            discharge_current_amp: curr_r.value,
            magnetic_field_tesla: mag_r.value,
            power_command_pct: self.power_command_pct,
            cutoff_latched: self.cutoff_latched,
            temp_channel: temp_r.active_channel.label().to_string(),
            flow_channel: flow_r.active_channel.label().to_string(),
            current_channel: curr_r.active_channel.label().to_string(),
            magnet_channel: mag_r.active_channel.label().to_string(),
            events,
        })
    }

    pub fn total_failovers(&self) -> u32 {
        self.sensors.barrel_temp.failover_count()
            + self.sensors.cooling_flow.failover_count()
            + self.sensors.discharge_current.failover_count()
            + self.sensors.magnetic_field.failover_count()
    }
}

/// 수심(SOOSIM-V1) 엔진 20단계 시뮬레이션 실행기 (`cargo run -- --soosim`)
pub fn run_soosim_simulation(verbose: bool) -> (SoosimSummary, Vec<SoosimReplayStep>) {
    let mut ctrl = SoosimController::new();
    let mut steps: Vec<SoosimReplayStep> = Vec::with_capacity(20);

    if verbose {
        println!("=============================================================================");
        println!("  수심(SOOSIM-V1) 엔진 전용 감시·제어 시뮬레이터 (Rust 무-패닉 프레임워크)");
        println!("  • 정상 기준: 방전 전류 500 암페어 · 초전도 자기장 3.00 테슬라 · 냉각 유량 100%");
        println!("=============================================================================\n");
    }

    let mut derated_steps = 0usize;
    let mut max_barrel_temp_c = 0.0_f64;
    let mut min_cooling_flow_pct = 100.0_f64;
    let mut max_discharge_amp = 0.0_f64;
    let mut min_magnetic_tesla = NOMINAL_MAGNETIC_TESLA;
    let mut cutoff_reason: Option<String> = None;

    for step in 1..=20 {
        // 정상 운전 시퀀스 전환
        if step == 1 {
            let _ = ctrl.state_machine.transition(SoosimState::PreCoolMagnet);
        } else if step == 3 {
            let _ = ctrl.state_machine.transition(SoosimState::PlasmaIgnition);
        } else if step == 4 {
            let _ = ctrl.state_machine.transition(SoosimState::NominalThrust);
        }

        // 7단계: 주 방전 전류 센서 이상치(9,999 암페어) -> 예비 센서 자동 전환
        if step == 7 {
            ctrl.sensors
                .discharge_current
                .inject_primary_fault(FaultInjection::CorruptedValue(9_999.0));
        }

        let sample = match step {
            1 => SoosimSample {
                true_barrel_temp_c: 45.0,
                true_cooling_flow_pct: 80.0,
                true_discharge_amp: 0.0,
                true_magnetic_tesla: 1.50,
            },
            2 => SoosimSample {
                true_barrel_temp_c: 60.0,
                true_cooling_flow_pct: 100.0,
                true_discharge_amp: 0.0,
                true_magnetic_tesla: 2.95,
            },
            3 => SoosimSample {
                true_barrel_temp_c: 480.0,
                true_cooling_flow_pct: 100.0,
                true_discharge_amp: 320.0,
                true_magnetic_tesla: 3.00,
            },
            4..=7 => SoosimSample {
                true_barrel_temp_c: 690.0 + ((step - 4) as f64) * 18.0,
                true_cooling_flow_pct: 100.0,
                true_discharge_amp: NOMINAL_CURRENT_AMP,
                true_magnetic_tesla: NOMINAL_MAGNETIC_TESLA,
            },
            // 8~10단계: 나선형 물 냉각 유량 저하 + PART-01 배럴 온도 상승 -> 단계적 안전 감속
            8 => SoosimSample {
                true_barrel_temp_c: 815.0,
                true_cooling_flow_pct: 68.0,
                true_discharge_amp: 505.0,
                true_magnetic_tesla: 2.99,
            },
            9 => SoosimSample {
                true_barrel_temp_c: 842.0,
                true_cooling_flow_pct: 62.0,
                true_discharge_amp: 460.0,
                true_magnetic_tesla: 2.98,
            },
            10 => SoosimSample {
                true_barrel_temp_c: 790.0,
                true_cooling_flow_pct: 72.0,
                true_discharge_amp: 455.0,
                true_magnetic_tesla: 3.00,
            },
            // 11단계: 회복 -> 정상 추진 복귀
            11 => SoosimSample {
                true_barrel_temp_c: 710.0,
                true_cooling_flow_pct: 98.0,
                true_discharge_amp: NOMINAL_CURRENT_AMP,
                true_magnetic_tesla: NOMINAL_MAGNETIC_TESLA,
            },
            // 12~13단계: 중앙 음극 방전 전류 급등 -> 안전 감속
            12 => SoosimSample {
                true_barrel_temp_c: 760.0,
                true_cooling_flow_pct: 96.0,
                true_discharge_amp: 605.0,
                true_magnetic_tesla: 3.01,
            },
            13 => SoosimSample {
                true_barrel_temp_c: 745.0,
                true_cooling_flow_pct: 98.0,
                true_discharge_amp: 575.0,
                true_magnetic_tesla: 3.00,
            },
            // 14단계: 정상 복귀
            14 => SoosimSample {
                true_barrel_temp_c: 715.0,
                true_cooling_flow_pct: 100.0,
                true_discharge_amp: NOMINAL_CURRENT_AMP,
                true_magnetic_tesla: NOMINAL_MAGNETIC_TESLA,
            },
            // 15~16단계: 초전도 코일 자기장 미세 저하 -> 안전 감속
            15 => SoosimSample {
                true_barrel_temp_c: 730.0,
                true_cooling_flow_pct: 98.0,
                true_discharge_amp: 510.0,
                true_magnetic_tesla: 2.52,
            },
            16 => SoosimSample {
                true_barrel_temp_c: 735.0,
                true_cooling_flow_pct: 98.0,
                true_discharge_amp: 505.0,
                true_magnetic_tesla: 2.46,
            },
            // 17단계: 치명적 초전도 퀜치 급락 -> 즉시 방전·추진 차단 및 래치 잠금!
            17 => SoosimSample {
                true_barrel_temp_c: 780.0,
                true_cooling_flow_pct: 95.0,
                true_discharge_amp: 540.0,
                true_magnetic_tesla: 1.65,
            },
            // 18~20단계: 정상 신호가 다시 들어와도 래치 잠금으로 재점화 거부!
            _ => SoosimSample {
                true_barrel_temp_c: 420.0,
                true_cooling_flow_pct: 100.0,
                true_discharge_amp: 0.0,
                true_magnetic_tesla: 3.00,
            },
        };

        max_barrel_temp_c = max_barrel_temp_c.max(sample.true_barrel_temp_c);
        if step >= 3 && !ctrl.is_cutoff_latched() {
            min_cooling_flow_pct = min_cooling_flow_pct.min(sample.true_cooling_flow_pct);
            max_discharge_amp = max_discharge_amp.max(sample.true_discharge_amp);
            min_magnetic_tesla = min_magnetic_tesla.min(sample.true_magnetic_tesla);
        }

        match ctrl.step(step, sample) {
            Ok(rec) => {
                if rec.state == SoosimState::SafeDerated.label() {
                    derated_steps += 1;
                }
                if verbose {
                    for ev in &rec.events {
                        println!("   ⚡ [보호 동작] {}", ev);
                    }
                    println!(
                        "[{:02}단계 | {:<9}] 배럴 {:>5.0} 섭씨 | 유량 {:>5.1}% ({:>4.1} 분당 리터) | 방전 {:>5.0} 암페어 | 자기장 {:>4.2} 테슬라 | 출력 {:>3.0}%",
                        rec.step,
                        rec.state,
                        rec.barrel_temp_c,
                        rec.cooling_flow_pct,
                        rec.cooling_flow_lpm,
                        rec.discharge_current_amp,
                        rec.magnetic_field_tesla,
                        rec.power_command_pct
                    );
                }
                steps.push(rec);
            }
            Err(reason) => {
                if cutoff_reason.is_none() {
                    cutoff_reason = Some(reason.clone());
                }
                let rec = SoosimReplayStep {
                    step,
                    time_sec: step as f64,
                    state: ctrl.state_machine.current().label().to_string(),
                    barrel_temp_c: sample.true_barrel_temp_c,
                    cooling_flow_pct: sample.true_cooling_flow_pct,
                    cooling_flow_lpm: sample.true_cooling_flow_pct * (NOMINAL_FLOW_LPM / 100.0),
                    discharge_current_amp: 0.0,
                    magnetic_field_tesla: sample.true_magnetic_tesla,
                    power_command_pct: 0.0,
                    cutoff_latched: true,
                    temp_channel: ctrl.sensors.barrel_temp.active_channel().label().to_string(),
                    flow_channel: ctrl.sensors.cooling_flow.active_channel().label().to_string(),
                    current_channel: ctrl
                        .sensors
                        .discharge_current
                        .active_channel()
                        .label()
                        .to_string(),
                    magnet_channel: ctrl
                        .sensors
                        .magnetic_field
                        .active_channel()
                        .label()
                        .to_string(),
                    events: vec![reason.clone()],
                };
                if verbose {
                    println!(
                        "🚨 [{:02}단계 | {}] {}",
                        rec.step,
                        rec.state,
                        reason
                    );
                }
                steps.push(rec);
            }
        }
    }

    let summary = SoosimSummary {
        final_state: ctrl.state_machine.current(),
        steps_completed: steps.len(),
        cutoff_latched: ctrl.is_cutoff_latched(),
        derated_steps,
        sensor_failovers: ctrl.total_failovers(),
        max_barrel_temp_c,
        min_cooling_flow_pct,
        max_discharge_amp,
        min_magnetic_tesla,
        cutoff_reason,
    };

    if verbose {
        println!("\n=============================================================================");
        println!("  수심(SOOSIM-V1) 엔진 보호 시뮬레이션 요약");
        println!("  • 최종 상태          : [{}] (래치 잠금: {})",
                 summary.final_state.label(),
                 if summary.cutoff_latched { "활성" } else { "해제" });
        println!("  • 안전 감속 가동     : {} 단계", summary.derated_steps);
        println!("  • 센서 자동 전환     : {} 회", summary.sensor_failovers);
        println!(
            "  • 극치 기록          : 최고 배럴 {:.0} 섭씨 / 최저 유량 {:.1}% / 최고 전류 {:.0} 암페어 / 최저 자기장 {:.2} 테슬라",
            summary.max_barrel_temp_c,
            summary.min_cooling_flow_pct,
            summary.max_discharge_amp,
            summary.min_magnetic_tesla
        );
        println!("=============================================================================");
    }

    (summary, steps)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_soosim_state_machine_blocks_invalid_jump() {
        let mut sm = SoosimStateMachine::new();
        assert!(sm.transition(SoosimState::NominalThrust).is_err());
        assert!(sm.transition(SoosimState::PreCoolMagnet).is_ok());
        assert!(sm.transition(SoosimState::ShutdownComplete).is_err());
        assert!(sm.transition(SoosimState::PlasmaIgnition).is_ok());
        assert!(sm.transition(SoosimState::NominalThrust).is_ok());
        assert!(sm.transition(SoosimState::SafeDerated).is_ok());
        assert!(sm.transition(SoosimState::NominalThrust).is_ok());
        assert!(sm.transition(SoosimState::ShutdownComplete).is_ok());
        assert!(sm.transition(SoosimState::PreCoolMagnet).is_err());
    }

    #[test]
    fn test_soosim_sensor_failover_and_dual_cutoff() -> Result<(), String> {
        let mut ctrl = SoosimController::new();
        assert!(ctrl.state_machine.transition(SoosimState::PreCoolMagnet).is_ok());
        assert!(ctrl.state_machine.transition(SoosimState::PlasmaIgnition).is_ok());
        assert!(ctrl.state_machine.transition(SoosimState::NominalThrust).is_ok());

        ctrl.sensors
            .discharge_current
            .inject_primary_fault(FaultInjection::CorruptedValue(9_999.0));
        let rec = ctrl
            .step(
                1,
                SoosimSample {
                    true_barrel_temp_c: 700.0,
                    true_cooling_flow_pct: 100.0,
                    true_discharge_amp: 500.0,
                    true_magnetic_tesla: 3.0,
                },
            )
            .map_err(|e| format!("단일 전류 센서 고장은 자동 전환되어야 합니다: {}", e))?;
        assert_eq!(rec.current_channel, "예비 센서");
        assert!((rec.discharge_current_amp - 500.0).abs() < 1e-6);

        ctrl.sensors
            .discharge_current
            .inject_backup_fault(FaultInjection::HardwareDisconnect);
        assert!(ctrl
            .step(
                2,
                SoosimSample {
                    true_barrel_temp_c: 700.0,
                    true_cooling_flow_pct: 100.0,
                    true_discharge_amp: 500.0,
                    true_magnetic_tesla: 3.0,
                },
            )
            .is_err());
        assert!(ctrl.is_cutoff_latched());
        assert_eq!(ctrl.state_machine.current(), SoosimState::EmergencyCutoff);
        Ok(())
    }

    #[test]
    fn test_soosim_mild_anomaly_gradual_derating_and_recovery() -> Result<(), String> {
        let mut ctrl = SoosimController::new();
        assert!(ctrl.state_machine.transition(SoosimState::PreCoolMagnet).is_ok());
        assert!(ctrl.state_machine.transition(SoosimState::PlasmaIgnition).is_ok());
        assert!(ctrl.state_machine.transition(SoosimState::NominalThrust).is_ok());

        let mild = SoosimSample {
            true_barrel_temp_c: 830.0,
            true_cooling_flow_pct: 66.0,
            true_discharge_amp: 510.0,
            true_magnetic_tesla: 3.0,
        };
        let r1 = ctrl.step(1, mild)?;
        assert_eq!(r1.state, SoosimState::SafeDerated.label());
        assert!((r1.power_command_pct - 70.0).abs() < 1e-6);

        let r2 = ctrl.step(2, mild)?;
        assert!((r2.power_command_pct - 55.0).abs() < 1e-6);

        let nominal = SoosimSample {
            true_barrel_temp_c: 700.0,
            true_cooling_flow_pct: 100.0,
            true_discharge_amp: 500.0,
            true_magnetic_tesla: 3.0,
        };
        let r3 = ctrl.step(3, nominal)?;
        assert_eq!(r3.state, SoosimState::NominalThrust.label());
        assert!((r3.power_command_pct - 100.0).abs() < 1e-6);
        Ok(())
    }

    #[test]
    fn test_soosim_critical_quench_latches_cutoff() {
        let mut ctrl = SoosimController::new();
        assert!(ctrl.state_machine.transition(SoosimState::PreCoolMagnet).is_ok());
        assert!(ctrl.state_machine.transition(SoosimState::PlasmaIgnition).is_ok());
        assert!(ctrl.state_machine.transition(SoosimState::NominalThrust).is_ok());

        let quench = SoosimSample {
            true_barrel_temp_c: 720.0,
            true_cooling_flow_pct: 100.0,
            true_discharge_amp: 520.0,
            true_magnetic_tesla: 1.7,
        };
        assert!(ctrl.step(1, quench).is_err());
        assert!(ctrl.is_cutoff_latched());
        assert_eq!(ctrl.power_command_pct(), 0.0);

        // 정상 값 재유입 시에도 차단 잠금 유지
        let ok_sample = SoosimSample {
            true_barrel_temp_c: 500.0,
            true_cooling_flow_pct: 100.0,
            true_discharge_amp: 0.0,
            true_magnetic_tesla: 3.0,
        };
        assert!(ctrl.step(2, ok_sample).is_err());
        assert_eq!(ctrl.state_machine.current(), SoosimState::EmergencyCutoff);
    }

    #[test]
    fn test_soosim_full_20_step_simulation() {
        let (summary, steps) = run_soosim_simulation(false);
        assert_eq!(steps.len(), 20);
        assert_eq!(summary.sensor_failovers, 1);
        assert!(summary.derated_steps >= 4);
        assert!(summary.cutoff_latched);
        assert_eq!(summary.final_state, SoosimState::EmergencyCutoff);
    }
}
