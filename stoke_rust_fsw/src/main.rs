//! ============================================================================
//! main.rs — 스토크 스페이스 스타일 2단 재사용 로켓 Rust 비행 소프트웨어 실행기 & 테스트
//! ============================================================================
//!
//! 고도 50,000미터 대기권 재진입부터 지면 수직 착륙까지 20단계 시뮬레이션을 수행합니다.
//! 모든 센서 읽기, 추력기 계산, 열차폐막 제어, 상태 전환은 `.unwrap()` / `.expect()` 없이
//! 오직 `Result`와 `match`로만 안전하게 처리합니다.

mod physics_sim;
mod replay_export;
mod sensors;
mod soosim_v1;
mod state;
mod thermal_shield;
mod thruster_ring;

use sensors::{FaultInjection, SensorChannel, SensorSuite};
use state::{FlightState, FlightStateMachine};
use thermal_shield::{ThermalControlOutput, ThermalShieldController, SAFE_TEMP_LIMIT_C};
use thruster_ring::{ThrusterCommand, ThrusterRingController, THRUSTER_COUNT};

/// 한 제어 단계의 검증 완료 텔레메트리 기록
#[derive(Debug, Clone)]
pub struct StepTelemetry {
    pub state: FlightState,
    pub altitude_m: f64,
    pub velocity_mps: f64,
    pub shield_temp_c: f64,
    pub temp_channel: SensorChannel,
    pub tilt_channel: SensorChannel,
    pub pitch_channel: SensorChannel,
    pub tilt_deg: f64,
    pub thermal: ThermalControlOutput,
    pub thrusters: ThrusterCommand,
    pub notices: Vec<String>,
}

/// 전체 시뮬레이션 결과 요약 (테스트 및 리포트 검증용)
#[derive(Debug, Clone)]
pub struct MissionSummary {
    pub final_state: FlightState,
    pub steps_completed: usize,
    pub max_shield_temp_c: f64,
    pub max_valve_open_pct: f64,
    pub temp_failover_count: u32,
    pub tilt_failover_count: u32,
    pub healthy_thrusters_final: usize,
    pub coolant_remaining_pct: f64,
    pub abort_reason: Option<String>,
    pub step5_failover_logged: bool,
    pub step10_engine_out_active: bool,
    pub step14_temp_c: f64,
    pub step14_valve_open_pct: f64,
    pub landing_tilt_deg: f64,
}

/// 스토크 스페이스 스타일 2단 재사용 로켓 통합 비행 컴퓨터
pub struct StokeFlightComputer {
    pub state_machine: FlightStateMachine,
    pub sensors: SensorSuite,
    pub thruster_ring: ThrusterRingController,
    pub thermal_shield: ThermalShieldController,
    last_thruster_cmd: ThrusterCommand,
    last_abort_reason: Option<String>,
}

impl Default for StokeFlightComputer {
    fn default() -> Self {
        Self::new()
    }
}

impl StokeFlightComputer {
    pub fn new() -> Self {
        let thruster_ring = ThrusterRingController::new();
        let last_thruster_cmd = thruster_ring.shutdown_all();
        Self {
            state_machine: FlightStateMachine::new(),
            sensors: SensorSuite::new(),
            thruster_ring,
            thermal_shield: ThermalShieldController::new(),
            last_thruster_cmd,
            last_abort_reason: None,
        }
    }

    pub fn last_thruster_cmd(&self) -> &ThrusterCommand {
        &self.last_thruster_cmd
    }

    pub fn last_abort_reason(&self) -> Option<&str> {
        self.last_abort_reason.as_deref()
    }

    /// 위험 상황 발생 시 즉시 비상안전모드로 전환하고 모든 추력기를 영구 차단(래치)합니다.
    fn trigger_emergency(&mut self, reason: String) -> String {
        let _ = self.state_machine.enter_emergency_safe_mode();
        self.last_thruster_cmd = self.thruster_ring.engage_safe_cutoff();
        self.last_abort_reason = Some(reason.clone());
        reason
    }

    /// 1축 호환 비행 제어 1단계 실행 (내부적으로 2축 제어기에 앞뒤 기울기 0도로 위임)
    pub fn step_control(
        &mut self,
        altitude_m: f64,
        velocity_mps: f64,
        true_temp_c: f64,
        true_tilt_deg: f64,
        true_tilt_rate_deg_s: f64,
        base_throttle_pct: f64,
    ) -> Result<StepTelemetry, String> {
        self.step_control_2axis(
            altitude_m,
            velocity_mps,
            true_temp_c,
            0.0,
            0.0,
            true_tilt_deg,
            true_tilt_rate_deg_s,
            base_throttle_pct,
        )
    }

    /// 2축(앞뒤 피치·좌우 롤) 비행 제어 1단계 실행:
    ///   0) 비상안전모드/추력기 차단 래치 및 고도·속도 입력 유효성 검사
    ///   1) 이중화 온도·좌우 기울기·앞뒤 기울기 센서 읽기 & 자동 페일오버
    ///   2) 능동 냉각 열차폐막 밸브 계산(누설 시 잔량 30% 미만 절약 모드) & 과열 감시
    ///   3) 8기 원형 추력기 2축 차동 추력 및 엔진 아웃 보상 계산 (지상 단계는 0% 강제)
    #[allow(clippy::too_many_arguments)]
    pub fn step_control_2axis(
        &mut self,
        altitude_m: f64,
        velocity_mps: f64,
        true_temp_c: f64,
        true_pitch_deg: f64,
        true_pitch_rate_deg_s: f64,
        true_roll_deg: f64,
        true_roll_rate_deg_s: f64,
        base_throttle_pct: f64,
    ) -> Result<StepTelemetry, String> {
        // 0단계: 비상안전모드 래치 상태에서는 어떤 정상 값이 들어와도 재점화를 거부합니다.
        if self.state_machine.current() == FlightState::EmergencySafeMode
            || self.thruster_ring.is_cutoff_latched()
        {
            return Err(
                "비상안전모드 래치 상태: 모든 추력기가 영구 차단되어 비행을 재개할 수 없습니다."
                    .to_string(),
            );
        }

        if !altitude_m.is_finite() || altitude_m < 0.0 {
            return Err(self.trigger_emergency(format!(
                "비상안전모드 진입: 유효하지 않은 고도 값({} 미터)",
                altitude_m
            )));
        }
        if !velocity_mps.is_finite() || velocity_mps < 0.0 {
            return Err(self.trigger_emergency(format!(
                "비상안전모드 진입: 유효하지 않은 속도 값({} 초속 미터)",
                velocity_mps
            )));
        }

        let mut notices: Vec<String> = Vec::new();

        // 1단계: 이중화 온도 센서 검증 및 읽기
        let temp_reading = match self.sensors.temperature.read(true_temp_c) {
            Ok(reading) => {
                if let Some(msg) = reading.failover_notice.clone() {
                    notices.push(msg);
                }
                reading
            }
            Err(err) => {
                return Err(self.trigger_emergency(format!("비상안전모드 진입: {}", err)));
            }
        };

        // 2단계: 이중화 좌우(롤) 기울기 센서 검증 및 읽기
        let tilt_reading = match self.sensors.tilt.read(true_roll_deg) {
            Ok(reading) => {
                if let Some(msg) = reading.failover_notice.clone() {
                    notices.push(msg);
                }
                reading
            }
            Err(err) => {
                return Err(self.trigger_emergency(format!("비상안전모드 진입: {}", err)));
            }
        };

        // 2-1단계: 이중화 앞뒤(피치) 기울기 센서 검증 및 읽기
        let pitch_reading = match self.sensors.pitch_tilt.read(true_pitch_deg) {
            Ok(reading) => {
                if let Some(msg) = reading.failover_notice.clone() {
                    notices.push(msg);
                }
                reading
            }
            Err(err) => {
                return Err(self.trigger_emergency(format!("비상안전모드 진입: {}", err)));
            }
        };

        // 3단계: 능동 냉각 금속 열차폐막 온도 제어
        let current_state = self.state_machine.current();
        let is_reentry = current_state == FlightState::AtmosphericReentry;
        let thermal = match self.thermal_shield.update(temp_reading.value, is_reentry) {
            Ok(output) => output,
            Err(err) => {
                return Err(self.trigger_emergency(format!("비상안전모드 진입: {}", err)));
            }
        };

        // 4단계: 지상 대기/착륙완료 단계에서는 호출자가 큰 출력을 요청해도 0%로 강제합니다.
        let effective_throttle_pct = match current_state {
            FlightState::PadIdle | FlightState::Landed => 0.0,
            FlightState::OrbitalFlight
            | FlightState::AtmosphericReentry
            | FlightState::LandingBurn
            | FlightState::EmergencySafeMode => base_throttle_pct,
        };

        let thrusters = match self.thruster_ring.compute_differential_throttling_2axis(
            effective_throttle_pct,
            pitch_reading.value,
            true_pitch_rate_deg_s,
            tilt_reading.value,
            true_roll_rate_deg_s,
        ) {
            Ok(cmd) => cmd,
            Err(err) => {
                return Err(self.trigger_emergency(format!("비상안전모드 진입: {}", err)));
            }
        };

        self.last_thruster_cmd = thrusters.clone();

        Ok(StepTelemetry {
            state: current_state,
            altitude_m,
            velocity_mps,
            shield_temp_c: temp_reading.value,
            temp_channel: temp_reading.active_channel,
            tilt_channel: tilt_reading.active_channel,
            pitch_channel: pitch_reading.active_channel,
            tilt_deg: tilt_reading.value,
            thermal,
            thrusters,
            notices,
        })
    }
}

/// 8기 추력기 개별 출력(%)을 한 줄의 보기 좋은 문자열로 정리합니다.
fn format_thrusters(cmd: &ThrusterCommand, ring: &ThrusterRingController) -> String {
    let mut parts: Vec<String> = Vec::with_capacity(THRUSTER_COUNT);
    for i in 0..THRUSTER_COUNT {
        let pct = match cmd.throttles_pct.get(i) {
            Some(v) => *v,
            None => 0.0,
        };
        if ring.is_failed(i + 1) {
            parts.push(format!("{}번:고장(0%)", i + 1));
        } else {
            parts.push(format!("{}번:{:.0}%", i + 1, pct));
        }
    }
    parts.join(" ")
}

/// 고도 50,000미터 대기권 재진입 ~ 지면 수직 착륙 20단계 시뮬레이션을 실행합니다.
pub fn run_reentry_landing_simulation(verbose: bool) -> MissionSummary {
    let mut fc = StokeFlightComputer::new();

    if verbose {
        println!("==========================================================================");
        println!("  스토크 스페이스(Stoke Space) 스타일 2단 재사용 로켓 비행 컴퓨터 시뮬레이터");
        println!("  언어: Rust (비행 제어 루프 .unwrap()/.expect() 0건 · Result/match 안전 처리)");
        println!("==========================================================================\n");
    }

    // 발사대기 -> 궤도비행 -> 대기권재진입 상태 전환 (모든 전환 결과를 match로 검사)
    let init_ok = match fc.state_machine.transition(FlightState::OrbitalFlight) {
        Ok(_) => match fc.state_machine.transition(FlightState::AtmosphericReentry) {
            Ok(_) => true,
            Err(e) => {
                if verbose {
                    println!("[초기화 오류] {}", e);
                }
                false
            }
        },
        Err(e) => {
            if verbose {
                println!("[초기화 오류] {}", e);
            }
            false
        }
    };

    if !init_ok {
        return MissionSummary {
            final_state: fc.state_machine.current(),
            steps_completed: 0,
            max_shield_temp_c: 0.0,
            max_valve_open_pct: 0.0,
            temp_failover_count: 0,
            tilt_failover_count: 0,
            healthy_thrusters_final: fc.thruster_ring.healthy_count(),
            coolant_remaining_pct: fc.thermal_shield.coolant_remaining_pct(),
            abort_reason: Some("초기 상태 전환 실패".to_string()),
            step5_failover_logged: false,
            step10_engine_out_active: false,
            step14_temp_c: 0.0,
            step14_valve_open_pct: 0.0,
            landing_tilt_deg: 0.0,
        };
    }

    if verbose {
        println!(
            "초기 상태: [발사대기] → [궤도비행] → [{}] 진입 (고도 50,000 미터)\n",
            fc.state_machine.current()
        );
    }

    // 20단계 고도(미터) 및 하강 속도(초속 미터) 비행 경로 프로파일
    const ALTITUDES_M: [f64; 20] = [
        50_000.0, 46_200.0, 42_100.0, 38_000.0, 33_800.0,
        29_600.0, 25_400.0, 21_300.0, 17_400.0, 13_900.0,
        10_800.0,  8_200.0,  6_100.0,  4_600.0,  3_600.0,
         2_400.0,  1_100.0,    320.0,     45.0,      0.0,
    ];
    const VELOCITIES_MPS: [f64; 20] = [
        1_650.0, 1_560.0, 1_460.0, 1_350.0, 1_230.0,
        1_100.0,   960.0,   820.0,   680.0,   550.0,
          440.0,   350.0,   275.0,   215.0,   170.0,
          120.0,    65.0,    22.0,     4.0,     0.0,
    ];
    // 각 단계 공기 마찰 가열량 (섭씨 환산) — 인위적 상한 고정 없이 14단계에서 자연 최고 발열 형성
    const AERO_HEAT_C: [f64; 20] = [
        120.0, 145.0, 165.0, 185.0, 210.0,
        225.0, 240.0, 255.0, 270.0, 285.0,
        295.0, 310.0, 325.0, 365.0,  80.0,
         20.0,  10.0,   0.0,   0.0,   0.0,
    ];

    let mut true_temp_c = 280.0;
    let mut prev_cooling_power_c = 0.0;
    let mut true_tilt_deg: f64 = 0.5;
    let mut true_tilt_rate_deg_s = 0.0;

    let mut max_shield_temp_c = 0.0;
    let mut max_valve_open_pct = 0.0;
    let mut steps_completed = 0;
    let mut abort_reason: Option<String> = None;
    let mut step5_failover_logged = false;
    let mut step10_engine_out_active = false;
    let mut step14_temp_c = 0.0;
    let mut step14_valve_open_pct = 0.0;

    for step in 1..=20 {
        let idx = step - 1;
        let altitude_m = match ALTITUDES_M.get(idx) {
            Some(v) => *v,
            None => 0.0,
        };
        let velocity_mps = match VELOCITIES_MPS.get(idx) {
            Some(v) => *v,
            None => 0.0,
        };
        let aero_heat_c = match AERO_HEAT_C.get(idx) {
            Some(v) => *v,
            None => 0.0,
        };

        // 16단계: 대기권재진입 -> 착륙연소 전환
        if step == 16 {
            match fc.state_machine.transition(FlightState::LandingBurn) {
                Ok(new_state) => {
                    if verbose {
                        println!("\n★ [비행 단계 전환] [대기권재진입] → [{}] 개시 (남은 7기 추력기 역추진 감속)", new_state);
                    }
                }
                Err(err) => {
                    abort_reason = Some(fc.trigger_emergency(format!("비상안전모드 진입: {}", err)));
                    break;
                }
            }
        }

        // 이전 단계 능동 냉각 효과를 반영해 이번 단계 실제 열차폐막 온도 계산 (인위적 상한 제거!)
        let natural_cool = if step >= 15 { 130.0 } else { 20.0 };
        true_temp_c = (true_temp_c + aero_heat_c - prev_cooling_power_c - natural_cool).max(120.0);

        // [돌발 상황 1 — 5단계] 주 온도 센서 고장 (물리 불가능 값 9,999 섭씨 출력)
        if step == 5 {
            fc.sensors
                .temperature
                .inject_primary_fault(FaultInjection::CorruptedValue(9_999.0));
            if verbose {
                println!("\n⚡ [5단계 돌발 상황] 우주 방사선 간섭으로 주 온도 센서가 9,999.0 섭씨 이상 값을 보냅니다!");
            }
        }

        // [돌발 상황 2 — 10단계] 강한 대기권 돌풍 + 3번 추력기 고장
        if step == 10 {
            true_tilt_deg += 12.0;
            true_tilt_rate_deg_s += 4.5;
            match fc.thruster_ring.inject_failure(3) {
                Ok(()) => {
                    if verbose {
                        println!("\n⚡ [10단계 돌발 상황] 강한 대기권 돌풍(기울기 급증) + 3번 추력기 고장 발생!");
                        println!("   → 나머지 7기 추력기가 차동 추력(엔진 아웃 보상)으로 수직 자세를 복구합니다.");
                    }
                }
                Err(err) => {
                    abort_reason = Some(fc.trigger_emergency(err.to_string()));
                    break;
                }
            }
        }

        // [돌발 상황 3 — 14단계] 재진입 최고 발열 구간 안내 (온도 덮어쓰기 없이 실제 열수지 결과 사용)
        if step == 14 && verbose {
            println!("\n🔥 [14단계 최고 발열 구간] 대기 마찰열 급증! 금속 열차폐막 능동 냉각 밸브 최대 방어 가동!");
        }

        // 단계별 기본 추력 설정 (착륙완료 단계인 20단계는 엔진 정지 0%)
        let base_throttle_pct = if step == 20 {
            0.0
        } else if (16..=19).contains(&step) {
            62.0
        } else if (10..=15).contains(&step) {
            35.0
        } else {
            20.0
        };

        // 20단계: 실제 수직 자세(±5.0도 이하)와 저속(10 초속 미터 이하)을 검증한 뒤에만 착륙완료 전환
        if step == 20 {
            if true_tilt_deg.abs() > 5.0 || velocity_mps > 10.0 {
                abort_reason = Some(fc.trigger_emergency(format!(
                    "비상안전모드 진입: 착륙 안전 조건 미충족(기울기 {:.1} 도, 속도 {:.1} 초속 미터)",
                    true_tilt_deg, velocity_mps
                )));
                break;
            }
            match fc.state_machine.transition(FlightState::Landed) {
                Ok(_) => {}
                Err(err) => {
                    abort_reason = Some(fc.trigger_emergency(err.to_string()));
                    break;
                }
            }
        }

        match fc.step_control(
            altitude_m,
            velocity_mps,
            true_temp_c,
            true_tilt_deg,
            true_tilt_rate_deg_s,
            base_throttle_pct,
        ) {
            Ok(tel) => {
                steps_completed = step;
                if tel.shield_temp_c > max_shield_temp_c {
                    max_shield_temp_c = tel.shield_temp_c;
                }
                if tel.thermal.valve_open_pct > max_valve_open_pct {
                    max_valve_open_pct = tel.thermal.valve_open_pct;
                }
                if step == 5 && !tel.notices.is_empty() {
                    step5_failover_logged = true;
                }
                if step == 10 && tel.thrusters.engine_out_active && tel.thrusters.healthy_count == 7 {
                    step10_engine_out_active = true;
                }
                if step == 14 {
                    step14_temp_c = tel.shield_temp_c;
                    step14_valve_open_pct = tel.thermal.valve_open_pct;
                }

                prev_cooling_power_c = tel.thermal.cooling_power_c;

                if verbose {
                    for note in &tel.notices {
                        println!("   [자동 보호] {}", note);
                    }
                    println!(
                        "[{:02}단계 | {}] 고도 {:>6.0} 미터 | 속도 {:>5.0} 초속 미터 | 열차폐막 {:>6.1} 섭씨 ({}) | 냉각 밸브 {:>5.1}% (잔량 {:>5.1}%) | 기울기 {:>+5.1} 도",
                        step,
                        tel.state.label(),
                        tel.altitude_m,
                        tel.velocity_mps,
                        tel.shield_temp_c,
                        tel.temp_channel.label(),
                        tel.thermal.valve_open_pct,
                        tel.thermal.coolant_remaining_pct,
                        tel.tilt_deg,
                    );
                    if step == 10 || step == 11 || step == 12 || step == 16 || step == 20 {
                        println!(
                            "   └─ 추력기({}/8기 정상, 평균 {:.1}%): {}",
                            tel.thrusters.healthy_count,
                            tel.thrusters.average_thrust_pct,
                            format_thrusters(&tel.thrusters, &fc.thruster_ring)
                        );
                    }
                    if step == 14 {
                        println!(
                            "   └─ [방어 성공] 안전 한계({:.0} 섭씨) 대비 여유 {:.1} 섭씨 확보! ({})",
                            SAFE_TEMP_LIMIT_C,
                            SAFE_TEMP_LIMIT_C - tel.shield_temp_c,
                            tel.thermal.mode.label()
                        );
                    }
                }

                // 폐루프 자세 동역학 업데이트 (인위적인 기울기 0도 강제 초기화 제거)
                if step < 20 {
                    let restoring_accel = -tel.thrusters.net_pitch_torque * 0.085;
                    let damping = -true_tilt_rate_deg_s * 0.72;
                    true_tilt_rate_deg_s += restoring_accel + damping;
                    true_tilt_deg =
                        (true_tilt_deg + true_tilt_rate_deg_s * 0.85).clamp(-35.0, 35.0);
                    if true_tilt_deg.abs() < 0.35 && true_tilt_rate_deg_s.abs() < 0.35 {
                        true_tilt_deg *= 0.4;
                        true_tilt_rate_deg_s *= 0.4;
                    }
                }
            }
            Err(reason) => {
                if verbose {
                    println!("🚨 [{}단계 중단] {}", step, reason);
                }
                abort_reason = Some(reason);
                break;
            }
        }
    }

    let summary = MissionSummary {
        final_state: fc.state_machine.current(),
        steps_completed,
        max_shield_temp_c,
        max_valve_open_pct,
        temp_failover_count: fc.sensors.temperature.failover_count(),
        tilt_failover_count: fc.sensors.tilt.failover_count(),
        healthy_thrusters_final: fc.thruster_ring.healthy_count(),
        coolant_remaining_pct: fc.thermal_shield.coolant_remaining_pct(),
        abort_reason,
        step5_failover_logged,
        step10_engine_out_active,
        step14_temp_c,
        step14_valve_open_pct,
        landing_tilt_deg: true_tilt_deg,
    };

    if verbose {
        println!("\n==========================================================================");
        println!("  임무 결과 요약 리포트");
        println!("  • 최종 상태          : [{}]", summary.final_state.label());
        println!("  • 완료 단계          : {} / 20 단계", summary.steps_completed);
        println!(
            "  • 최고 열차폐막 온도 : {:.1} 섭씨 (안전 한계 {:.0} 섭씨 이하)",
            summary.max_shield_temp_c, SAFE_TEMP_LIMIT_C
        );
        println!(
            "  • 냉각 밸브 최대 개방: {:.1}% (남은 냉각제 {:.1}%)",
            summary.max_valve_open_pct, summary.coolant_remaining_pct
        );
        println!(
            "  • 센서 자동 전환     : 온도 {}회 / 기울기 {}회",
            summary.temp_failover_count, summary.tilt_failover_count
        );
        println!(
            "  • 정상 추력기 유지   : {} / {} 기 (3번 고장 보상 후 수직 착륙)",
            summary.healthy_thrusters_final, THRUSTER_COUNT
        );
        println!("  • 최종 착륙 기울기   : {:+.2} 도", summary.landing_tilt_deg);
        println!("==========================================================================");
    }

    summary
}

fn main() {
    let mode = std::env::args().nth(1);
    let showcase_cfg = physics_sim::MissionConfig::showcase_nominal();

    let (stoke_summary, stoke_steps, stress_summary, soosim_summary, soosim_steps, exit_code) =
        match mode.as_deref() {
            Some("--stress-test") => {
                let stress = physics_sim::run_monte_carlo_stress_test(1_000, true);
                let (st_sum, st_steps) = physics_sim::run_physics_mission(&showcase_cfg, false);
                let (so_sum, so_steps) = soosim_v1::run_soosim_simulation(false);
                (st_sum, st_steps, stress, so_sum, so_steps, 0)
            }
            Some("--soosim") => {
                let (so_sum, so_steps) = soosim_v1::run_soosim_simulation(true);
                let (st_sum, st_steps) = physics_sim::run_physics_mission(&showcase_cfg, false);
                let stress = physics_sim::run_monte_carlo_stress_test(1_000, false);
                (st_sum, st_steps, stress, so_sum, so_steps, 0)
            }
            Some("--legacy") => {
                let legacy = run_reentry_landing_simulation(true);
                let code = if legacy.final_state == FlightState::Landed { 0 } else { 1 };
                std::process::exit(code);
            }
            Some(unknown) => {
                println!(
                    "사용법: cargo run [-- --stress-test | --soosim | --legacy]\n알 수 없는 옵션: {}",
                    unknown
                );
                std::process::exit(2);
            }
            None => {
                let (st_sum, st_steps) = physics_sim::run_physics_mission(&showcase_cfg, true);
                let stress = physics_sim::run_monte_carlo_stress_test(1_000, false);
                let (so_sum, so_steps) = soosim_v1::run_soosim_simulation(false);
                let code = if st_sum.final_state == FlightState::Landed && !st_sum.crashed {
                    0
                } else {
                    1
                };
                (st_sum, st_steps, stress, so_sum, so_steps, code)
            }
        };

    match replay_export::write_replay_files(
        &stoke_summary,
        &stoke_steps,
        &stress_summary,
        &soosim_summary,
        &soosim_steps,
    ) {
        Ok((json_path, js_path)) => {
            println!(
                "\n[리플레이 데이터 저장 완료] {}, {}",
                json_path.display(),
                js_path.display()
            );
        }
        Err(err) => {
            eprintln!("\n[리플레이 데이터 저장 오류] {}", err);
            std::process::exit(1);
        }
    }

    if exit_code != 0 {
        std::process::exit(exit_code);
    }
}

// ============================================================================
// 자동 단위 테스트 10종 (테스트 코드에서도 .unwrap() / .expect() / panic! 0건)
// ============================================================================
#[cfg(test)]
mod tests {
    use super::*;
    use thermal_shield::ThermalError;
    use thruster_ring::ThrusterError;

    /// [테스트 1] 잘못된 상태 전환 차단 검증
    #[test]
    fn test_invalid_state_transition_blocked() {
        let mut sm = FlightStateMachine::new();
        assert_eq!(sm.current(), FlightState::PadIdle);

        assert!(sm.transition(FlightState::AtmosphericReentry).is_err());
        assert!(sm.transition(FlightState::Landed).is_err());
        assert_eq!(sm.current(), FlightState::PadIdle);

        assert!(sm.transition(FlightState::OrbitalFlight).is_ok());
        assert!(sm.transition(FlightState::Landed).is_err());
        assert_eq!(sm.current(), FlightState::OrbitalFlight);

        assert!(sm.transition(FlightState::AtmosphericReentry).is_ok());
        assert!(sm.transition(FlightState::LandingBurn).is_ok());
        assert!(sm.transition(FlightState::Landed).is_ok());
        assert!(sm.transition(FlightState::OrbitalFlight).is_err());
        assert!(sm.transition(FlightState::EmergencySafeMode).is_err());
    }

    /// [테스트 2] 주 센서 이상 값/단선 시 예비 센서 자동 전환 + 둘 다 고장 시 비상안전모드
    #[test]
    fn test_dual_sensor_auto_failover_and_dual_failure() -> Result<(), String> {
        let mut fc = StokeFlightComputer::new();
        assert!(fc.state_machine.transition(FlightState::OrbitalFlight).is_ok());
        assert!(fc
            .state_machine
            .transition(FlightState::AtmosphericReentry)
            .is_ok());

        fc.sensors
            .temperature
            .inject_primary_fault(FaultInjection::CorruptedValue(9_999.0));
        let tel = fc
            .step_control(30_000.0, 1_000.0, 750.0, 0.0, 0.0, 30.0)
            .map_err(|e| format!("단일 주 센서 고장은 복구되어야 합니다: {}", e))?;

        assert_eq!(tel.temp_channel, SensorChannel::Backup);
        assert!((tel.shield_temp_c - 750.0).abs() < 1e-6);
        assert!(tel.notices.iter().any(|n| n.contains("자동 전환")));
        assert_eq!(fc.sensors.temperature.failover_count(), 1);

        // 예비 센서까지 단선 -> 즉시 비상안전모드 및 추력기 영구 차단 래치
        fc.sensors
            .temperature
            .inject_backup_fault(FaultInjection::HardwareDisconnect);
        let result = fc.step_control(28_000.0, 900.0, 760.0, 0.0, 0.0, 30.0);
        assert!(result.is_err());
        assert_eq!(fc.state_machine.current(), FlightState::EmergencySafeMode);
        assert!(fc.thruster_ring.is_cutoff_latched());
        Ok(())
    }

    /// [테스트 3] 허용 범위 내 급변(주 1,400 섭씨 vs 예비 650 섭씨) 교차 검증 자동 전환
    #[test]
    fn test_sensor_in_range_spike_cross_validation() -> Result<(), String> {
        let mut fc = StokeFlightComputer::new();
        assert!(fc.state_machine.transition(FlightState::OrbitalFlight).is_ok());
        assert!(fc
            .state_machine
            .transition(FlightState::AtmosphericReentry)
            .is_ok());

        // 정상 기준값 640 섭씨를 먼저 1회 기록
        let _ = fc
            .step_control(32_000.0, 1_100.0, 640.0, 0.0, 0.0, 20.0)
            .map_err(|e| format!("정상 측정 실패: {}", e))?;

        // 주 센서만 물리 범위(-100~2500) 안쪽의 비정상 급변(1,400 섭씨) 출력
        fc.sensors
            .temperature
            .inject_primary_fault(FaultInjection::CorruptedValue(1_400.0));
        let tel = fc
            .step_control(30_000.0, 1_000.0, 650.0, 0.0, 0.0, 20.0)
            .map_err(|e| format!("교차 검증 전환 실패: {}", e))?;

        assert_eq!(tel.temp_channel, SensorChannel::Backup);
        assert!((tel.shield_temp_c - 650.0).abs() < 1e-6);
        assert!(tel.notices.iter().any(|n| n.contains("불일치 감지")));
        assert_eq!(fc.sensors.temperature.failover_count(), 1);
        Ok(())
    }

    /// [테스트 4] 8기 추력기 차동 추력 방향 검증 + 0% 명령 시 오점화 방지
    #[test]
    fn test_differential_throttling_direction() -> Result<(), String> {
        let ring = ThrusterRingController::new();
        let arms = ring.arm_x();

        let right_cmd = ring
            .compute_differential_throttling(50.0, 10.0, 0.0)
            .map_err(|e| format!("오른쪽 차동 추력 실패: {}", e))?;
        let mut right_sum = 0.0;
        let mut left_sum = 0.0;
        for i in 0..THRUSTER_COUNT {
            if let (Some(t), Some(x)) = (right_cmd.throttles_pct.get(i), arms.get(i)) {
                if *x > 0.0 {
                    right_sum += *t;
                } else {
                    left_sum += *t;
                }
            }
        }
        assert!(right_sum > left_sum);
        assert!(right_cmd.net_pitch_torque > 0.0);

        let left_cmd = ring
            .compute_differential_throttling(50.0, -10.0, 0.0)
            .map_err(|e| format!("왼쪽 차동 추력 실패: {}", e))?;
        let mut right_sum_l = 0.0;
        let mut left_sum_l = 0.0;
        for i in 0..THRUSTER_COUNT {
            if let (Some(t), Some(x)) = (left_cmd.throttles_pct.get(i), arms.get(i)) {
                if *x > 0.0 {
                    right_sum_l += *t;
                } else {
                    left_sum_l += *t;
                }
            }
        }
        assert!(left_sum_l > right_sum_l);
        assert!(left_cmd.net_pitch_torque < 0.0);

        // 기본 추력이 0%면 큰 기울기(15도)가 있어도 추력기가 절대 오점화되지 않음
        let zero_cmd = ring
            .compute_differential_throttling(0.0, 15.0, 5.0)
            .map_err(|e| format!("0% 정지 명령 실패: {}", e))?;
        for pct in &zero_cmd.throttles_pct {
            assert_eq!(*pct, 0.0);
        }
        assert_eq!(zero_cmd.net_pitch_torque, 0.0);
        Ok(())
    }

    /// [테스트 5] 3번 추력기 고장 시 7기 엔진 아웃 보상 + 3기 고장 시 비상안전모드
    #[test]
    fn test_engine_out_thruster_3_compensation() -> Result<(), String> {
        let mut ring = ThrusterRingController::new();
        ring.inject_failure(3)
            .map_err(|e| format!("3번 고장 주입 실패: {}", e))?;
        assert_eq!(ring.healthy_count(), 7);

        let cmd = ring
            .compute_differential_throttling(40.0, 8.0, 2.0)
            .map_err(|e| format!("엔진 아웃 보상 실패: {}", e))?;
        assert!(cmd.engine_out_active);
        assert_eq!(cmd.healthy_count, 7);
        assert_eq!(cmd.throttles_pct.get(2), Some(&0.0));
        for pct in &cmd.throttles_pct {
            assert!(*pct >= 0.0 && *pct <= 100.0);
        }
        assert!((cmd.average_thrust_pct - 40.0).abs() < 2.0);
        assert!(cmd.net_pitch_torque > 20.0);
        assert!(cmd.net_y_torque.abs() < 1.0);

        // 추가 2기(총 3기) 고장 -> 정상 5기 < 최소 6기 -> InsufficientThrusters 오류
        ring.inject_failure(4)
            .map_err(|e| format!("4번 고장 주입 실패: {}", e))?;
        ring.inject_failure(5)
            .map_err(|e| format!("5번 고장 주입 실패: {}", e))?;
        assert!(matches!(
            ring.compute_differential_throttling(40.0, 0.0, 0.0),
            Err(ThrusterError::InsufficientThrusters {
                healthy_count: 5,
                minimum_required: 6
            })
        ));
        Ok(())
    }

    /// [테스트 6] 열차폐막 온도 안전 한계(1,200 섭씨) 초과 시 밸브 100% 및 비상정지
    #[test]
    fn test_thermal_shield_overheat_emergency_abort() {
        let mut fc = StokeFlightComputer::new();
        assert!(fc.state_machine.transition(FlightState::OrbitalFlight).is_ok());
        assert!(fc
            .state_machine
            .transition(FlightState::AtmosphericReentry)
            .is_ok());

        let result = fc.step_control(15_000.0, 600.0, 1_250.0, 0.0, 0.0, 30.0);
        assert!(result.is_err());
        assert_eq!(fc.state_machine.current(), FlightState::EmergencySafeMode);
        assert!((fc.thermal_shield.valve_open_pct() - 100.0).abs() < 1e-6);
        assert!(fc.last_abort_reason().is_some());
    }

    /// [테스트 7] 절대영도 미만 거부 + 부분 냉각제 비례 축소 + 고갈 오류
    #[test]
    fn test_thermal_shield_sub_absolute_zero_and_partial_coolant() -> Result<(), String> {
        let mut shield = ThermalShieldController::new();

        assert!(matches!(
            shield.update(-300.0, false),
            Err(ThermalError::InvalidTemperature(_))
        ));

        // 1,000 섭씨 최대 개방 시 요구량 3.8%, 남은 양 1.9%(50%) -> 냉각력도 260의 절반(130)
        shield.set_coolant_remaining_pct(1.9);
        let partial = shield
            .update(1_000.0, true)
            .map_err(|e| format!("부분 냉각 계산 실패: {}", e))?;
        assert!((partial.valve_open_pct - 100.0).abs() < 1e-6);
        assert!((partial.cooling_power_c - 130.0).abs() < 1e-6);
        assert_eq!(partial.coolant_remaining_pct, 0.0);

        // 냉각제 0% 고갈 상태에서 냉각 요구 -> CoolantDepleted 오류
        assert!(matches!(
            shield.update(1_000.0, true),
            Err(ThermalError::CoolantDepleted)
        ));
        Ok(())
    }

    /// [테스트 8] 비상안전모드 진입 후 정상 값으로 재호출해도 영구 차단 래치 유지
    #[test]
    fn test_emergency_safe_mode_latches_cutoff_forever() {
        let mut fc = StokeFlightComputer::new();
        assert!(fc.state_machine.transition(FlightState::OrbitalFlight).is_ok());
        assert!(fc
            .state_machine
            .transition(FlightState::AtmosphericReentry)
            .is_ok());

        // 과열 비상정지 유발
        assert!(fc.step_control(15_000.0, 600.0, 1_250.0, 0.0, 0.0, 40.0).is_err());
        assert_eq!(fc.state_machine.current(), FlightState::EmergencySafeMode);
        assert!(fc.thruster_ring.is_cutoff_latched());
        for pct in &fc.last_thruster_cmd().throttles_pct {
            assert_eq!(*pct, 0.0);
        }

        // 정상 온도와 정상 자세로 재호출해도 래치 때문에 계속 Err 반환!
        assert!(fc.step_control(14_000.0, 500.0, 500.0, 0.0, 0.0, 40.0).is_err());
        assert_eq!(fc.state_machine.current(), FlightState::EmergencySafeMode);
        assert!(matches!(
            fc.thruster_ring.compute_differential_throttling(40.0, 0.0, 0.0),
            Err(ThrusterError::SafeCutoffLatched)
        ));
    }

    /// [테스트 9] 발사대기/착륙완료 단계에서는 높은 기본 출력 요청도 0% 강제
    #[test]
    fn test_pad_idle_and_landed_never_fire_thrusters() -> Result<(), String> {
        let mut fc = StokeFlightComputer::new();
        let pad_tel = fc
            .step_control(0.0, 0.0, 25.0, 3.0, 1.0, 80.0)
            .map_err(|e| format!("발사대기 텔레메트리 실패: {}", e))?;
        for pct in &pad_tel.thrusters.throttles_pct {
            assert_eq!(*pct, 0.0);
        }

        assert!(fc.state_machine.transition(FlightState::OrbitalFlight).is_ok());
        assert!(fc
            .state_machine
            .transition(FlightState::AtmosphericReentry)
            .is_ok());
        assert!(fc.state_machine.transition(FlightState::LandingBurn).is_ok());
        assert!(fc.state_machine.transition(FlightState::Landed).is_ok());

        let landed_tel = fc
            .step_control(0.0, 0.0, 120.0, 2.0, 0.5, 80.0)
            .map_err(|e| format!("착륙완료 텔레메트리 실패: {}", e))?;
        for pct in &landed_tel.thrusters.throttles_pct {
            assert_eq!(*pct, 0.0);
        }
        Ok(())
    }

    /// [테스트 10] 하드코딩/상한 치트 제거된 실제 물리 모델로 20단계 재진입~수직 착륙 완주
    #[test]
    fn test_full_20_step_reentry_to_landing_mission() {
        let summary = run_reentry_landing_simulation(false);
        assert_eq!(summary.final_state, FlightState::Landed);
        assert_eq!(summary.steps_completed, 20);
        assert!(summary.step5_failover_logged);
        assert_eq!(summary.temp_failover_count, 1);
        assert!(summary.step10_engine_out_active);
        assert_eq!(summary.healthy_thrusters_final, 7);
        assert!((summary.step14_valve_open_pct - 100.0).abs() < 1e-6);
        assert!(summary.step14_temp_c >= 1_050.0 && summary.step14_temp_c <= SAFE_TEMP_LIMIT_C);
        assert!(summary.max_shield_temp_c <= SAFE_TEMP_LIMIT_C);
        assert!(summary.landing_tilt_deg.abs() <= 1.0);
        assert!(summary.coolant_remaining_pct > 40.0);
        assert!(summary.abort_reason.is_none());
    }

    /// [테스트 11] 대각선 돌풍(앞뒤+좌우) 2축 차동 추력 복원 및 엔진 아웃 이웃 강조 검증
    #[test]
    fn test_2axis_diagonal_gust_differential_throttling() -> Result<(), String> {
        let mut ring = ThrusterRingController::new();
        ring.inject_failure(3)
            .map_err(|e| format!("3번 추력기 고장 주입 실패: {}", e))?;

        let cmd = ring
            .compute_differential_throttling_2axis(45.0, -10.0, -2.0, 12.0, 3.0)
            .map_err(|e| format!("2축 차동 추력 계산 실패: {}", e))?;
        assert!(cmd.engine_out_active);
        assert!(cmd.net_pitch_torque > 20.0);
        assert!(cmd.net_y_torque < -20.0);
        assert_eq!(cmd.throttles_pct.get(2), Some(&0.0));
        assert!(cmd.compensating.iter().any(|c| *c));
        Ok(())
    }

    /// [테스트 12] 냉각제 누설 후 잔량 30% 미만 진입 시 절약 방어 모드 활성화 검증
    #[test]
    fn test_coolant_leak_triggers_conservation_mode() -> Result<(), String> {
        let mut shield = ThermalShieldController::new();
        shield.inject_coolant_leak(3.0);
        shield.set_coolant_remaining_pct(29.0);

        let out = shield
            .update(980.0, true)
            .map_err(|e| format!("절약 모드 계산 실패: {}", e))?;
        assert!(out.conservation_active);
        assert_eq!(out.mode, thermal_shield::ThermalMode::ConservationMode);
        assert!(out.valve_open_pct < 100.0 && out.valve_open_pct > 30.0);
        assert!(out.leak_loss_pct > 0.0);
        Ok(())
    }

    /// [테스트 13] 실제 2축 물리 시뮬레이션 + 경량 몬테카를로(50회) 정상 동작 확인
    #[test]
    fn test_physics_showcase_and_stress_sanity() {
        let (summary, steps) =
            physics_sim::run_physics_mission(&physics_sim::MissionConfig::showcase_nominal(), false);
        assert!(!steps.is_empty());
        assert!(summary.temp_failover_count >= 1);
        assert!(summary.roll_failover_count >= 1);
        assert!(summary.max_shield_temp_c <= SAFE_TEMP_LIMIT_C);
        assert_eq!(summary.final_state, FlightState::Landed);
        assert!(summary.conservation_triggered);

        let stress = physics_sim::run_monte_carlo_stress_test(50, false);
        assert_eq!(stress.total_runs, 50);
        assert_eq!(stress.landed_count + stress.emergency_safe_mode_count, 50);
        assert!(stress.crash_count <= stress.emergency_safe_mode_count);
    }
}
