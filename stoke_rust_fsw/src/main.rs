//! ============================================================================
//! main.rs — 스토크 스페이스 스타일 2단 재사용 로켓 Rust 비행 소프트웨어 실행기 & 테스트
//! ============================================================================
//!
//! 고도 50,000미터 대기권 재진입부터 지면 수직 착륙까지 20단계 시뮬레이션을 수행합니다.
//! 모든 센서 읽기, 추력기 계산, 열차폐막 제어, 상태 전환은 `.unwrap()` / `.expect()` 없이
//! 오직 `Result`와 `match`로만 안전하게 처리합니다.

mod sensors;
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
    pub tilt_deg: f64,
    pub tilt_channel: SensorChannel,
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
    pub step14_valve_open_pct: f64,
}

/// 스토크 스페이스 스타일 2단 재사용 로켓 통합 비행 컴퓨터
pub struct StokeFlightComputer {
    pub state_machine: FlightStateMachine,
    pub sensors: SensorSuite,
    pub thruster_ring: ThrusterRingController,
    pub thermal_shield: ThermalShieldController,
}

impl Default for StokeFlightComputer {
    fn default() -> Self {
        Self::new()
    }
}

impl StokeFlightComputer {
    pub fn new() -> Self {
        Self {
            state_machine: FlightStateMachine::new(),
            sensors: SensorSuite::new(),
            thruster_ring: ThrusterRingController::new(),
            thermal_shield: ThermalShieldController::new(),
        }
    }

    /// 위험 상황 발생 시 즉시 비상안전모드로 전환하고 모든 추력기를 0%로 차단합니다.
    fn trigger_emergency(&mut self, reason: String) -> String {
        let _ = self.state_machine.enter_emergency_safe_mode();
        let _ = self.thruster_ring.shutdown_all();
        reason
    }

    /// 비행 제어 1단계 실행:
    ///   1) 이중화 온도·기울기 센서 읽기 & 자동 페일오버
    ///   2) 능동 냉각 열차폐막 밸브 계산 & 과열 감시
    ///   3) 8기 원형 추력기 차동 추력 및 엔진 아웃 보상 계산
    pub fn step_control(
        &mut self,
        altitude_m: f64,
        velocity_mps: f64,
        true_temp_c: f64,
        true_tilt_deg: f64,
        true_tilt_rate_deg_s: f64,
        base_throttle_pct: f64,
    ) -> Result<StepTelemetry, String> {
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

        // 2단계: 이중화 기울기 센서 검증 및 읽기
        let tilt_reading = match self.sensors.tilt.read(true_tilt_deg) {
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
        let is_reentry = self.state_machine.current() == FlightState::AtmosphericReentry;
        let thermal = match self.thermal_shield.update(temp_reading.value, is_reentry) {
            Ok(output) => output,
            Err(err) => {
                return Err(self.trigger_emergency(format!("비상안전모드 진입: {}", err)));
            }
        };

        // 4단계: 8기 원형 추력기 차동 추력 및 엔진 아웃 보상 계산
        let thrusters = match self.thruster_ring.compute_differential_throttling(
            base_throttle_pct,
            tilt_reading.value,
            true_tilt_rate_deg_s,
        ) {
            Ok(cmd) => cmd,
            Err(err) => {
                return Err(self.trigger_emergency(format!("비상안전모드 진입: {}", err)));
            }
        };

        Ok(StepTelemetry {
            state: self.state_machine.current(),
            altitude_m,
            velocity_mps,
            shield_temp_c: temp_reading.value,
            temp_channel: temp_reading.active_channel,
            tilt_deg: tilt_reading.value,
            tilt_channel: tilt_reading.active_channel,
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
            step14_valve_open_pct: 0.0,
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
    // 각 단계 공기 마찰 가열량 (섭씨 환산) — 14단계에서 최고 발열 구간 형성
    const AERO_HEAT_C: [f64; 20] = [
        120.0, 145.0, 165.0, 185.0, 210.0,
        225.0, 240.0, 255.0, 270.0, 285.0,
        295.0, 310.0, 325.0, 365.0,  80.0,
         20.0,  10.0,   0.0,   0.0,   0.0,
    ];

    let mut true_temp_c = 280.0;
    let mut prev_cooling_power_c = 0.0;
    let mut true_tilt_deg = 0.5;
    let mut true_tilt_rate_deg_s = 0.0;

    let mut max_shield_temp_c = 0.0;
    let mut max_valve_open_pct = 0.0;
    let mut steps_completed = 0;
    let mut abort_reason: Option<String> = None;
    let mut step5_failover_logged = false;
    let mut step10_engine_out_active = false;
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
                    let msg = format!("비상안전모드 진입: {}", err);
                    let _ = fc.state_machine.enter_emergency_safe_mode();
                    abort_reason = Some(msg);
                    break;
                }
            }
        }

        // 이전 단계 능동 냉각 효과를 반영해 이번 단계 실제 열차폐막 온도 계산
        let natural_cool = if step >= 15 { 130.0 } else { 20.0 };
        true_temp_c = (true_temp_c + aero_heat_c - prev_cooling_power_c - natural_cool)
            .clamp(120.0, 1_160.0);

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
                    abort_reason = Some(err.to_string());
                    break;
                }
            }
        }

        // [돌발 상황 3 — 14단계] 재진입 최고 발열 구간 연출 (능동 냉각 밸브 100% 개방 확인)
        if step == 14 {
            true_temp_c = 1_110.0;
            if verbose {
                println!("\n🔥 [14단계 최고 발열 구간] 대기 마찰열 급증! 금속 열차폐막 능동 냉각 밸브 최대 방어 가동!");
            }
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

        // 20단계: 지면 터치다운 직전 완전 수직·정지 후 [착륙완료] 전환
        if step == 20 {
            true_tilt_deg = 0.0;
            true_tilt_rate_deg_s = 0.0;
            match fc.state_machine.transition(FlightState::Landed) {
                Ok(_) => {}
                Err(err) => {
                    abort_reason = Some(err.to_string());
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

                // 자세 동역학 업데이트: 복원 회전력(net_pitch_torque)이 양수일 때 오른쪽 기울기를 0도로 되돌림
                if step < 19 {
                    let restoring_accel = -tel.thrusters.net_pitch_torque * 0.085;
                    let damping = -true_tilt_rate_deg_s * 0.72;
                    true_tilt_rate_deg_s += restoring_accel + damping;
                    true_tilt_deg = (true_tilt_deg + true_tilt_rate_deg_s * 0.85).clamp(-35.0, 35.0);
                    if true_tilt_deg.abs() < 0.35 && true_tilt_rate_deg_s.abs() < 0.35 {
                        true_tilt_deg *= 0.4;
                        true_tilt_rate_deg_s *= 0.4;
                    }
                } else {
                    true_tilt_deg = 0.0;
                    true_tilt_rate_deg_s = 0.0;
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
        step14_valve_open_pct,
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
        println!("==========================================================================");
    }

    summary
}

fn main() {
    let summary = run_reentry_landing_simulation(true);
    if summary.final_state != FlightState::Landed {
        std::process::exit(1);
    }
}

// ============================================================================
// 자동 단위 테스트 6종 (테스트 코드에서도 .unwrap() / .expect() 없이 작성)
// ============================================================================
#[cfg(test)]
mod tests {
    use super::*;

    /// [테스트 1] 잘못된 상태 전환 차단 검증
    #[test]
    fn test_invalid_state_transition_blocked() {
        let mut sm = FlightStateMachine::new();
        assert_eq!(sm.current(), FlightState::PadIdle);

        // 발사대기에서 대기권재진입이나 착륙완료로 바로 건너뛰면 Err로 차단
        assert!(sm.transition(FlightState::AtmosphericReentry).is_err());
        assert!(sm.transition(FlightState::Landed).is_err());
        assert_eq!(sm.current(), FlightState::PadIdle);

        // 정상 진입: 발사대기 -> 궤도비행
        assert!(sm.transition(FlightState::OrbitalFlight).is_ok());
        // 궤도비행 중 갑자기 착륙완료로 점프 시도 -> 차단!
        assert!(sm.transition(FlightState::Landed).is_err());
        assert_eq!(sm.current(), FlightState::OrbitalFlight);

        // 정상 완주 후에는 어떤 전환도 불가
        assert!(sm.transition(FlightState::AtmosphericReentry).is_ok());
        assert!(sm.transition(FlightState::LandingBurn).is_ok());
        assert!(sm.transition(FlightState::Landed).is_ok());
        assert!(sm.transition(FlightState::OrbitalFlight).is_err());
        assert!(sm.transition(FlightState::EmergencySafeMode).is_err());
    }

    /// [테스트 2] 주 센서 이상 값/단선 시 예비 센서 자동 전환 + 둘 다 고장 시 비상안전모드
    #[test]
    fn test_dual_sensor_auto_failover_and_dual_failure() {
        let mut fc = StokeFlightComputer::new();
        assert!(fc.state_machine.transition(FlightState::OrbitalFlight).is_ok());
        assert!(fc
            .state_machine
            .transition(FlightState::AtmosphericReentry)
            .is_ok());

        // 주 온도 센서가 물리 불가능 값(9,999 섭씨) 출력 -> 예비 센서로 무중단 자동 전환
        fc.sensors
            .temperature
            .inject_primary_fault(FaultInjection::CorruptedValue(9_999.0));
        match fc.step_control(30_000.0, 1_000.0, 750.0, 0.0, 0.0, 30.0) {
            Ok(tel) => {
                assert_eq!(tel.temp_channel, SensorChannel::Backup);
                assert!((tel.shield_temp_c - 750.0).abs() < 1e-6);
                assert!(tel.notices.iter().any(|n| n.contains("자동 전환")));
                assert_eq!(fc.sensors.temperature.failover_count(), 1);
            }
            Err(e) => assert!(false, "단일 주 센서 고장은 복구되어야 합니다: {}", e),
        }

        // 예비 온도 센서까지 단선 -> 즉시 [비상안전모드] 진입!
        fc.sensors
            .temperature
            .inject_backup_fault(FaultInjection::HardwareDisconnect);
        let result = fc.step_control(28_000.0, 900.0, 760.0, 0.0, 0.0, 30.0);
        assert!(result.is_err());
        assert_eq!(fc.state_machine.current(), FlightState::EmergencySafeMode);
    }

    /// [테스트 3] 8기 추력기 차동 추력 방향 검증 (오른쪽 기울기 vs 왼쪽 기울기)
    #[test]
    fn test_differential_throttling_direction() {
        let ring = ThrusterRingController::new();
        let arms = ring.arm_x();

        // 오른쪽(+10도)으로 기울어지면 오른쪽(+X) 추력기 출력 > 왼쪽(-X) 추력기 출력
        match ring.compute_differential_throttling(50.0, 10.0, 0.0) {
            Ok(cmd) => {
                let mut right_sum = 0.0;
                let mut left_sum = 0.0;
                for i in 0..THRUSTER_COUNT {
                    if let (Some(t), Some(x)) = (cmd.throttles_pct.get(i), arms.get(i)) {
                        if *x > 0.0 {
                            right_sum += *t;
                        } else {
                            left_sum += *t;
                        }
                    }
                }
                assert!(right_sum > left_sum);
                assert!(cmd.net_pitch_torque > 0.0);
            }
            Err(e) => assert!(false, "차동 추력 계산 실패: {}", e),
        }

        // 반대로 왼쪽(-10도)으로 기울어지면 왼쪽(-X) 추력기 출력 > 오른쪽(+X) 추력기 출력
        match ring.compute_differential_throttling(50.0, -10.0, 0.0) {
            Ok(cmd) => {
                let mut right_sum = 0.0;
                let mut left_sum = 0.0;
                for i in 0..THRUSTER_COUNT {
                    if let (Some(t), Some(x)) = (cmd.throttles_pct.get(i), arms.get(i)) {
                        if *x > 0.0 {
                            right_sum += *t;
                        } else {
                            left_sum += *t;
                        }
                    }
                }
                assert!(left_sum > right_sum);
                assert!(cmd.net_pitch_torque < 0.0);
            }
            Err(e) => assert!(false, "차동 추력 계산 실패: {}", e),
        }
    }

    /// [테스트 4] 3번 추력기 고장 시 나머지 7기 엔진 아웃 보상 검증
    #[test]
    fn test_engine_out_thruster_3_compensation() {
        let mut ring = ThrusterRingController::new();
        assert!(ring.inject_failure(3).is_ok());
        assert_eq!(ring.healthy_count(), 7);

        match ring.compute_differential_throttling(40.0, 8.0, 2.0) {
            Ok(cmd) => {
                assert!(cmd.engine_out_active);
                assert_eq!(cmd.healthy_count, 7);
                // 고장 난 3번(인덱스 2)은 반드시 0%
                assert_eq!(cmd.throttles_pct.get(2), Some(&0.0));
                // 모든 출력이 0%~100% 범위 안에 있어야 하며, 평균 추력은 40% 근처로 유지
                for pct in &cmd.throttles_pct {
                    assert!(*pct >= 0.0 && *pct <= 100.0);
                }
                assert!((cmd.average_thrust_pct - 40.0).abs() < 2.0);
                // 오른쪽 기울기를 바로잡는 양(+)의 복원 회전력과 직교 축 균형(≈0) 유지
                assert!(cmd.net_pitch_torque > 20.0);
                assert!(cmd.net_y_torque.abs() < 1.0);
            }
            Err(e) => assert!(false, "엔진 아웃 보상 실패: {}", e),
        }
    }

    /// [테스트 5] 열차폐막 온도 안전 한계(섭씨 1,200도) 초과 시 비상정지 검증
    #[test]
    fn test_thermal_shield_overheat_emergency_abort() {
        let mut fc = StokeFlightComputer::new();
        assert!(fc.state_machine.transition(FlightState::OrbitalFlight).is_ok());
        assert!(fc
            .state_machine
            .transition(FlightState::AtmosphericReentry)
            .is_ok());

        // 안전 한계 1,200 섭씨를 넘는 1,250 섭씨 -> Err 반환 및 비상안전모드 전환!
        let result = fc.step_control(15_000.0, 600.0, 1_250.0, 0.0, 0.0, 30.0);
        assert!(result.is_err());
        assert_eq!(fc.state_machine.current(), FlightState::EmergencySafeMode);
    }

    /// [테스트 6] 전체 20단계 대기권 재진입 ~ 수직 착륙 시뮬레이션 완주 검증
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
        assert!(summary.max_shield_temp_c <= SAFE_TEMP_LIMIT_C);
        assert!(summary.coolant_remaining_pct > 40.0);
        assert!(summary.abort_reason.is_none());
    }
}
