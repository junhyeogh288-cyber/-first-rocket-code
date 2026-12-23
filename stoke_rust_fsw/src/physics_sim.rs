//! ============================================================================
//! physics_sim.rs — 2축(피치·롤) 실제 물리 연동 재진입·착륙 엔진 & 1,000회 스트레스 테스트
//! ============================================================================
//!
//! 고정된 고도/속도 숫자표 대신, 매 단계 다음의 실제 물리 법칙을 적분합니다:
//!   • 지수 대기 밀도 모델 & 공기저항 감속
//!   • 8기 추력기 합산 추력 + 연료 소모(가벼워질수록 가속도 증가)
//!   • 앞뒤(피치)·좌우(롤) 2축 대각선 돌풍 및 8기 차동 추력 복원 토크
//!   • 공기 마찰 가열 + 복사 냉각 + 능동 냉각(누설 시 잔량 30% 미만 절약 모드)
//!
//! 또한 결정론적 XorShift64 난수 생성기를 이용해 외부 라이브러리 없이
//! 1,000회 무작위 고장 조합 스트레스 테스트(몬테카를로 검증)를 수행합니다.

use std::collections::BTreeMap;

use crate::sensors::FaultInjection;
use crate::state::FlightState;
use crate::thermal_shield::SAFE_TEMP_LIMIT_C;
use crate::thruster_ring::THRUSTER_COUNT;
use crate::StokeFlightComputer;

/// 단일 시뮬레이션 회차의 고장 및 외란 설정
#[derive(Debug, Clone)]
pub struct MissionConfig {
    pub temp_fault_step: Option<usize>,
    pub temp_fault: FaultInjection,
    pub roll_fault_step: Option<usize>,
    pub roll_fault: FaultInjection,
    pub pitch_fault_step: Option<usize>,
    pub pitch_fault: FaultInjection,
    pub temp_backup_fault_step: Option<usize>,
    pub temp_backup_fault: FaultInjection,
    pub gust_step: Option<usize>,
    pub gust_pitch_deg: f64,
    pub gust_roll_deg: f64,
    pub gust_pitch_rate: f64,
    pub gust_roll_rate: f64,
    /// `(발생 단계, 추력기 번호 1..=8)` 목록
    pub thruster_failures: Vec<(usize, usize)>,
    pub coolant_leak_step: Option<usize>,
    pub coolant_leak_rate_pct: f64,
    pub initial_coolant_pct: f64,
    pub initial_fuel_pct: f64,
}

impl MissionConfig {
    /// 기본 시연용(showcase) 2축 재진입~착륙 시나리오:
    ///   • 5단계: 주 온도 센서 오류(9,999 섭씨) → 예비 온도 센서 전환
    ///   • 7단계: 주 좌우 기울기 센서 단선 → 예비 기울기 센서 전환
    ///   • 8단계: 냉각제 배관 누설 시작 → 잔량 30% 미만 시 절약 방어 모드 가동
    ///   • 10단계: 대각선 돌풍(앞뒤 -9.5도, 좌우 +11.5도) + 3번 추력기 고장 → 7기 보상 복구
    pub fn showcase_nominal() -> Self {
        Self {
            temp_fault_step: Some(5),
            temp_fault: FaultInjection::CorruptedValue(9_999.0),
            roll_fault_step: Some(7),
            roll_fault: FaultInjection::HardwareDisconnect,
            pitch_fault_step: None,
            pitch_fault: FaultInjection::None,
            temp_backup_fault_step: None,
            temp_backup_fault: FaultInjection::None,
            gust_step: Some(10),
            gust_pitch_deg: -9.5,
            gust_roll_deg: 11.5,
            gust_pitch_rate: -3.0,
            gust_roll_rate: 3.8,
            thruster_failures: vec![(10, 3)],
            coolant_leak_step: Some(8),
            coolant_leak_rate_pct: 3.1,
            initial_coolant_pct: 100.0,
            initial_fuel_pct: 100.0,
        }
    }
}

/// 웹 대시보드 리플레이용 단일 단계 스냅샷
#[derive(Debug, Clone)]
pub struct ReplayStep {
    pub step: usize,
    pub time_sec: f64,
    pub state: String,
    pub altitude_m: f64,
    pub velocity_mps: f64,
    pub fuel_pct: f64,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub shield_temp_c: f64,
    pub valve_open_pct: f64,
    pub coolant_remaining_pct: f64,
    pub conservation_active: bool,
    pub temp_channel: String,
    pub roll_channel: String,
    pub pitch_channel: String,
    pub throttles_pct: [f64; THRUSTER_COUNT],
    pub failed_mask: [bool; THRUSTER_COUNT],
    pub compensating_mask: [bool; THRUSTER_COUNT],
    pub average_thrust_pct: f64,
    pub events: Vec<String>,
}

/// 물리 시뮬레이션 1회 결과 요약
#[derive(Debug, Clone)]
pub struct PhysicsMissionSummary {
    pub final_state: FlightState,
    pub crashed: bool,
    pub steps_completed: usize,
    pub total_time_sec: f64,
    pub max_shield_temp_c: f64,
    pub max_valve_open_pct: f64,
    pub max_tilt_deg: f64,
    pub temp_failover_count: u32,
    pub roll_failover_count: u32,
    pub pitch_failover_count: u32,
    pub conservation_triggered: bool,
    pub coolant_remaining_pct: f64,
    pub fuel_remaining_pct: f64,
    pub healthy_thrusters_final: usize,
    pub failed_thrusters: Vec<usize>,
    pub landing_speed_mps: f64,
    pub landing_pitch_deg: f64,
    pub landing_roll_deg: f64,
    pub abort_reason: Option<String>,
}

/// 1,000회 몬테카를로 스트레스 테스트 종합 리포트
#[derive(Debug, Clone)]
pub struct StressTestSummary {
    pub total_runs: usize,
    pub landed_count: usize,
    pub success_rate_pct: f64,
    pub emergency_safe_mode_count: usize,
    pub crash_count: usize,
    pub zero_fail_runs: usize,
    pub zero_fail_rate_pct: f64,
    pub one_fail_runs: usize,
    pub one_fail_rate_pct: f64,
    pub two_fail_runs: usize,
    pub two_fail_rate_pct: f64,
    pub adjacent_two_fail_runs: usize,
    pub adjacent_two_fail_rate_pct: f64,
    pub worst_failure_combo: String,
    pub worst_combo_failures: usize,
    pub worst_combo_total: usize,
}

/// 외부 크레이트 없는 경량 결정론적 난수 생성기 (XorShift64)
struct SimpleRng {
    state: u64,
}

impl SimpleRng {
    fn new(seed: u64) -> Self {
        Self {
            state: if seed == 0 { 0x9E37_79B9_7F4A_7C15 } else { seed },
        }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    fn next_usize(&mut self, max_exclusive: usize) -> usize {
        if max_exclusive == 0 {
            return 0;
        }
        (self.next_u64() as usize) % max_exclusive
    }

    fn next_f64(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64) / ((1u64 << 53) as f64)
    }

    fn range_f64(&mut self, min: f64, max: f64) -> f64 {
        min + (max - min) * self.next_f64()
    }
}

/// 두 추력기 번호(1..=8)가 원형 링 위에서 바로 맞닿아 있는지 검사
fn are_thrusters_adjacent(a: usize, b: usize) -> bool {
    if a == b || !(1..=THRUSTER_COUNT).contains(&a) || !(1..=THRUSTER_COUNT).contains(&b) {
        return false;
    }
    let diff = a.abs_diff(b);
    diff == 1 || diff == (THRUSTER_COUNT - 1)
}

/// 실제 2축 물리 연동 재진입~수직 착륙 시뮬레이션을 1회 실행합니다.
pub fn run_physics_mission(
    cfg: &MissionConfig,
    verbose: bool,
) -> (PhysicsMissionSummary, Vec<ReplayStep>) {
    let mut fc = StokeFlightComputer::new();
    fc.thermal_shield
        .set_coolant_remaining_pct(cfg.initial_coolant_pct);

    let mut replay: Vec<ReplayStep> = Vec::with_capacity(48);

    // [발사대기] -> [궤도비행] -> [대기권재진입]
    let init_ok = match fc.state_machine.transition(FlightState::OrbitalFlight) {
        Ok(_) => fc
            .state_machine
            .transition(FlightState::AtmosphericReentry)
            .is_ok(),
        Err(_) => false,
    };

    if !init_ok {
        return (
            PhysicsMissionSummary {
                final_state: fc.state_machine.current(),
                crashed: false,
                steps_completed: 0,
                total_time_sec: 0.0,
                max_shield_temp_c: 0.0,
                max_valve_open_pct: 0.0,
                max_tilt_deg: 0.0,
                temp_failover_count: 0,
                roll_failover_count: 0,
                pitch_failover_count: 0,
                conservation_triggered: false,
                coolant_remaining_pct: fc.thermal_shield.coolant_remaining_pct(),
                fuel_remaining_pct: cfg.initial_fuel_pct,
                healthy_thrusters_final: fc.thruster_ring.healthy_count(),
                failed_thrusters: Vec::new(),
                landing_speed_mps: 0.0,
                landing_pitch_deg: 0.0,
                landing_roll_deg: 0.0,
                abort_reason: Some("초기 비행 단계 전환 실패".to_string()),
            },
            replay,
        );
    }

    if verbose {
        println!("=============================================================================");
        println!("  스토크 스페이스 스타일 2축 실제 물리 연동 재진입·착륙 시뮬레이터 (Rust)");
        println!("  • 앞뒤(피치)·좌우(롤) 2축 자세 제어 + 중력/공기저항/연료 실시간 적분");
        println!("  • 이중화 센서(온도·롤·피치) + 냉각제 누설 절약 모드 + 8기 차동 추력");
        println!("=============================================================================\n");
    }

    let dt_step = 2.0_f64;
    let substeps = 4usize;
    let sub_dt = dt_step / (substeps as f64);
    let max_steps = 75usize;

    let mut altitude_m = 50_000.0_f64;
    let mut velocity_mps = 1_650.0_f64; // 하강 속도 (양수 = 아래 방향)
    let mut fuel_pct = cfg.initial_fuel_pct.clamp(0.0, 100.0);
    let mut shield_temp_c = 290.0_f64;
    let mut prev_cooling_power_c = 0.0_f64;
    let mut pitch_deg = 0.4_f64;
    let mut roll_deg = 0.5_f64;
    let mut pitch_rate = 0.0_f64;
    let mut roll_rate = 0.0_f64;

    let mut max_shield_temp_c = shield_temp_c;
    let mut max_valve_open_pct = 0.0_f64;
    let mut max_tilt_deg = pitch_deg.hypot(roll_deg);
    let mut conservation_triggered = false;
    let mut crashed = false;
    let mut steps_completed = 0usize;
    let mut abort_reason: Option<String> = None;

    for step in 1..=max_steps {
        let time_sec = (step as f64) * dt_step;
        let mut events: Vec<String> = Vec::new();

        // 1) 설정된 단계별 돌발 고장 주입
        if cfg.temp_fault_step == Some(step) {
            fc.sensors.temperature.inject_primary_fault(cfg.temp_fault);
            events.push("주 온도 센서 이상 고장 발생!".to_string());
        }
        if cfg.temp_backup_fault_step == Some(step) {
            fc.sensors
                .temperature
                .inject_backup_fault(cfg.temp_backup_fault);
            events.push("예비 온도 센서까지 동시 고장 발생!".to_string());
        }
        if cfg.roll_fault_step == Some(step) {
            fc.sensors.tilt.inject_primary_fault(cfg.roll_fault);
            events.push("주 좌우 기울기(롤) 센서 단선 발생!".to_string());
        }
        if cfg.pitch_fault_step == Some(step) {
            fc.sensors.pitch_tilt.inject_primary_fault(cfg.pitch_fault);
            events.push("주 앞뒤 기울기(피치) 센서 이상 발생!".to_string());
        }
        if cfg.coolant_leak_step == Some(step) && cfg.coolant_leak_rate_pct > 0.0 {
            fc.thermal_shield
                .inject_coolant_leak(cfg.coolant_leak_rate_pct);
            events.push(format!(
                "냉각제 배관 누설 시작 (단계당 {:.1}% 손실 — 30% 미만 시 절약 모드)",
                cfg.coolant_leak_rate_pct
            ));
        }
        if cfg.gust_step == Some(step) {
            pitch_deg += cfg.gust_pitch_deg;
            roll_deg += cfg.gust_roll_deg;
            pitch_rate += cfg.gust_pitch_rate;
            roll_rate += cfg.gust_roll_rate;
            events.push(format!(
                "대각선 돌풍 강타! (앞뒤 {:+.1}도, 좌우 {:+.1}도 충격)",
                cfg.gust_pitch_deg, cfg.gust_roll_deg
            ));
        }
        for &(fail_step, thruster_num) in &cfg.thruster_failures {
            if fail_step == step && fc.thruster_ring.inject_failure(thruster_num).is_ok() {
                events.push(format!(
                    "{}번 추력기 고장 격리! 나머지 {}기 엔진 아웃 보상 가동",
                    thruster_num,
                    fc.thruster_ring.healthy_count()
                ));
            }
        }

        // 2) 대기 밀도·공기저항·열수지 실시간 계산
        let rho = 1.225_f64 * (-altitude_m / 8_500.0).exp();
        let drag_accel = (0.00032_f64 * rho * velocity_mps * velocity_mps).min(85.0);
        let aero_heat_c = 0.00192_f64 * rho.sqrt() * velocity_mps.max(0.0).powf(1.85);
        let temp_k = (shield_temp_c + 273.15).max(200.0);
        let rad_cool_c =
            1.8e-11_f64 * temp_k.powi(4) + if altitude_m < 8_000.0 { 42.0 } else { 8.0 };

        if step > 1 {
            shield_temp_c =
                (shield_temp_c + aero_heat_c - prev_cooling_power_c - rad_cool_c).max(120.0);
        }

        // 3) 동적 착륙연소 전환 판정 (고정 단계가 아니라 실제 고도·속도 기반)
        if fc.state_machine.current() == FlightState::AtmosphericReentry {
            let stop_dist = (velocity_mps * velocity_mps) / 26.0 + 350.0;
            if (altitude_m <= 3_500.0 || (velocity_mps < 360.0 && altitude_m <= stop_dist))
                && fc
                    .state_machine
                    .transition(FlightState::LandingBurn)
                    .is_ok()
            {
                events.push(format!(
                    "고도 {:.0} 미터 · 속도 {:.0} 초속 미터 → [착륙연소] 자동 전환!",
                    altitude_m, velocity_mps
                ));
            }
        }

        // 4) 단계별 목표 추력 계산 (착륙연소는 실제 고도·속도 기반 폐루프 감속 유도)
        let total_tilt = pitch_deg.hypot(roll_deg);
        let max_thrust_accel = 38.0 + (100.0 - fuel_pct) * 0.14;
        let base_throttle_pct = match fc.state_machine.current() {
            FlightState::AtmosphericReentry => {
                if total_tilt > 3.0 {
                    36.0
                } else {
                    20.0
                }
            }
            FlightState::LandingBurn => {
                let v_target = if altitude_m < 25.0 {
                    2.0
                } else {
                    (2.0 * 9.2 * altitude_m).sqrt().clamp(2.0, 170.0)
                };
                let cos_tilt = total_tilt.to_radians().cos().max(0.5);
                let a_req = 9.81 - drag_accel + (velocity_mps - v_target) * 1.15;
                ((a_req / (max_thrust_accel * cos_tilt)) * 100.0).clamp(18.0, 92.0)
            }
            _ => 0.0,
        };

        // 5) Rust 비행 컴퓨터 제어 1스텝 실행
        let tel = match fc.step_control_2axis(
            altitude_m.max(0.0),
            velocity_mps.max(0.0),
            shield_temp_c,
            pitch_deg,
            pitch_rate,
            roll_deg,
            roll_rate,
            base_throttle_pct,
        ) {
            Ok(t) => t,
            Err(reason) => {
                events.push(reason.clone());
                abort_reason = Some(reason.clone());
                replay.push(ReplayStep {
                    step,
                    time_sec,
                    state: fc.state_machine.current().label().to_string(),
                    altitude_m: altitude_m.max(0.0),
                    velocity_mps: velocity_mps.max(0.0),
                    fuel_pct,
                    pitch_deg,
                    roll_deg,
                    shield_temp_c,
                    valve_open_pct: fc.thermal_shield.valve_open_pct(),
                    coolant_remaining_pct: fc.thermal_shield.coolant_remaining_pct(),
                    conservation_active: conservation_triggered,
                    temp_channel: fc.sensors.temperature.active_channel().label().to_string(),
                    roll_channel: fc.sensors.tilt.active_channel().label().to_string(),
                    pitch_channel: fc.sensors.pitch_tilt.active_channel().label().to_string(),
                    throttles_pct: [0.0; THRUSTER_COUNT],
                    failed_mask: fc.thruster_ring.failed_mask(),
                    compensating_mask: [false; THRUSTER_COUNT],
                    average_thrust_pct: 0.0,
                    events,
                });
                if verbose {
                    println!("🚨 [{:02}단계 | {}] {}", step, fc.state_machine.current().label(), reason);
                }
                break;
            }
        };

        steps_completed = step;
        if tel.shield_temp_c > max_shield_temp_c {
            max_shield_temp_c = tel.shield_temp_c;
        }
        if tel.thermal.valve_open_pct > max_valve_open_pct {
            max_valve_open_pct = tel.thermal.valve_open_pct;
        }
        if total_tilt > max_tilt_deg {
            max_tilt_deg = total_tilt;
        }
        if tel.thermal.conservation_active && !conservation_triggered {
            conservation_triggered = true;
            events.push(format!(
                "냉각제 잔량 {:.1}% (< 30%) → [냉각제 절약 방어 모드] 자동 전환!",
                tel.thermal.coolant_remaining_pct
            ));
        }
        for n in &tel.notices {
            events.push(n.clone());
        }

        prev_cooling_power_c = tel.thermal.cooling_power_c;

        // 리플레이 기록 (이 단계의 센서·제어 명령 스냅샷)
        replay.push(ReplayStep {
            step,
            time_sec,
            state: tel.state.label().to_string(),
            altitude_m: altitude_m.max(0.0),
            velocity_mps: velocity_mps.max(0.0),
            fuel_pct,
            pitch_deg,
            roll_deg,
            shield_temp_c: tel.shield_temp_c,
            valve_open_pct: tel.thermal.valve_open_pct,
            coolant_remaining_pct: tel.thermal.coolant_remaining_pct,
            conservation_active: tel.thermal.conservation_active,
            temp_channel: tel.temp_channel.label().to_string(),
            roll_channel: tel.tilt_channel.label().to_string(),
            pitch_channel: tel.pitch_channel.label().to_string(),
            throttles_pct: tel.thrusters.throttles_pct,
            failed_mask: fc.thruster_ring.failed_mask(),
            compensating_mask: tel.thrusters.compensating,
            average_thrust_pct: tel.thrusters.average_thrust_pct,
            events: events.clone(),
        });

        if verbose {
            for ev in &events {
                println!("   ⚡ [이벤트] {}", ev);
            }
            println!(
                "[{:02}단계 | {}] 고도 {:>6.0} 미터 | 속도 {:>5.0} 초속 미터 | 연료 {:>4.1}% | 열차폐막 {:>6.1} 섭씨 | 밸브 {:>5.1}% (냉각제 {:>4.1}%) | 앞뒤 {:>+5.1}도 좌우 {:>+5.1}도",
                step,
                tel.state.label(),
                altitude_m.max(0.0),
                velocity_mps.max(0.0),
                fuel_pct,
                tel.shield_temp_c,
                tel.thermal.valve_open_pct,
                tel.thermal.coolant_remaining_pct,
                pitch_deg,
                roll_deg
            );
            if tel.thrusters.engine_out_active && step % 2 == 0 {
                let mut labels: Vec<String> = Vec::with_capacity(THRUSTER_COUNT);
                for i in 0..THRUSTER_COUNT {
                    let t = tel.thrusters.throttles_pct.get(i).copied().unwrap_or(0.0);
                    if fc.thruster_ring.is_failed(i + 1) {
                        labels.push(format!("{}번:고장(0%)", i + 1));
                    } else {
                        labels.push(format!("{}번:{:.0}%", i + 1, t));
                    }
                }
                println!(
                    "   └─ 추력기({}/8기 정상, 평균 {:.1}%): {}",
                    tel.thrusters.healthy_count,
                    tel.thrusters.average_thrust_pct,
                    labels.join(" ")
                );
            }
        }

        // 6) 서브스텝 물리 적분 (중력·항력·추력·연료·2축 자세 회전)
        let mut touched_down = false;
        for _ in 0..substeps {
            let sub_rho = 1.225_f64 * (-altitude_m.max(0.0) / 8_500.0).exp();
            let sub_drag = (0.00032_f64 * sub_rho * velocity_mps * velocity_mps).min(85.0);
            let cur_tilt = pitch_deg.hypot(roll_deg);
            let sub_max_accel = 38.0 + (100.0 - fuel_pct) * 0.14;

            let eff_avg_thrust = if fuel_pct > 0.0 {
                tel.thrusters.average_thrust_pct
            } else {
                0.0
            };

            let vertical_thrust =
                (eff_avg_thrust / 100.0) * sub_max_accel * cur_tilt.to_radians().cos().max(0.0);
            let a_down = 9.81 - sub_drag - vertical_thrust;

            velocity_mps = (velocity_mps + a_down * sub_dt).max(0.0);
            altitude_m -= velocity_mps * sub_dt;

            // 연료 소모 (추력 비례)
            let fuel_burn = (eff_avg_thrust / 100.0) * 1.85 * sub_dt;
            fuel_pct = (fuel_pct - fuel_burn).max(0.0);

            // 2축 자세 동역학 (롤<-net_pitch_torque, 피치<-net_y_torque)
            if fuel_pct > 0.0 {
                let roll_accel = -tel.thrusters.net_pitch_torque * 0.042;
                let pitch_accel = -tel.thrusters.net_y_torque * 0.042;
                roll_rate += (roll_accel - roll_rate * 0.95) * sub_dt * 1.8;
                pitch_rate += (pitch_accel - pitch_rate * 0.95) * sub_dt * 1.8;
            }
            roll_deg = (roll_deg + roll_rate * sub_dt * 1.6).clamp(-65.0, 65.0);
            pitch_deg = (pitch_deg + pitch_rate * sub_dt * 1.6).clamp(-65.0, 65.0);

            if roll_deg.abs() < 0.2 && roll_rate.abs() < 0.2 {
                roll_deg *= 0.85;
                roll_rate *= 0.85;
            }
            if pitch_deg.abs() < 0.2 && pitch_rate.abs() < 0.2 {
                pitch_deg *= 0.85;
                pitch_rate *= 0.85;
            }

            if altitude_m <= 0.0 {
                altitude_m = 0.0;
                touched_down = true;
                break;
            }
        }

        // 자세 완전 상실 검사
        if pitch_deg.abs() > 45.0 || roll_deg.abs() > 45.0 {
            let msg = format!(
                "자세 제어 한계 초과(앞뒤 {:.1}도, 좌우 {:.1}도) — 비상안전모드 차단",
                pitch_deg, roll_deg
            );
            let _ = fc.state_machine.enter_emergency_safe_mode();
            let _ = fc.thruster_ring.engage_safe_cutoff();
            abort_reason = Some(msg.clone());
            if verbose {
                println!("🚨 [비상정지] {}", msg);
            }
            break;
        }

        // 지면 접지 판정
        if touched_down {
            let safe_touchdown = velocity_mps <= 12.0
                && pitch_deg.abs() <= 6.0
                && roll_deg.abs() <= 6.0
                && fc.state_machine.current() == FlightState::LandingBurn;

            if safe_touchdown && fc.state_machine.transition(FlightState::Landed).is_ok() {
                let final_step = step + 1;
                replay.push(ReplayStep {
                    step: final_step,
                    time_sec: (final_step as f64) * dt_step,
                    state: FlightState::Landed.label().to_string(),
                    altitude_m: 0.0,
                    velocity_mps: 0.0,
                    fuel_pct,
                    pitch_deg,
                    roll_deg,
                    shield_temp_c,
                    valve_open_pct: 0.0,
                    coolant_remaining_pct: fc.thermal_shield.coolant_remaining_pct(),
                    conservation_active: conservation_triggered,
                    temp_channel: fc.sensors.temperature.active_channel().label().to_string(),
                    roll_channel: fc.sensors.tilt.active_channel().label().to_string(),
                    pitch_channel: fc.sensors.pitch_tilt.active_channel().label().to_string(),
                    throttles_pct: [0.0; THRUSTER_COUNT],
                    failed_mask: fc.thruster_ring.failed_mask(),
                    compensating_mask: [false; THRUSTER_COUNT],
                    average_thrust_pct: 0.0,
                    events: vec![format!(
                        "🎉 수직 착륙 완료! (접지 속도 {:.1} 초속 미터, 앞뒤 {:+.1}도, 좌우 {:+.1}도)",
                        velocity_mps, pitch_deg, roll_deg
                    )],
                });
                steps_completed = final_step;
                if verbose {
                    println!(
                        "\n🎉 [{:02}단계 | 착륙완료] 고도 0 미터 | 접지 속도 {:.1} 초속 미터 | 연료 {:.1}% | 앞뒤 {:+.2}도 좌우 {:+.2}도",
                        final_step, velocity_mps, fuel_pct, pitch_deg, roll_deg
                    );
                }
            } else {
                crashed = true;
                let msg = format!(
                    "하드 랜딩/추락 감지 (접지 속도 {:.1} 초속 미터, 앞뒤 {:+.1}도, 좌우 {:+.1}도)",
                    velocity_mps, pitch_deg, roll_deg
                );
                let _ = fc.state_machine.enter_emergency_safe_mode();
                let _ = fc.thruster_ring.engage_safe_cutoff();
                abort_reason = Some(msg.clone());
                if verbose {
                    println!("💥 [추락/경착륙] {}", msg);
                }
            }
            break;
        }
    }

    // 최대 스텝 내에 착륙하지 못한 경우
    if fc.state_machine.current() != FlightState::Landed
        && fc.state_machine.current() != FlightState::EmergencySafeMode
    {
        crashed = altitude_m > 0.0;
        let _ = fc.state_machine.enter_emergency_safe_mode();
        abort_reason = Some(format!(
            "시간 내 착륙 미완료 (잔여 고도 {:.0} 미터, 속도 {:.1} 초속 미터)",
            altitude_m, velocity_mps
        ));
    }

    let summary = PhysicsMissionSummary {
        final_state: fc.state_machine.current(),
        crashed,
        steps_completed,
        total_time_sec: (steps_completed as f64) * dt_step,
        max_shield_temp_c,
        max_valve_open_pct,
        max_tilt_deg,
        temp_failover_count: fc.sensors.temperature.failover_count(),
        roll_failover_count: fc.sensors.tilt.failover_count(),
        pitch_failover_count: fc.sensors.pitch_tilt.failover_count(),
        conservation_triggered,
        coolant_remaining_pct: fc.thermal_shield.coolant_remaining_pct(),
        fuel_remaining_pct: fuel_pct,
        healthy_thrusters_final: fc.thruster_ring.healthy_count(),
        failed_thrusters: fc.thruster_ring.failed_numbers(),
        landing_speed_mps: if fc.state_machine.current() == FlightState::Landed {
            velocity_mps
        } else {
            velocity_mps.max(0.0)
        },
        landing_pitch_deg: pitch_deg,
        landing_roll_deg: roll_deg,
        abort_reason,
    };

    if verbose {
        println!("\n=============================================================================");
        println!("  2축 물리 연동 임무 요약 리포트");
        println!("  • 최종 상태              : [{}]", summary.final_state.label());
        println!(
            "  • 총 비행 시간 / 단계    : {:.0} 초 ({} 단계)",
            summary.total_time_sec, summary.steps_completed
        );
        println!(
            "  • 최고 열차폐막 온도     : {:.1} 섭씨 (안전 한계 {:.0} 섭씨 이하)",
            summary.max_shield_temp_c, SAFE_TEMP_LIMIT_C
        );
        println!(
            "  • 냉각제 잔량 / 절약모드 : {:.1}% ({})",
            summary.coolant_remaining_pct,
            if summary.conservation_triggered {
                "절약 방어 모드 가동됨"
            } else {
                "일반 능동 냉각"
            }
        );
        println!(
            "  • 이중화 센서 자동 전환  : 온도 {}회 / 좌우 기울기 {}회 / 앞뒤 기울기 {}회",
            summary.temp_failover_count, summary.roll_failover_count, summary.pitch_failover_count
        );
        println!(
            "  • 남은 연료 / 추력기     : {:.1}% / {}/8기 정상",
            summary.fuel_remaining_pct, summary.healthy_thrusters_final
        );
        println!("=============================================================================");
    }

    (summary, replay)
}

/// 1,000회 무작위 고장 조합 스트레스 테스트(몬테카를로 검증)를 실행합니다.
pub fn run_monte_carlo_stress_test(runs: usize, verbose: bool) -> StressTestSummary {
    let total_runs = runs.max(1);
    let mut rng = SimpleRng::new(2026_1223_0100);

    let mut landed_count = 0usize;
    let mut emergency_safe_mode_count = 0usize;
    let mut crash_count = 0usize;

    let mut zero_fail_runs = 0usize;
    let mut zero_fail_ok = 0usize;
    let mut one_fail_runs = 0usize;
    let mut one_fail_ok = 0usize;
    let mut two_fail_runs = 0usize;
    let mut two_fail_ok = 0usize;
    let mut adjacent_two_fail_runs = 0usize;
    let mut adjacent_two_fail_ok = 0usize;

    // 고장 조합별 (실패 수, 전체 시도 수) 집계
    let mut combo_stats: BTreeMap<String, (usize, usize)> = BTreeMap::new();

    for _ in 0..total_runs {
        let mut cfg = MissionConfig {
            temp_fault_step: None,
            temp_fault: FaultInjection::None,
            roll_fault_step: None,
            roll_fault: FaultInjection::None,
            pitch_fault_step: None,
            pitch_fault: FaultInjection::None,
            temp_backup_fault_step: None,
            temp_backup_fault: FaultInjection::None,
            gust_step: Some(4 + rng.next_usize(11)),
            gust_pitch_deg: rng.range_f64(-14.5, 14.5),
            gust_roll_deg: rng.range_f64(-14.5, 14.5),
            gust_pitch_rate: rng.range_f64(-4.5, 4.5),
            gust_roll_rate: rng.range_f64(-4.5, 4.5),
            thruster_failures: Vec::new(),
            coolant_leak_step: None,
            coolant_leak_rate_pct: 0.0,
            initial_coolant_pct: 100.0,
            initial_fuel_pct: 100.0,
        };

        // 센서 단일 오류 무작위 주입 (약 55% 확률)
        if rng.next_f64() < 0.45 {
            cfg.temp_fault_step = Some(2 + rng.next_usize(10));
            cfg.temp_fault = if rng.next_f64() < 0.5 {
                FaultInjection::CorruptedValue(9_999.0)
            } else {
                FaultInjection::HardwareDisconnect
            };
        }
        if rng.next_f64() < 0.35 {
            cfg.roll_fault_step = Some(2 + rng.next_usize(12));
            cfg.roll_fault = FaultInjection::HardwareDisconnect;
        }
        if rng.next_f64() < 0.25 {
            cfg.pitch_fault_step = Some(2 + rng.next_usize(12));
            cfg.pitch_fault = FaultInjection::CorruptedValue(120.0);
        }
        // 드문 이중 온도 센서 동시 고장 (~1.8%)
        let dual_temp_fault = rng.next_f64() < 0.018;
        if dual_temp_fault {
            cfg.temp_fault_step = Some(4 + rng.next_usize(8));
            cfg.temp_fault = FaultInjection::HardwareDisconnect;
            cfg.temp_backup_fault_step = Some(8 + rng.next_usize(6));
            cfg.temp_backup_fault = FaultInjection::HardwareDisconnect;
        }

        // 냉각제 배관 누설 (~35%)
        let leak_roll = rng.next_f64();
        let severe_leak = leak_roll < 0.08;
        if leak_roll < 0.35 {
            cfg.coolant_leak_step = Some(6 + rng.next_usize(8));
            cfg.coolant_leak_rate_pct = if severe_leak {
                rng.range_f64(5.2, 7.2)
            } else {
                rng.range_f64(1.5, 3.6)
            };
        }

        // 고장 추력기 수 (0기: 25%, 1기: 45%, 2기: 30%)
        let fail_pick = rng.next_f64();
        let num_fail = if fail_pick < 0.25 {
            0usize
        } else if fail_pick < 0.70 {
            1usize
        } else {
            2usize
        };

        let mut is_adjacent_two = false;
        let mut combo_label = if num_fail == 0 {
            "추력기 정상(0기 고장)".to_string()
        } else if num_fail == 1 {
            let t1 = 1 + rng.next_usize(THRUSTER_COUNT);
            let step1 = 5 + rng.next_usize(10);
            cfg.thruster_failures.push((step1, t1));
            format!("{}번 추력기 단독 고장", t1)
        } else {
            let t1 = 1 + rng.next_usize(THRUSTER_COUNT);
            let mut t2 = 1 + rng.next_usize(THRUSTER_COUNT);
            while t2 == t1 {
                t2 = 1 + rng.next_usize(THRUSTER_COUNT);
            }
            let (lo, hi) = if t1 < t2 { (t1, t2) } else { (t2, t1) };
            let step1 = 5 + rng.next_usize(9);
            let step2 = step1 + rng.next_usize(5);
            cfg.thruster_failures.push((step1, lo));
            cfg.thruster_failures.push((step2, hi));
            is_adjacent_two = are_thrusters_adjacent(lo, hi);
            if is_adjacent_two {
                format!("인접 추력기 {}번·{}번 동시 고장", lo, hi)
            } else {
                format!("비인접 추력기 {}번·{}번 동시 고장", lo, hi)
            }
        };

        if dual_temp_fault {
            combo_label = "주·예비 온도 센서 동시 고장".to_string();
        } else if severe_leak && num_fail >= 1 {
            combo_label = format!("{} + 심한 냉각제 누설", combo_label);
        }

        let (summary, _) = run_physics_mission(&cfg, false);
        let ok = summary.final_state == FlightState::Landed;

        if ok {
            landed_count += 1;
        } else if summary.crashed {
            crash_count += 1;
            emergency_safe_mode_count += 1;
        } else {
            emergency_safe_mode_count += 1;
        }

        match num_fail {
            0 => {
                zero_fail_runs += 1;
                if ok {
                    zero_fail_ok += 1;
                }
            }
            1 => {
                one_fail_runs += 1;
                if ok {
                    one_fail_ok += 1;
                }
            }
            _ => {
                two_fail_runs += 1;
                if ok {
                    two_fail_ok += 1;
                }
                if is_adjacent_two {
                    adjacent_two_fail_runs += 1;
                    if ok {
                        adjacent_two_fail_ok += 1;
                    }
                }
            }
        }

        let entry = combo_stats.entry(combo_label).or_insert((0, 0));
        entry.1 += 1;
        if !ok {
            entry.0 += 1;
        }
    }

    let mut worst_failure_combo = "실패 사례 없음".to_string();
    let mut worst_combo_failures = 0usize;
    let mut worst_combo_total = 0usize;
    let mut worst_rate = -1.0_f64;

    let min_samples = if combo_stats.values().any(|&(f, t)| f > 0 && t >= 5) {
        5usize
    } else {
        1usize
    };

    for (label, &(fails, total)) in &combo_stats {
        if fails == 0 || total < min_samples {
            continue;
        }
        let rate = (fails as f64) / (total as f64);
        if rate > worst_rate + 1e-9
            || ((rate - worst_rate).abs() <= 1e-9 && fails > worst_combo_failures)
        {
            worst_rate = rate;
            worst_failure_combo = label.clone();
            worst_combo_failures = fails;
            worst_combo_total = total;
        }
    }

    let pct = |num: usize, den: usize| -> f64 {
        if den == 0 {
            0.0
        } else {
            (num as f64 / den as f64) * 100.0
        }
    };

    let result = StressTestSummary {
        total_runs,
        landed_count,
        success_rate_pct: pct(landed_count, total_runs),
        emergency_safe_mode_count,
        crash_count,
        zero_fail_runs,
        zero_fail_rate_pct: pct(zero_fail_ok, zero_fail_runs),
        one_fail_runs,
        one_fail_rate_pct: pct(one_fail_ok, one_fail_runs),
        two_fail_runs,
        two_fail_rate_pct: pct(two_fail_ok, two_fail_runs),
        adjacent_two_fail_runs,
        adjacent_two_fail_rate_pct: pct(adjacent_two_fail_ok, adjacent_two_fail_runs),
        worst_failure_combo,
        worst_combo_failures,
        worst_combo_total,
    };

    if verbose {
        println!("=============================================================================");
        println!("  1,000회 무작위 고장 스트레스 테스트 (몬테카를로 검증 리포트)");
        println!("=============================================================================");
        println!("  • 총 검증 횟수           : {} 회", result.total_runs);
        println!(
            "  • 전체 착륙 성공률       : {:.1}% ({}회 착륙 성공)",
            result.success_rate_pct, result.landed_count
        );
        println!(
            "  • 비상안전모드 전환 횟수 : {} 회 (그중 추락/경착륙 {} 회)",
            result.emergency_safe_mode_count, result.crash_count
        );
        println!("-----------------------------------------------------------------------------");
        println!(
            "  • 추력기 0기 고장 생존율 : {:.1}% ({}회 표본)",
            result.zero_fail_rate_pct, result.zero_fail_runs
        );
        println!(
            "  • 추력기 1기 고장 생존율 : {:.1}% ({}회 표본)",
            result.one_fail_rate_pct, result.one_fail_runs
        );
        println!(
            "  • 추력기 2기 고장 생존율 : {:.1}% ({}회 표본)",
            result.two_fail_rate_pct, result.two_fail_runs
        );
        println!(
            "  • 인접 2기 고장 생존율   : {:.1}% ({}회 표본)",
            result.adjacent_two_fail_rate_pct, result.adjacent_two_fail_runs
        );
        println!("-----------------------------------------------------------------------------");
        println!(
            "  • 최악의 고장 조합       : {} ({}/{}회 실패)",
            result.worst_failure_combo, result.worst_combo_failures, result.worst_combo_total
        );
        println!("=============================================================================");
    }

    result
}
