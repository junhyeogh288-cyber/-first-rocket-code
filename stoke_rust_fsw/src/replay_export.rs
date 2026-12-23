//! ============================================================================
//! replay_export.rs — 웹 대시보드 연동용 JSON / JS 리플레이 데이터 자동 저장기
//! ============================================================================
//!
//! 외부 JSON 크레이트 없이 표준 라이브러리만으로 안전하게 이스케이프된
//! `stoke_replay_data.json`과 `stoke_replay_data.js`를 저장소 루트 폴더에 저장합니다.
//! JS 파일은 `window.STOKE_REPLAY_DATA = { ... };` 형식으로 감싸서,
//! 브라우저에서 `index.html`을 직접 더블클릭(file://)해도 CORS 오류 없이 동작합니다.

use std::fmt::Write as FmtWrite;
use std::fs;
use std::path::PathBuf;

use crate::physics_sim::{PhysicsMissionSummary, ReplayStep, StressTestSummary};
use crate::soosim_v1::{SoosimReplayStep, SoosimSummary};

fn escape_json(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 4);
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out
}

fn fmt_num(v: f64, decimals: usize) -> String {
    if v.is_finite() {
        format!("{:.prec$}", v, prec = decimals)
    } else {
        "0".to_string()
    }
}

fn fmt_str_array(items: &[String]) -> String {
    let parts: Vec<String> = items
        .iter()
        .map(|s| format!("\"{}\"", escape_json(s)))
        .collect();
    format!("[{}]", parts.join(", "))
}

fn fmt_f64_array(items: &[f64], decimals: usize) -> String {
    let parts: Vec<String> = items.iter().map(|v| fmt_num(*v, decimals)).collect();
    format!("[{}]", parts.join(", "))
}

fn fmt_bool_array(items: &[bool]) -> String {
    let parts: Vec<&str> = items
        .iter()
        .map(|b| if *b { "true" } else { "false" })
        .collect();
    format!("[{}]", parts.join(", "))
}

fn fmt_usize_array(items: &[usize]) -> String {
    let parts: Vec<String> = items.iter().map(|v| v.to_string()).collect();
    format!("[{}]", parts.join(", "))
}

fn fmt_opt_str(val: &Option<String>) -> String {
    match val {
        Some(s) => format!("\"{}\"", escape_json(s)),
        None => "null".to_string(),
    }
}

/// 저장소 루트 경로를 자동으로 찾아 반환합니다 (`stoke_rust_fsw/` 안팎 모두 지원).
fn resolve_repo_root() -> PathBuf {
    let here_index = PathBuf::from("index.html");
    if here_index.exists() {
        return PathBuf::from(".");
    }
    let parent_index = PathBuf::from("../index.html");
    if parent_index.exists() {
        return PathBuf::from("..");
    }
    PathBuf::from(".")
}

/// 스토크 재진입 + 1,000회 스트레스 테스트 + 수심(SOOSIM-V1) 통합 리플레이 파일을 저장합니다.
pub fn write_replay_files(
    stoke_summary: &PhysicsMissionSummary,
    stoke_steps: &[ReplayStep],
    stress: &StressTestSummary,
    soosim_summary: &SoosimSummary,
    soosim_steps: &[SoosimReplayStep],
) -> Result<(PathBuf, PathBuf), String> {
    let mut j = String::with_capacity(16_384);
    let _ = writeln!(j, "{{");
    let _ = writeln!(j, "  \"generatedBy\": \"stoke_rust_fsw (Rust 2축 물리 + SOOSIM-V1)\",");

    // 1. 스토크 재진입 미션
    let _ = writeln!(j, "  \"stokeMission\": {{");
    let _ = writeln!(j, "    \"summary\": {{");
    let _ = writeln!(j, "      \"finalState\": \"{}\",", escape_json(stoke_summary.final_state.label()));
    let _ = writeln!(j, "      \"crashed\": {},", stoke_summary.crashed);
    let _ = writeln!(j, "      \"stepsCompleted\": {},", stoke_summary.steps_completed);
    let _ = writeln!(j, "      \"totalTimeSec\": {},", fmt_num(stoke_summary.total_time_sec, 1));
    let _ = writeln!(j, "      \"maxShieldTempC\": {},", fmt_num(stoke_summary.max_shield_temp_c, 1));
    let _ = writeln!(j, "      \"maxValveOpenPct\": {},", fmt_num(stoke_summary.max_valve_open_pct, 1));
    let _ = writeln!(j, "      \"maxTiltDeg\": {},", fmt_num(stoke_summary.max_tilt_deg, 1));
    let _ = writeln!(j, "      \"tempFailoverCount\": {},", stoke_summary.temp_failover_count);
    let _ = writeln!(j, "      \"rollFailoverCount\": {},", stoke_summary.roll_failover_count);
    let _ = writeln!(j, "      \"pitchFailoverCount\": {},", stoke_summary.pitch_failover_count);
    let _ = writeln!(j, "      \"conservationTriggered\": {},", stoke_summary.conservation_triggered);
    let _ = writeln!(j, "      \"coolantRemainingPct\": {},", fmt_num(stoke_summary.coolant_remaining_pct, 1));
    let _ = writeln!(j, "      \"fuelRemainingPct\": {},", fmt_num(stoke_summary.fuel_remaining_pct, 1));
    let _ = writeln!(j, "      \"healthyThrustersFinal\": {},", stoke_summary.healthy_thrusters_final);
    let _ = writeln!(j, "      \"failedThrusters\": {},", fmt_usize_array(&stoke_summary.failed_thrusters));
    let _ = writeln!(j, "      \"landingSpeedMps\": {},", fmt_num(stoke_summary.landing_speed_mps, 1));
    let _ = writeln!(j, "      \"landingPitchDeg\": {},", fmt_num(stoke_summary.landing_pitch_deg, 2));
    let _ = writeln!(j, "      \"landingRollDeg\": {},", fmt_num(stoke_summary.landing_roll_deg, 2));
    let _ = writeln!(j, "      \"abortReason\": {}", fmt_opt_str(&stoke_summary.abort_reason));
    let _ = writeln!(j, "    }},");
    let _ = writeln!(j, "    \"steps\": [");
    for (idx, s) in stoke_steps.iter().enumerate() {
        let comma = if idx + 1 < stoke_steps.len() { "," } else { "" };
        let _ = writeln!(
            j,
            "      {{\"step\": {}, \"timeSec\": {}, \"state\": \"{}\", \"altitudeM\": {}, \"velocityMps\": {}, \"fuelPct\": {}, \"pitchDeg\": {}, \"rollDeg\": {}, \"shieldTempC\": {}, \"valveOpenPct\": {}, \"coolantRemainingPct\": {}, \"conservationActive\": {}, \"tempChannel\": \"{}\", \"rollChannel\": \"{}\", \"pitchChannel\": \"{}\", \"throttlesPct\": {}, \"failedMask\": {}, \"compensatingMask\": {}, \"averageThrustPct\": {}, \"events\": {}}}{}",
            s.step,
            fmt_num(s.time_sec, 1),
            escape_json(&s.state),
            fmt_num(s.altitude_m, 1),
            fmt_num(s.velocity_mps, 1),
            fmt_num(s.fuel_pct, 1),
            fmt_num(s.pitch_deg, 2),
            fmt_num(s.roll_deg, 2),
            fmt_num(s.shield_temp_c, 1),
            fmt_num(s.valve_open_pct, 1),
            fmt_num(s.coolant_remaining_pct, 1),
            s.conservation_active,
            escape_json(&s.temp_channel),
            escape_json(&s.roll_channel),
            escape_json(&s.pitch_channel),
            fmt_f64_array(&s.throttles_pct, 1),
            fmt_bool_array(&s.failed_mask),
            fmt_bool_array(&s.compensating_mask),
            fmt_num(s.average_thrust_pct, 1),
            fmt_str_array(&s.events),
            comma
        );
    }
    let _ = writeln!(j, "    ]");
    let _ = writeln!(j, "  }},");

    // 2. 1,000회 무작위 스트레스 테스트
    let _ = writeln!(j, "  \"stressTest\": {{");
    let _ = writeln!(j, "    \"totalRuns\": {},", stress.total_runs);
    let _ = writeln!(j, "    \"landedCount\": {},", stress.landed_count);
    let _ = writeln!(j, "    \"successRatePct\": {},", fmt_num(stress.success_rate_pct, 1));
    let _ = writeln!(j, "    \"emergencySafeModeCount\": {},", stress.emergency_safe_mode_count);
    let _ = writeln!(j, "    \"crashCount\": {},", stress.crash_count);
    let _ = writeln!(j, "    \"zeroFailRuns\": {},", stress.zero_fail_runs);
    let _ = writeln!(j, "    \"zeroFailRatePct\": {},", fmt_num(stress.zero_fail_rate_pct, 1));
    let _ = writeln!(j, "    \"oneFailRuns\": {},", stress.one_fail_runs);
    let _ = writeln!(j, "    \"oneFailRatePct\": {},", fmt_num(stress.one_fail_rate_pct, 1));
    let _ = writeln!(j, "    \"twoFailRuns\": {},", stress.two_fail_runs);
    let _ = writeln!(j, "    \"twoFailRatePct\": {},", fmt_num(stress.two_fail_rate_pct, 1));
    let _ = writeln!(j, "    \"adjacentTwoFailRuns\": {},", stress.adjacent_two_fail_runs);
    let _ = writeln!(j, "    \"adjacentTwoFailRatePct\": {},", fmt_num(stress.adjacent_two_fail_rate_pct, 1));
    let _ = writeln!(j, "    \"worstFailureCombo\": \"{}\",", escape_json(&stress.worst_failure_combo));
    let _ = writeln!(j, "    \"worstComboFailures\": {},", stress.worst_combo_failures);
    let _ = writeln!(j, "    \"worstComboTotal\": {}", stress.worst_combo_total);
    let _ = writeln!(j, "  }},");

    // 3. 수심(SOOSIM-V1) 엔진 시뮬레이션
    let _ = writeln!(j, "  \"soosimMission\": {{");
    let _ = writeln!(j, "    \"summary\": {{");
    let _ = writeln!(j, "      \"finalState\": \"{}\",", escape_json(soosim_summary.final_state.label()));
    let _ = writeln!(j, "      \"stepsCompleted\": {},", soosim_summary.steps_completed);
    let _ = writeln!(j, "      \"cutoffLatched\": {},", soosim_summary.cutoff_latched);
    let _ = writeln!(j, "      \"deratedSteps\": {},", soosim_summary.derated_steps);
    let _ = writeln!(j, "      \"sensorFailovers\": {},", soosim_summary.sensor_failovers);
    let _ = writeln!(j, "      \"maxBarrelTempC\": {},", fmt_num(soosim_summary.max_barrel_temp_c, 1));
    let _ = writeln!(j, "      \"minCoolingFlowPct\": {},", fmt_num(soosim_summary.min_cooling_flow_pct, 1));
    let _ = writeln!(j, "      \"maxDischargeAmp\": {},", fmt_num(soosim_summary.max_discharge_amp, 1));
    let _ = writeln!(j, "      \"minMagneticTesla\": {},", fmt_num(soosim_summary.min_magnetic_tesla, 2));
    let _ = writeln!(j, "      \"cutoffReason\": {}", fmt_opt_str(&soosim_summary.cutoff_reason));
    let _ = writeln!(j, "    }},");
    let _ = writeln!(j, "    \"steps\": [");
    for (idx, s) in soosim_steps.iter().enumerate() {
        let comma = if idx + 1 < soosim_steps.len() { "," } else { "" };
        let _ = writeln!(
            j,
            "      {{\"step\": {}, \"timeSec\": {}, \"state\": \"{}\", \"barrelTempC\": {}, \"coolingFlowPct\": {}, \"coolingFlowLpm\": {}, \"dischargeCurrentAmp\": {}, \"magneticFieldTesla\": {}, \"powerCommandPct\": {}, \"cutoffLatched\": {}, \"tempChannel\": \"{}\", \"flowChannel\": \"{}\", \"currentChannel\": \"{}\", \"magnetChannel\": \"{}\", \"events\": {}}}{}",
            s.step,
            fmt_num(s.time_sec, 1),
            escape_json(&s.state),
            fmt_num(s.barrel_temp_c, 1),
            fmt_num(s.cooling_flow_pct, 1),
            fmt_num(s.cooling_flow_lpm, 1),
            fmt_num(s.discharge_current_amp, 1),
            fmt_num(s.magnetic_field_tesla, 2),
            fmt_num(s.power_command_pct, 1),
            s.cutoff_latched,
            escape_json(&s.temp_channel),
            escape_json(&s.flow_channel),
            escape_json(&s.current_channel),
            escape_json(&s.magnet_channel),
            fmt_str_array(&s.events),
            comma
        );
    }
    let _ = writeln!(j, "    ]");
    let _ = writeln!(j, "  }}");
    let _ = writeln!(j, "}}");

    let root = resolve_repo_root();
    let json_path = root.join("stoke_replay_data.json");
    let js_path = root.join("stoke_replay_data.js");

    fs::write(&json_path, &j)
        .map_err(|e| format!("stoke_replay_data.json 저장 실패: {}", e))?;

    let js_content = format!(
        "// 자동 생성 파일: stoke_rust_fsw (Rust) 실행 결과 리플레이 데이터\n// index.html을 file://로 직접 열어도 CORS 오류 없이 로드됩니다.\nwindow.STOKE_REPLAY_DATA = {};\n",
        j.trim_end()
    );
    fs::write(&js_path, js_content)
        .map_err(|e| format!("stoke_replay_data.js 저장 실패: {}", e))?;

    Ok((json_path, js_path))
}
