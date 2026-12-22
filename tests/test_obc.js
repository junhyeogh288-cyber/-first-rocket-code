/**
 * tests/test_obc.js — 웹 시뮬레이터 비행 컴퓨터 로직(obc.js) 자동 검증 테스트 (7종)
 *
 * 실행 방법:
 *   node tests/test_obc.js
 */

'use strict';

const assert = require('assert');
require('../obc.js');

const {
  MISSION_STATES,
  CPU_STATUS,
  TARGET_SEPARATION_ALTITUDE,
  RocketOBCSimulator
} = globalThis.RocketOBC;

function stepSeconds(sim, seconds, dt = 0.05) {
  const steps = Math.round(seconds / dt);
  for (let i = 0; i < steps; i++) {
    sim.step(dt);
  }
}

function launchToAscent(sim) {
  assert.strictEqual(sim.startLaunch(), true);
  assert.strictEqual(sim.state, MISSION_STATES.COUNTDOWN);
  stepSeconds(sim, 3.2);
  assert.strictEqual(sim.state, MISSION_STATES.ASCENT);
}

console.log('============================================================');
console.log('  웹 시뮬레이터 OBC(obc.js) 자동 단위 테스트 시작 (7종)');
console.log('============================================================\n');

// [1] 상태 머신 전환 차단 + 비행 중 철학 모드 변경 잠금
{
  const sim = new RocketOBCSimulator();
  assert.strictEqual(sim.state, MISSION_STATES.PAD_IDLE);
  assert.strictEqual(sim.setMode('stoke'), true);
  assert.strictEqual(sim.modeId, 'stoke');
  assert.strictEqual(sim.setMode('spacex'), true);

  assert.strictEqual(sim.injectWindGust(), false);
  assert.strictEqual(sim.injectOverheat(), false);
  assert.strictEqual(sim.activateCoolant(), false);
  assert.strictEqual(sim.transitionState(MISSION_STATES.ASCENT, '불법 전환'), false);
  assert.strictEqual(sim.stats.blockedCommands, 4);

  launchToAscent(sim);
  // 상승 중 철학 모드 변경 시도 -> 차단되고 기존 모드 유지!
  assert.strictEqual(sim.setMode('aerospace'), false);
  assert.strictEqual(sim.modeId, 'spacex');
  assert.strictEqual(sim.stats.blockedCommands, 5);
  console.log('[통과 1/7] 상태 머신 및 비행 중 철학 모드 변경 잠금 정상');
}

// [2] 스페이스X TMR 2-of-3 방어 및 2.0초 복구 (status가 NORMAL인 오염 CPU도 격리)
{
  const sim = new RocketOBCSimulator();
  launchToAscent(sim);

  // 내부 status는 NORMAL인 채로 radiationOffset만 주입
  sim.cpus[1].radiationOffset = 12.0;
  stepSeconds(sim, 0.2);

  assert.strictEqual(sim.state, MISSION_STATES.ASCENT);
  assert.strictEqual(sim.lastVote.status, '2대 다수결 채택');
  assert.strictEqual(sim.lastVote.isolatedCpu, 'CPU-2');
  assert.strictEqual(sim.stats.radiationDefended, 1);

  stepSeconds(sim, 2.3);
  assert.strictEqual(sim.cpus[1].status, CPU_STATUS.NORMAL);
  assert.strictEqual(sim.lastVote.status, '3대 만장일치');
  console.log('[통과 2/7] 스페이스X TMR: NORMAL 위장 오염 CPU-2 자동 격리 및 2초 복구');
}

// [3] 관측 기반 심장박동 워치독 감지 및 강제 재부팅
{
  const sim = new RocketOBCSimulator();
  launchToAscent(sim);

  // status는 NORMAL인 채로 faultFrozen만 설정(심장박동 중단)
  sim.cpus[0].faultFrozen = true;
  stepSeconds(sim, 0.2);
  assert.strictEqual(sim.cpus[0].heartbeatStalled, true);
  assert.strictEqual(sim.cpus[0].status, CPU_STATUS.FROZEN);

  stepSeconds(sim, 0.6);
  assert.strictEqual(sim.cpus[0].status, CPU_STATUS.REBOOTING);
  assert.strictEqual(sim.stats.watchdogDefended, 1);

  stepSeconds(sim, 2.3);
  assert.strictEqual(sim.cpus[0].status, CPU_STATUS.NORMAL);
  assert.strictEqual(sim.state, MISSION_STATES.ASCENT);
  console.log('[통과 3/7] 관측 기반 워치독: 심장박동 중단 감지 -> 강제 재부팅 및 복구');
}

// [4] 이행성 허용 오차 경계 만장일치 + 3대 불일치 비상정지
{
  const sim = new RocketOBCSimulator();
  launchToAscent(sim);

  // CPU-1(-0.1), CPU-2(0.0), CPU-3(+0.1) -> 오격리 없이 만장일치
  sim.cpus[0].radiationOffset = -0.1;
  sim.cpus[1].radiationOffset = 0.0;
  sim.cpus[2].radiationOffset = 0.1;
  stepSeconds(sim, 0.15);
  assert.strictEqual(sim.lastVote.status, '3대 만장일치');
  assert.strictEqual(sim.cpus[0].isIsolated, false);
  assert.strictEqual(sim.cpus[2].isIsolated, false);

  // 3대 의견 모두 크게 불일치 -> 즉시 안전 비상정지
  sim.cpus[0].radiationOffset = -12.0;
  sim.cpus[1].radiationOffset = 0.0;
  sim.cpus[2].radiationOffset = 12.0;
  stepSeconds(sim, 0.15);
  assert.strictEqual(sim.state, MISSION_STATES.EMERGENCY_ABORT);
  assert.strictEqual(sim.missionOutcome, 'ABORT');
  console.log('[통과 4/7] 이행성 경계 만장일치 유지 및 3대 불일치 즉시 비상정지');
}

// [5] 스토크 스페이스 모드: 실제 주 센서 스파이크 검출 -> 예비 센서 전환 + 중단 한계 엄격 유지
{
  const sim = new RocketOBCSimulator();
  assert.strictEqual(sim.setMode('stoke'), true);
  launchToAscent(sim);

  const initialTiltAbort = sim.mode.tiltAbortLimit;
  assert.strictEqual(sim.injectRadiationFault(), true);
  // 방어 횟수는 즉시 올라가지 않고 실제 제어 주기의 검출 후 증가해야 함
  assert.strictEqual(sim.stats.sensorSwitchCount, 0);

  stepSeconds(sim, 0.15);
  assert.strictEqual(sim.stats.sensorSwitchCount, 1);
  assert.strictEqual(sim.activeSensorName, '예비 센서');
  assert.strictEqual(sim.primarySensorHealth, '이상 감지(격리)');

  // 돌풍 발생 후에도 기울기 중단 한계(22도)는 느슨해지지 않아야 함
  assert.strictEqual(sim.injectWindGust(), true);
  assert.strictEqual(sim.effectiveTiltAbort, initialTiltAbort);
  assert.strictEqual(sim.adaptiveMarginActive, true);
  console.log('[통과 5/7] 스토크 스페이스 모드: 실제 센서 전환 및 엄격한 중단 한계 유지');
}

// [6] 정통 항공우주 모드: 경고 2건 동시 발생 즉시 비상정지
{
  const sim = new RocketOBCSimulator();
  assert.strictEqual(sim.setMode('aerospace'), true);
  launchToAscent(sim);

  assert.strictEqual(sim.injectOverheat(), true);
  assert.strictEqual(sim.injectRadiationFault(), true);
  stepSeconds(sim, 1.5);
  assert.strictEqual(sim.state, MISSION_STATES.EMERGENCY_ABORT);
  assert.strictEqual(sim.missionOutcome, 'ABORT');
  console.log('[통과 6/7] 정통 항공우주 모드: 복합 경고 2건 시 즉시 안전 비상정지');
}

// [7] 과열+비상 냉각수 진압, 돌풍 좌우 교대, 70,000m 1단 분리 완료
{
  const sim = new RocketOBCSimulator();
  launchToAscent(sim);

  assert.strictEqual(sim.injectWindGust(), true);
  const firstDir = sim.windDirection;
  assert.strictEqual(sim.injectWindGust(), true);
  assert.strictEqual(sim.windDirection, -firstDir);

  assert.strictEqual(sim.injectOverheat(), true);
  stepSeconds(sim, 0.5);
  assert.strictEqual(sim.activateCoolant(), true);
  assert.strictEqual(sim.coolantRemaining, 65);
  assert.strictEqual(sim.stats.coolantDefended, 1);

  stepSeconds(sim, 55.0);
  assert.strictEqual(sim.state, MISSION_STATES.STAGE_SEPARATION);
  assert.strictEqual(sim.missionOutcome, 'SUCCESS');
  assert.strictEqual(sim.altitude, TARGET_SEPARATION_ALTITUDE);
  assert.strictEqual(sim.setMode('aerospace'), false);
  console.log('[통과 7/7] 돌풍 좌우 교대, 냉각수 진압 및 70,000m 1단 분리 성공');
}

console.log('\n✅ 전체 7개 웹 시뮬레이터 OBC(obc.js) 테스트를 모두 통과했습니다!');
