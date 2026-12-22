/**
 * ============================================================================
 * ui.js — 우주 발사 통제실 화면 제어 및 Canvas 로켓 애니메이션 렌더러
 * ============================================================================
 *
 * 이 파일은 obc.js(비행 컴퓨터 핵심 로직)에서 계산한 상태를 화면에 그려주고,
 * 사용자의 버튼 클릭(발사, 철학 모드 전환, 고장 주입, 냉각수 투입)을
 * 비행 컴퓨터로 전달하는 역할을 담당합니다.
 */

(function () {
  'use strict';

  // obc.js가 정상적으로 먼저 불러와졌는지 확인
  if (!window.RocketOBC) {
    console.error('obc.js가 먼저 로드되어야 합니다.');
    return;
  }

  const {
    MISSION_STATES,
    CPU_STATUS,
    PHILOSOPHY_MODES,
    RocketOBCSimulator
  } = window.RocketOBC;

  // ==========================================================================
  // 1. 시뮬레이터 인스턴스 생성 및 DOM 요소 참조 수집
  // ==========================================================================

  const sim = new RocketOBCSimulator();

  // 자주 갱신되는 화면 요소를 미리 캐싱해 성능 최적화
  const dom = {
    missionStateBadge: document.getElementById('mission-state-badge'),
    missionClock: document.getElementById('mission-clock'),
    headerDefendedCount: document.getElementById('header-defended-count'),
    btnOpenReport: document.getElementById('btn-open-report'),
    modeButtons: Array.from(document.querySelectorAll('.mode-btn')),
    modeDescription: document.getElementById('mode-description-text'),
    stateSteps: Array.from(document.querySelectorAll('#state-stepper .step-item')),

    // 왼쪽 패널: CPU-1, CPU-2, CPU-3 카드
    cpuCards: [1, 2, 3].map((id) => ({
      card: document.getElementById(`cpu-card-${id}`),
      status: document.getElementById(`cpu-status-${id}`),
      hbLed: document.getElementById(`cpu-hb-led-${id}`),
      hbText: document.getElementById(`cpu-hb-text-${id}`),
      angle: document.getElementById(`cpu-angle-${id}`),
      role: document.getElementById(`cpu-role-${id}`),
      progress: document.getElementById(`cpu-progress-${id}`),
      timer: document.getElementById(`cpu-timer-${id}`),
      chip: document.getElementById(`vote-chip-${id}`)
    })),

    // 왼쪽 패널: 다수결 투표 결과 & 안전 감시
    voterBox: document.getElementById('voter-box'),
    voterStatusBadge: document.getElementById('voter-status-badge'),
    voterAdoptedAngle: document.getElementById('voter-adopted-angle'),
    voterSummary: document.getElementById('voter-summary'),
    activeWarningPill: document.getElementById('active-warning-pill'),
    sensorStatusValue: document.getElementById('sensor-status-value'),
    limitTiltValue: document.getElementById('limit-tilt-value'),
    limitTempValue: document.getElementById('limit-temp-value'),
    limitRebootValue: document.getElementById('limit-reboot-value'),
    adaptiveMarginValue: document.getElementById('adaptive-margin-value'),

    // 가운데 패널: 텔레메트리 & 캔버스
    atmosphereZoneLabel: document.getElementById('atmosphere-zone-label'),
    teleAltitude: document.getElementById('tele-altitude'),
    teleVelocity: document.getElementById('tele-velocity'),
    teleTempCell: document.getElementById('tele-temp-cell'),
    teleTemp: document.getElementById('tele-temp'),
    teleTiltCell: document.getElementById('tele-tilt-cell'),
    teleTilt: document.getElementById('tele-tilt'),
    teleFuel: document.getElementById('tele-fuel'),
    fuelBarFill: document.getElementById('fuel-bar-fill'),
    canvasStage: document.getElementById('canvas-stage'),
    canvas: document.getElementById('rocket-canvas'),
    commandToast: document.getElementById('command-toast'),
    footerNozzleAngle: document.getElementById('footer-nozzle-angle'),
    footerThrottle: document.getElementById('footer-throttle'),

    // 오른쪽 패널: 제어 버튼, 고장 실험실, 블랙박스 로그
    btnLaunch: document.getElementById('btn-launch'),
    btnPause: document.getElementById('btn-pause'),
    btnReset: document.getElementById('btn-reset'),
    btnRadiation: document.getElementById('btn-fault-radiation'),
    btnFreeze: document.getElementById('btn-fault-freeze'),
    btnWind: document.getElementById('btn-fault-wind'),
    btnOverheat: document.getElementById('btn-fault-overheat'),
    btnCoolant: document.getElementById('btn-coolant'),
    coolantPill: document.getElementById('coolant-remaining-pill'),
    logContainer: document.getElementById('blackbox-log'),
    logCount: document.getElementById('log-count'),

    // 임무 종료 블랙박스 리포트 모달
    reportModal: document.getElementById('report-modal'),
    reportModeBadge: document.getElementById('report-mode-badge'),
    reportOutcomeBanner: document.getElementById('report-outcome-banner'),
    reportOutcomeHeadline: document.getElementById('report-outcome-headline'),
    reportOutcomeDetail: document.getElementById('report-outcome-detail'),
    reportFlightTime: document.getElementById('report-flight-time'),
    reportMaxAltitude: document.getElementById('report-max-altitude'),
    reportDefendedTotal: document.getElementById('report-defended-total'),
    reportMaxVelocity: document.getElementById('report-max-velocity'),
    reportBreakdown: document.getElementById('report-breakdown'),
    reportRecentLogs: document.getElementById('report-recent-logs'),
    btnCloseReportX: document.getElementById('btn-close-report-x'),
    btnCloseReport: document.getElementById('btn-close-report'),
    btnRetryMission: document.getElementById('btn-retry-mission')
  };

  let toastTimerId = null;
  let reportTimerId = null;
  let latestReport = null;

  // ==========================================================================
  // 2. Canvas 로켓 발사 & 대기권 변화 애니메이션 렌더러
  // ==========================================================================

  const ctx = dom.canvas.getContext('2d');
  let canvasWidth = 520;
  let canvasHeight = 460;

  // 우주 별자리 좌표 (한 번 생성하여 자연스럽게 반짝이도록 유지)
  const stars = Array.from({ length: 110 }, (_, i) => ({
    x: ((i * 73.13) % 100) / 100,
    y: ((i * 39.71 + 17) % 100) / 100,
    radius: 0.7 + (i % 3) * 0.55,
    twinkleSpeed: 1.5 + (i % 5) * 0.7,
    phase: i * 1.37
  }));

  // 구름 층 데이터 (대류권 비행 시 아래로 흐르는 속도감 연출)
  const clouds = Array.from({ length: 12 }, (_, i) => ({
    x: ((i * 29 + 11) % 92) / 100,
    y: ((i * 19 + 5) % 95) / 100,
    width: 65 + (i % 4) * 32,
    height: 22 + (i % 3) * 10,
    opacity: 0.16 + (i % 4) * 0.05
  }));

  // 화염·연기·냉각수 파티클 저장소
  const particles = [];

  /**
   * 캔버스 크기를 레티나/고해상도 디스플레이에 맞게 자동 조정
   */
  function resizeCanvas() {
    const rect = dom.canvasStage.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvasWidth = Math.max(300, Math.floor(rect.width));
    canvasHeight = Math.max(340, Math.floor(rect.height));

    dom.canvas.width = Math.floor(canvasWidth * dpr);
    dom.canvas.height = Math.floor(canvasHeight * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  // 두 RGB 색상을 비율 t(0~1)로 부드럽게 섞어주는 도우미 함수
  function lerpColor(c1, c2, t) {
    const clamped = Math.max(0, Math.min(1, t));
    const r = Math.round(c1[0] + (c2[0] - c1[0]) * clamped);
    const g = Math.round(c1[1] + (c2[1] - c1[1]) * clamped);
    const b = Math.round(c1[2] + (c2[2] - c1[2]) * clamped);
    return `rgb(${r}, ${g}, ${b})`;
  }

  /**
   * 고도에 따라 하늘 배경이 [푸른 하늘 -> 성층권 -> 별이 뜬 우주]로 자연스럽게 변화
   */
  function drawSkyAndSpace(snap, nowSec) {
    const alt = snap.altitude;

    // 3구간 하늘 색상 키프레임
    // 0m(대류권 낮 하늘) -> 22,000m(성층권 짙은 남색) -> 50,000m+(깊은 우주 흑암)
    const skyTopLow = [24, 96, 178];
    const skyBotLow = [125, 194, 240];

    const skyTopStrat = [9, 26, 68];
    const skyBotStrat = [28, 76, 148];

    const skyTopSpace = [3, 6, 15];
    const skyBotSpace = [9, 18, 38];

    let topColor;
    let botColor;

    if (alt < 22000) {
      const t = alt / 22000;
      topColor = lerpColor(skyTopLow, skyTopStrat, t);
      botColor = lerpColor(skyBotLow, skyBotStrat, t);
    } else {
      const t = Math.min(1, (alt - 22000) / 28000);
      topColor = lerpColor(skyTopStrat, skyTopSpace, t);
      botColor = lerpColor(skyBotStrat, skyBotSpace, t);
    }

    const grad = ctx.createLinearGradient(0, 0, 0, canvasHeight);
    grad.addColorStop(0, topColor);
    grad.addColorStop(1, botColor);
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, canvasWidth, canvasHeight);

    // 성층권 이상(고도 14,000미터 이상)부터 별빛이 서서히 드러남
    if (alt > 14000) {
      const starVisibility = Math.min(1, (alt - 14000) / 24000);
      stars.forEach((s) => {
        const twinkle = 0.55 + 0.45 * Math.sin(nowSec * s.twinkleSpeed + s.phase);
        ctx.fillStyle = `rgba(226, 240, 255, ${(starVisibility * twinkle).toFixed(3)})`;
        ctx.beginPath();
        ctx.arc(s.x * canvasWidth, s.y * canvasHeight * 0.85, s.radius, 0, Math.PI * 2);
        ctx.fill();
      });
    }

    // 우주 고도(34,000미터 이상)에서 멀어지는 푸른 지구 대기 곡선 표시
    if (alt > 34000) {
      const curveAlpha = Math.min(0.65, (alt - 34000) / 25000);
      const earthGrad = ctx.createRadialGradient(
        canvasWidth * 0.5,
        canvasHeight * 1.65,
        canvasHeight * 0.58,
        canvasWidth * 0.5,
        canvasHeight * 1.65,
        canvasHeight * 0.82
      );
      earthGrad.addColorStop(0, `rgba(56, 189, 248, ${curveAlpha * 0.7})`);
      earthGrad.addColorStop(0.55, `rgba(37, 99, 235, ${curveAlpha * 0.28})`);
      earthGrad.addColorStop(1, 'rgba(3, 6, 15, 0)');
      ctx.fillStyle = earthGrad;
      ctx.fillRect(0, canvasHeight * 0.58, canvasWidth, canvasHeight * 0.42);
    }

    // 대류권 구름 (고도 16,000미터 이하에서 상승 속도에 맞춰 아래로 흐름)
    if (alt < 16000) {
      const cloudFade = alt < 10000 ? 1 : 1 - (alt - 10000) / 6000;
      const scrollOffset = (alt * 0.22) % (canvasHeight + 120);
      clouds.forEach((c) => {
        const cy = (c.y * canvasHeight + scrollOffset) % (canvasHeight + 80) - 40;
        const cx = c.x * canvasWidth;
        ctx.fillStyle = `rgba(241, 245, 249, ${(c.opacity * cloudFade).toFixed(3)})`;
        ctx.beginPath();
        ctx.ellipse(cx, cy, c.width * 0.5, c.height * 0.5, 0, 0, Math.PI * 2);
        ctx.ellipse(cx - c.width * 0.25, cy + 4, c.width * 0.34, c.height * 0.42, 0, 0, Math.PI * 2);
        ctx.ellipse(cx + c.width * 0.25, cy + 4, c.width * 0.32, c.height * 0.4, 0, 0, Math.PI * 2);
        ctx.fill();
      });
    }
  }

  /**
   * 지상 발사대 및 엄빌리컬 타워 렌더링 (이륙 후 고도가 오르면 아래로 멀어짐)
   */
  function drawLaunchPad(snap) {
    if (snap.altitude > 450) return;

    const padDrop = snap.altitude * 1.4;
    const groundY = canvasHeight - 54 + padDrop;
    const centerX = canvasWidth * 0.5;

    // 지상 콘크리트 발사장
    ctx.fillStyle = '#1e293b';
    ctx.fillRect(0, groundY, canvasWidth, canvasHeight - groundY + 100);
    ctx.fillStyle = '#334155';
    ctx.fillRect(0, groundY, canvasWidth, 5);

    // 화염 배출구(Flame Trench)
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(centerX - 46, groundY + 4, 92, 22);

    // 발사대 지지 구조물
    ctx.fillStyle = '#475569';
    ctx.fillRect(centerX - 58, groundY - 12, 18, 16);
    ctx.fillRect(centerX + 40, groundY - 12, 18, 16);

    // 좌측 발사 타워(엄빌리컬 마스트)
    const towerX = centerX - 96;
    const towerTop = groundY - 196;
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 2;
    ctx.strokeRect(towerX, towerTop, 26, 196);

    // 타워 트러스 사선 보강재
    ctx.beginPath();
    for (let y = towerTop; y < groundY - 18; y += 22) {
      ctx.moveTo(towerX, y);
      ctx.lineTo(towerX + 26, y + 22);
      ctx.moveTo(towerX + 26, y);
      ctx.lineTo(towerX, y + 22);
    }
    ctx.stroke();

    // 타워 연결 암 (상승 중에는 뒤로 젖혀짐)
    const armRetracted = snap.state === MISSION_STATES.ASCENT || snap.altitude > 1;
    ctx.strokeStyle = '#94a3b8';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(towerX + 26, towerTop + 34);
    if (armRetracted) {
      ctx.lineTo(towerX + 44, towerTop + 14);
    } else {
      ctx.lineTo(centerX - 18, towerTop + 34);
    }
    ctx.stroke();
  }

  /**
   * 강한 돌풍 발생 시 가로지르는 바람 궤적 시각화
   */
  function drawWindGustEffect(snap, nowSec) {
    if (snap.gustVisualTimer <= 0) return;

    const alpha = Math.min(1, snap.gustVisualTimer / 1.4) * 0.65;
    const dir = snap.windDirection;

    ctx.save();
    ctx.strokeStyle = `rgba(186, 230, 253, ${alpha.toFixed(3)})`;
    ctx.lineWidth = 2;

    for (let i = 0; i < 8; i++) {
      const speed = 420 + (i % 3) * 140;
      const offset = (nowSec * speed + i * 110) % (canvasWidth + 180);
      const xStart = dir > 0 ? offset - 140 : canvasWidth - offset + 140;
      const y = 70 + i * ((canvasHeight - 140) / 8);
      const len = 75 + (i % 3) * 35;

      ctx.beginPath();
      ctx.moveTo(xStart, y);
      ctx.quadraticCurveTo(xStart + dir * len * 0.5, y - 6, xStart + dir * len, y);
      ctx.stroke();
    }

    // 돌풍 방향 배지 (낮 하늘과 우주 배경 모두에서 선명하게 보이도록 어두운 캡슐 배경 적용)
    const label = dir > 0 ? '강한 돌풍 →' : '← 강한 돌풍';
    const badgeW = 98;
    const badgeH = 24;
    const badgeX = canvasWidth * 0.5 - badgeW * 0.5;
    const badgeY = 42;
    ctx.fillStyle = `rgba(6, 11, 20, ${(alpha * 1.15).toFixed(3)})`;
    ctx.strokeStyle = `rgba(56, 189, 248, ${(alpha * 1.1).toFixed(3)})`;
    ctx.lineWidth = 1;
    roundRect(ctx, badgeX, badgeY, badgeW, badgeH, 12);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = `rgba(186, 230, 253, ${Math.min(1, alpha * 1.5).toFixed(3)})`;
    ctx.font = '700 11.5px "Noto Sans KR", sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, canvasWidth * 0.5, badgeY + badgeH * 0.5);
    ctx.restore();
  }

  /**
   * 로켓 본체, 좌우로 꺾이는 엔진 노즐, 화염, 과열/냉각수 효과, 1단 분리 연출
   */
  function drawRocketAssembly(snap, dt, nowSec) {
    const centerX = canvasWidth * 0.5;
    // 지상 대기 시 발사대 위에 안착, 이륙 후 화면 중앙에서 안정적으로 관제
    const groundPadCenterY = canvasHeight - 148;
    const flightCenterY = canvasHeight * 0.52;
    const liftBlend = Math.min(1, snap.altitude / 120);
    let rocketY = groundPadCenterY + (flightCenterY - groundPadCenterY) * liftBlend;

    // 엔진 점화·상승 중 미세한 진동(부드러운 추진력 체감)
    let shakeX = 0;
    let shakeY = 0;
    if (snap.state === MISSION_STATES.ASCENT && !snap.paused) {
      shakeX = (Math.random() - 0.5) * 1.4;
      shakeY = (Math.random() - 0.5) * 1.4;
    } else if (snap.state === MISSION_STATES.COUNTDOWN && snap.countdownRemaining < 0.8 && !snap.paused) {
      shakeX = (Math.random() - 0.5) * 1.0;
    }

    const tiltRad = (snap.tiltAngle * Math.PI) / 180;

    // 1) 수직 기준선 (0도 가이드라인) — 기울기 비교용
    ctx.save();
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.22)';
    ctx.setLineDash([4, 5]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(centerX, 34);
    ctx.lineTo(centerX, canvasHeight - 36);
    ctx.stroke();
    ctx.restore();

    // 2) 배기/냉각 파티클 업데이트 및 그리기
    updateAndDrawParticles(snap, dt, centerX + shakeX, rocketY + shakeY, tiltRad);

    // 3) 로켓 본체 변환 적용
    ctx.save();
    ctx.translate(centerX + shakeX, rocketY + shakeY);
    ctx.rotate(tiltRad);

    const isSeparated = snap.state === MISSION_STATES.STAGE_SEPARATION;
    const sepProgress = isSeparated ? Math.min(1, snap.stageSepAnimTime / 3.2) : 0;
    const upperOffset = -sepProgress * 46;
    const lowerOffset = sepProgress * 54;

    // ---- [상단: 2단 로켓 + 페이로드 페어링] ----
    ctx.save();
    ctx.translate(0, upperOffset);

    // 페어링(원뿔형 노즈콘)
    const bodyGrad = ctx.createLinearGradient(-15, 0, 15, 0);
    bodyGrad.addColorStop(0, '#cbd5e1');
    bodyGrad.addColorStop(0.45, '#f8fafc');
    bodyGrad.addColorStop(1, '#94a3b8');

    ctx.fillStyle = bodyGrad;
    ctx.beginPath();
    ctx.moveTo(0, -96);
    ctx.quadraticCurveTo(16, -72, 15, -48);
    ctx.lineTo(-15, -48);
    ctx.quadraticCurveTo(-16, -72, 0, -96);
    ctx.closePath();
    ctx.fill();

    // 2단 본체
    ctx.fillStyle = bodyGrad;
    ctx.fillRect(-15, -48, 30, 32);

    // 2단 장식 띠 (시안 포인트)
    ctx.fillStyle = '#0ea5e9';
    ctx.fillRect(-15, -44, 30, 4);

    // 1단 분리 후 2단 우주 엔진 점화 불꽃!
    if (isSeparated && sepProgress > 0.2) {
      ctx.fillStyle = '#334155';
      ctx.beginPath();
      ctx.moveTo(-7, -16);
      ctx.lineTo(7, -16);
      ctx.lineTo(10, -6);
      ctx.lineTo(-10, -6);
      ctx.closePath();
      ctx.fill();

      const upperFlicker = 18 + Math.sin(nowSec * 40) * 5;
      const uGrad = ctx.createLinearGradient(0, -6, 0, -6 + upperFlicker);
      uGrad.addColorStop(0, 'rgba(224, 242, 254, 0.95)');
      uGrad.addColorStop(0.5, 'rgba(56, 189, 248, 0.7)');
      uGrad.addColorStop(1, 'rgba(56, 189, 248, 0)');
      ctx.fillStyle = uGrad;
      ctx.beginPath();
      ctx.moveTo(-8, -6);
      ctx.lineTo(8, -6);
      ctx.lineTo(0, -6 + upperFlicker);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();

    // ---- [하단: 1단 부스터 본체 + 꺾이는 엔진 노즐] ----
    ctx.save();
    ctx.translate(0, lowerOffset);
    if (isSeparated) {
      ctx.rotate(sepProgress * 0.14);
    }

    // 인터스테이지(1단-2단 연결부 검은 띠)
    ctx.fillStyle = '#1e293b';
    ctx.fillRect(-15, -16, 30, 14);

    // 1단 주 추진체 동체
    ctx.fillStyle = bodyGrad;
    ctx.fillRect(-15, -2, 30, 74);

    // 상단 그리드 핀 (착륙/자세 안정용 날개)
    ctx.fillStyle = '#475569';
    ctx.fillRect(-21, -10, 6, 4);
    ctx.fillRect(15, -10, 6, 4);

    // 하단 접이식 착륙 다리 윤곽
    ctx.fillStyle = '#1e293b';
    ctx.beginPath();
    ctx.moveTo(-15, 42);
    ctx.lineTo(-19, 72);
    ctx.lineTo(-15, 72);
    ctx.closePath();
    ctx.fill();

    ctx.beginPath();
    ctx.moveTo(15, 42);
    ctx.lineTo(19, 72);
    ctx.lineTo(15, 72);
    ctx.closePath();
    ctx.fill();

    // 로켓 동체 중앙 식별 문자
    ctx.save();
    ctx.fillStyle = '#334155';
    ctx.font = '700 8px "JetBrains Mono", monospace';
    ctx.textAlign = 'center';
    ctx.fillText('OBC', 0, 26);
    ctx.fillText('3X', 0, 36);
    ctx.restore();

    // 연소실(엔진부) 과열 시 붉은 열기 발광
    if (snap.chamberTemp >= snap.mode.tempWarnLimit && snap.state === MISSION_STATES.ASCENT) {
      const heatPulse = 0.55 + 0.45 * Math.sin(nowSec * 14);
      const isCrit = snap.chamberTemp >= snap.mode.tempAbortLimit - 200;
      ctx.fillStyle = isCrit
        ? `rgba(239, 68, 68, ${(0.55 * heatPulse).toFixed(3)})`
        : `rgba(245, 158, 11, ${(0.45 * heatPulse).toFixed(3)})`;
      ctx.beginPath();
      ctx.arc(0, 72, 22, 0, Math.PI * 2);
      ctx.fill();
    }

    // ---- [좌우로 실제로 꺾이는 엔진 노즐 (Gimbal Nozzle) 및 화염] ----
    ctx.save();
    ctx.translate(0, 72); // 노즐 회전축 (짐벌 피벗)

    // 로켓이 오른쪽(+)으로 기울면 노즐은 왼쪽(-) 명령을 받아 배기 화염을 왼쪽으로 분사
    // (Canvas +Y 화염 벡터는 양수 회전 시 왼쪽(-X)으로 기울어지므로 부호를 반전)
    const visualNozzleRad = (-snap.actualNozzleAngle * 1.5 * Math.PI) / 180;
    ctx.rotate(visualNozzleRad);

    // 엔진 노즐 벨(Bell)
    const nozzleGrad = ctx.createLinearGradient(-10, 0, 10, 0);
    nozzleGrad.addColorStop(0, '#334155');
    nozzleGrad.addColorStop(0.5, '#64748b');
    nozzleGrad.addColorStop(1, '#1e293b');
    ctx.fillStyle = nozzleGrad;
    ctx.beginPath();
    ctx.moveTo(-7, 0);
    ctx.lineTo(7, 0);
    ctx.lineTo(12, 18);
    ctx.lineTo(-12, 18);
    ctx.closePath();
    ctx.fill();

    // 노즐 과열 시 벨 내부 붉은 빛
    if (snap.chamberTemp >= snap.mode.tempWarnLimit && snap.state === MISSION_STATES.ASCENT) {
      ctx.strokeStyle = '#ef4444';
      ctx.lineWidth = 1.6;
      ctx.stroke();
    }

    // 주 엔진 점화 화염 (상승 중 또는 카운트다운 점화 직전)
    const firing =
      (snap.state === MISSION_STATES.ASCENT && snap.throttle > 0) ||
      (snap.state === MISSION_STATES.COUNTDOWN && snap.countdownRemaining < 0.45);

    if (firing) {
      const power = snap.state === MISSION_STATES.COUNTDOWN ? 0.45 : snap.throttle;
      const flicker = 0.88 + Math.random() * 0.24;
      const flameLen = (74 + power * 42) * flicker;

      // 바깥쪽 오렌지-앰버 화염
      const outerGrad = ctx.createLinearGradient(0, 18, 0, 18 + flameLen);
      outerGrad.addColorStop(0, 'rgba(255, 237, 213, 0.96)');
      outerGrad.addColorStop(0.28, 'rgba(251, 146, 60, 0.92)');
      outerGrad.addColorStop(0.7, 'rgba(239, 68, 68, 0.55)');
      outerGrad.addColorStop(1, 'rgba(239, 68, 68, 0)');

      ctx.fillStyle = outerGrad;
      ctx.beginPath();
      ctx.moveTo(-11, 18);
      ctx.quadraticCurveTo(-15, 18 + flameLen * 0.38, 0, 18 + flameLen);
      ctx.quadraticCurveTo(15, 18 + flameLen * 0.38, 11, 18);
      ctx.closePath();
      ctx.fill();

      // 안쪽 고온 화이트-시안 코어 화염
      const coreLen = flameLen * 0.55;
      const innerGrad = ctx.createLinearGradient(0, 18, 0, 18 + coreLen);
      innerGrad.addColorStop(0, 'rgba(255, 255, 255, 0.98)');
      innerGrad.addColorStop(0.55, 'rgba(125, 211, 252, 0.85)');
      innerGrad.addColorStop(1, 'rgba(56, 189, 248, 0)');

      ctx.fillStyle = innerGrad;
      ctx.beginPath();
      ctx.moveTo(-5.5, 18);
      ctx.quadraticCurveTo(-7, 18 + coreLen * 0.5, 0, 18 + coreLen);
      ctx.quadraticCurveTo(7, 18 + coreLen * 0.5, 5.5, 18);
      ctx.closePath();
      ctx.fill();
    }

    // 노즐 중심 방향 안내선 (노즐이 어느 쪽으로 꺾였는지 시각적으로 강조)
    if (Math.abs(snap.actualNozzleAngle) > 0.6 && snap.state === MISSION_STATES.ASCENT) {
      ctx.strokeStyle = 'rgba(34, 211, 238, 0.78)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(0, 18);
      ctx.lineTo(0, 44);
      ctx.stroke();
    }

    ctx.restore(); // 노즐 회전 복원

    // 비상 냉각수 분사 시각 효과 (엔진 좌우에서 냉각 미스트 분출)
    if (snap.coolantSprayTimer > 0) {
      const coolAlpha = Math.min(1, snap.coolantSprayTimer / 1.2) * 0.75;
      ctx.fillStyle = `rgba(125, 211, 252, ${coolAlpha.toFixed(3)})`;
      for (let i = 0; i < 6; i++) {
        const spread = 16 + ((nowSec * 90 + i * 11) % 34);
        const drop = 66 + (i % 3) * 8;
        ctx.beginPath();
        ctx.arc(-spread, drop, 3 + (i % 3), 0, Math.PI * 2);
        ctx.arc(spread, drop, 3 + (i % 3), 0, Math.PI * 2);
        ctx.fill();
      }
    }

    ctx.restore(); // 1단 복원
    ctx.restore(); // 로켓 본체 회전 복원
  }

  /**
   * 이륙 연기 및 엔진 배기 파티클 갱신
   */
  function updateAndDrawParticles(snap, dt, rx, ry, tiltRad) {
    const activeEngine =
      !snap.paused &&
      ((snap.state === MISSION_STATES.ASCENT && snap.throttle > 0) ||
        (snap.state === MISSION_STATES.COUNTDOWN && snap.countdownRemaining < 0.5));

    if (activeEngine) {
      const nozzleWorldX = rx - Math.sin(tiltRad) * 90;
      const nozzleWorldY = ry + Math.cos(tiltRad) * 90;
      const count = snap.altitude < 220 ? 3 : 2;
      for (let i = 0; i < count; i++) {
        // drawRocketAssembly의 visualNozzleRad = (-actualNozzleAngle * 1.5)와 동일한 월드 분사각
        const totalAngle = tiltRad - (snap.actualNozzleAngle * 1.5 * Math.PI) / 180;
        const speed = 120 + Math.random() * 90;
        particles.push({
          x: nozzleWorldX + (Math.random() - 0.5) * 10,
          y: nozzleWorldY + (Math.random() - 0.5) * 6,
          vx: -Math.sin(totalAngle) * speed + (Math.random() - 0.5) * (snap.altitude < 180 ? 85 : 22),
          vy: Math.cos(totalAngle) * speed * (snap.altitude < 120 ? 0.35 : 1),
          life: 0.45 + Math.random() * 0.45,
          maxLife: 0.9,
          radius: snap.altitude < 220 ? 8 + Math.random() * 10 : 4 + Math.random() * 5,
          isSmoke: snap.altitude < 250
        });
      }
    }

    // 파티클 이동 및 그리기
    for (let i = particles.length - 1; i >= 0; i--) {
      const p = particles[i];
      if (!snap.paused) {
        p.x += p.vx * dt;
        p.y += p.vy * dt;
        p.life -= dt;
        p.radius += dt * (p.isSmoke ? 16 : 6);
      }

      if (p.life <= 0) {
        particles.splice(i, 1);
        continue;
      }

      const ratio = p.life / p.maxLife;
      ctx.fillStyle = p.isSmoke
        ? `rgba(226, 232, 240, ${(ratio * 0.36).toFixed(3)})`
        : `rgba(251, 191, 36, ${(ratio * 0.28).toFixed(3)})`;
      ctx.beginPath();
      ctx.arc(p.x, p.y, p.radius, 0, Math.PI * 2);
      ctx.fill();
    }

    if (particles.length > 130) {
      particles.splice(0, particles.length - 130);
    }
  }

  /**
   * Canvas 내장 HUD 계기 (우측 고도 사다리, 자세 각도 표기, 카운트다운/종료 오버레이)
   */
  function drawCanvasHud(snap) {
    // 1) 좌측 상단 실시간 자세/노즐 미니 HUD
    const tiltAbs = Math.abs(snap.tiltAngle);
    let tiltColor = '#34d399';
    if (tiltAbs >= snap.effectiveTiltAbort - 3) tiltColor = '#f87171';
    else if (tiltAbs >= snap.mode.tiltWarnLimit) tiltColor = '#fbbf24';

    ctx.save();
    ctx.fillStyle = 'rgba(6, 11, 20, 0.72)';
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.22)';
    ctx.lineWidth = 1;
    roundRect(ctx, 12, 12, 146, 56, 8);
    ctx.fill();
    ctx.stroke();

    ctx.font = '600 11px "Noto Sans KR", sans-serif';
    ctx.fillStyle = '#94a3b8';
    ctx.fillText('기울기', 22, 32);
    ctx.fillText('노즐 꺾임', 22, 54);

    ctx.font = '700 12.5px "JetBrains Mono", monospace';
    ctx.textAlign = 'right';
    ctx.fillStyle = tiltColor;
    const tiltSign = snap.tiltAngle > 0.05 ? '+' : '';
    ctx.fillText(`${tiltSign}${snap.tiltAngle.toFixed(1)} 도`, 148, 32);

    ctx.fillStyle = '#22d3ee';
    const nozSign = snap.actualNozzleAngle > 0.05 ? '+' : '';
    ctx.fillText(`${nozSign}${snap.actualNozzleAngle.toFixed(1)} 도`, 148, 54);
    ctx.restore();

    // 2) 우측 수직 고도 진행 바 (0 ~ 70,000 미터)
    const barX = canvasWidth - 26;
    const barTop = 30;
    const barBottom = canvasHeight - 34;
    const barHeight = barBottom - barTop;
    const progress = Math.min(1, snap.altitude / snap.targetAltitude);

    ctx.save();
    ctx.fillStyle = 'rgba(6, 11, 20, 0.65)';
    roundRect(ctx, barX - 4, barTop - 4, 12, barHeight + 8, 6);
    ctx.fill();

    // 채워진 고도 트랙
    const fillH = Math.max(4, barHeight * progress);
    const barGrad = ctx.createLinearGradient(0, barBottom, 0, barTop);
    barGrad.addColorStop(0, '#38bdf8');
    barGrad.addColorStop(0.5, '#22d3ee');
    barGrad.addColorStop(1, '#10b981');
    ctx.fillStyle = barGrad;
    roundRect(ctx, barX - 2, barBottom - fillH, 8, fillH, 4);
    ctx.fill();

    // 대기권 구간 눈금 라벨
    const markers = [
      { ratio: 1.0, label: '1단 분리' },
      { ratio: 0.52, label: '우주' },
      { ratio: 0.18, label: '성층권' },
      { ratio: 0.0, label: '지상' }
    ];
    ctx.font = '600 10px "Noto Sans KR", sans-serif';
    ctx.fillStyle = 'rgba(226, 232, 240, 0.78)';
    ctx.textAlign = 'right';
    markers.forEach((m) => {
      const y = barBottom - barHeight * m.ratio;
      ctx.fillText(m.label, barX - 10, y + 3);
    });
    ctx.restore();

    // 3) 카운트다운 대형 중앙 숫자 오버레이
    if (snap.state === MISSION_STATES.COUNTDOWN) {
      const countText =
        snap.countdownRemaining > 0.35 ? `T-${Math.ceil(snap.countdownRemaining)}` : '점화!';
      ctx.save();
      ctx.fillStyle = 'rgba(6, 11, 20, 0.72)';
      ctx.beginPath();
      ctx.arc(canvasWidth * 0.5, canvasHeight * 0.25, 44, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#22d3ee';
      ctx.lineWidth = 2.5;
      ctx.stroke();

      ctx.fillStyle = '#f8fafc';
      ctx.font = '800 28px "JetBrains Mono", "Noto Sans KR", sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(countText, canvasWidth * 0.5, canvasHeight * 0.25);
      ctx.restore();
    }

    // 4) 임무 종료 중앙 배너 (1단 분리 완료 / 비상정지)
    if (
      snap.state === MISSION_STATES.EMERGENCY_ABORT ||
      snap.state === MISSION_STATES.STAGE_SEPARATION
    ) {
      const isSuccess = snap.state === MISSION_STATES.STAGE_SEPARATION;
      const text = isSuccess ? '🎉 1단 분리 완료 · 임무 성공' : '🚨 엔진 차단 · 안전 비상정지';
      ctx.save();
      const boxW = 270;
      const boxH = 42;
      const bx = (canvasWidth - boxW) * 0.5;
      const by = 22;
      ctx.fillStyle = isSuccess ? 'rgba(6, 78, 59, 0.88)' : 'rgba(127, 29, 29, 0.9)';
      ctx.strokeStyle = isSuccess ? '#34d399' : '#f87171';
      ctx.lineWidth = 1.5;
      roundRect(ctx, bx, by, boxW, boxH, 10);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#f8fafc';
      ctx.font = '700 14px "Noto Sans KR", sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(text, canvasWidth * 0.5, by + boxH * 0.5);
      ctx.restore();
    }
  }

  // 둥근 사각형 그리기 호환 도우미 함수
  function roundRect(context, x, y, w, h, r) {
    context.beginPath();
    context.moveTo(x + r, y);
    context.arcTo(x + w, y, x + w, y + h, r);
    context.arcTo(x + w, y + h, x, y + h, r);
    context.arcTo(x, y + h, x, y, r);
    context.arcTo(x, y, x + w, y, r);
    context.closePath();
  }

  // ==========================================================================
  // 3. DOM 화면 업데이트 (CPU 3대, 투표 결과, 텔레메트리, 상태 단계)
  // ==========================================================================

  function renderUI(snap) {
    // 1) 상단 헤더 배지 & 비행 시간
    dom.missionStateBadge.textContent = snap.state;
    dom.missionStateBadge.className = `status-badge ${getMissionBadgeClass(snap.state)}`;
    dom.missionClock.textContent = `${snap.missionTime.toFixed(1)} 초`;
    dom.headerDefendedCount.textContent = `${snap.stats.faultsDefended} 회`;
    dom.btnOpenReport.classList.toggle('hidden', !snap.missionEnded);

    // 비행 중(발사대기 이외) 철학 모드 변경 잠금 UI 동기화
    const modeLocked = snap.state !== MISSION_STATES.PAD_IDLE;
    dom.modeButtons.forEach((b) => {
      const active = b.dataset.mode === snap.mode.id;
      b.classList.toggle('active', active);
      b.classList.toggle('locked', modeLocked && !active);
      b.setAttribute('aria-selected', String(active));
      b.setAttribute('aria-disabled', String(modeLocked));
    });
    dom.modeDescription.textContent = snap.mode.description;

    // 2) 상태 머신 진행줄 업데이트
    const order = [
      MISSION_STATES.PAD_IDLE,
      MISSION_STATES.COUNTDOWN,
      MISSION_STATES.ASCENT,
      MISSION_STATES.STAGE_SEPARATION
    ];
    const currentIdx = order.indexOf(snap.state);

    dom.stateSteps.forEach((el) => {
      const stepName = el.dataset.step;
      el.classList.remove('active', 'completed');
      if (snap.state === MISSION_STATES.EMERGENCY_ABORT) {
        if (stepName === MISSION_STATES.EMERGENCY_ABORT) {
          el.classList.add('active');
        }
      } else {
        const idx = order.indexOf(stepName);
        if (idx === currentIdx) el.classList.add('active');
        else if (idx !== -1 && idx < currentIdx) el.classList.add('completed');
      }
    });

    // 3) 왼쪽 패널: CPU-1, CPU-2, CPU-3 카드 상태 갱신
    snap.cpus.forEach((cpu, idx) => {
      const view = dom.cpuCards[idx];
      view.card.dataset.status = cpu.status;
      view.status.textContent = cpu.status;
      view.status.className = `cpu-badge ${getCpuBadgeClass(cpu.status)}`;

      // 심장박동 깜빡임 표시
      view.hbLed.classList.remove('alive', 'beat', 'dead', 'rebooting');
      if (cpu.status === CPU_STATUS.FROZEN) {
        view.hbLed.classList.add('dead');
        view.hbText.textContent = '심장박동 끊김';
      } else if (cpu.status === CPU_STATUS.REBOOTING) {
        view.hbLed.classList.add('rebooting');
        view.hbText.textContent = '재부팅 진행중';
      } else {
        view.hbLed.classList.add('alive');
        if (cpu.heartbeatPulse) view.hbLed.classList.add('beat');
        view.hbText.textContent = `심장박동 ${cpu.heartbeatCount}`;
      }

      // 계산한 노즐 각도
      if (cpu.computedAngle === null) {
        view.angle.textContent = cpu.status === CPU_STATUS.FROZEN ? '응답 없음' : '복구 중...';
      } else {
        const sign = cpu.computedAngle > 0.05 ? '+' : '';
        view.angle.textContent = `${sign}${cpu.computedAngle.toFixed(1)} 도`;
      }

      view.role.textContent = cpu.lastVoteRole;

      // 하단 워치독/재부팅 진행 바
      if (cpu.status === CPU_STATUS.REBOOTING) {
        const pct = Math.max(0, Math.min(100, ((cpu.rebootTotal - cpu.rebootRemaining) / cpu.rebootTotal) * 100));
        view.progress.style.width = `${pct.toFixed(0)}%`;
        view.progress.style.background = '#f59e0b';
        view.timer.textContent = `복구까지 ${Math.max(0, cpu.rebootRemaining).toFixed(1)}초`;
      } else if (cpu.status === CPU_STATUS.FROZEN) {
        const pct = Math.min(100, (cpu.watchdogSilentTime / cpu.watchdogTimeout) * 100);
        view.progress.style.width = `${pct.toFixed(0)}%`;
        view.progress.style.background = '#ef4444';
        view.timer.textContent = `워치독 ${cpu.watchdogSilentTime.toFixed(1)}/${cpu.watchdogTimeout}초`;
      } else if (cpu.status === CPU_STATUS.RADIATION_FAULT) {
        view.progress.style.width = '100%';
        view.progress.style.background = '#ef4444';
        view.timer.textContent = '이상치 자동 격리';
      } else {
        view.progress.style.width = '100%';
        view.progress.style.background = '#10b981';
        view.timer.textContent = '워치독 정상';
      }

      // 투표 칩 상태
      view.chip.classList.remove('agreed', 'isolated', 'offline');
      if (snap.lastVote.agreedCpus.includes(cpu.name)) {
        view.chip.classList.add('agreed');
      } else if (cpu.status === CPU_STATUS.RADIATION_FAULT) {
        view.chip.classList.add('isolated');
      } else {
        view.chip.classList.add('offline');
      }
    });

    // 4) 최종 다수결 투표 채택 결과 박스
    dom.voterBox.dataset.level = snap.lastVote.level;
    dom.voterStatusBadge.textContent = snap.lastVote.status;
    dom.voterStatusBadge.className = `status-badge ${
      snap.lastVote.level === 'normal'
        ? 'badge-normal'
        : snap.lastVote.level === 'warning'
        ? 'badge-warning'
        : 'badge-danger'
    }`;
    const adoptedSign = snap.lastVote.adoptedAngle > 0.05 ? '+' : '';
    dom.voterAdoptedAngle.textContent = `${adoptedSign}${snap.lastVote.adoptedAngle.toFixed(1)} 도`;
    dom.voterSummary.textContent = snap.lastVote.summary;

    // 5) 안전 감시 & 센서 이중화 상태
    const warnCount = snap.activeWarnings.length;
    const isAero = snap.mode.multiWarningAbortCount < Infinity;
    dom.activeWarningPill.textContent = isAero
      ? `활성 경고 ${warnCount} / ${snap.mode.multiWarningAbortCount}건`
      : `활성 경고 ${warnCount}건`;
    dom.activeWarningPill.className = 'warning-pill';
    if (warnCount >= 2 || (isAero && warnCount >= 1)) {
      dom.activeWarningPill.classList.add(warnCount >= 2 ? 'danger' : 'warn');
    } else if (warnCount === 1) {
      dom.activeWarningPill.classList.add('warn');
    }

    if (snap.primarySensorHealth === '정상') {
      dom.sensorStatusValue.innerHTML =
        '<span class="inline-dot dot-normal"></span>주 센서 정상 (예비 센서 대기)';
    } else {
      dom.sensorStatusValue.innerHTML =
        '<span class="inline-dot dot-warn"></span>예비 센서 전환 운용중 (주 센서 격리)';
    }

    dom.limitTiltValue.textContent = `경고 ${snap.mode.tiltWarnLimit}도 / 중단 ${Math.round(snap.effectiveTiltAbort)}도`;
    dom.limitTempValue.textContent = `경고 ${snap.mode.tempWarnLimit.toLocaleString()} / 중단 ${snap.effectiveTempAbort.toLocaleString()} 섭씨`;
    dom.limitRebootValue.textContent = `격리 후 ${snap.mode.rebootDuration.toFixed(1)}초 자동 재부팅`;
    dom.adaptiveMarginValue.textContent = snap.mode.adaptiveSafetyMargin
      ? snap.adaptiveMarginNote
      : `고정 안전 기준 (출력 ${Math.round(snap.throttle * 100)}%)`;

    // 6) 가운데 패널 상단 텔레메트리 (한국어 단위 표기)
    dom.atmosphereZoneLabel.textContent = getAtmosphereLabel(snap.altitude, snap.state);
    dom.teleAltitude.innerHTML = `${Math.round(snap.altitude).toLocaleString()} <small>미터</small>`;
    dom.teleVelocity.innerHTML = `${Math.round(snap.velocity).toLocaleString()} <small>초속 미터</small>`;
    dom.teleTemp.innerHTML = `${Math.round(snap.chamberTemp).toLocaleString()} <small>섭씨</small>`;

    const tiltTextSign = snap.tiltAngle > 0.05 ? '+' : '';
    dom.teleTilt.innerHTML = `${tiltTextSign}${snap.tiltAngle.toFixed(1)} <small>도</small>`;
    dom.teleFuel.innerHTML = `${Math.round(snap.fuel)} <small>%</small>`;
    dom.fuelBarFill.style.width = `${Math.max(0, Math.min(100, snap.fuel)).toFixed(1)}%`;
    dom.fuelBarFill.style.background =
      snap.fuel < 15 ? '#ef4444' : snap.fuel < 35 ? '#f59e0b' : '#22d3ee';

    // 온도 및 기울기 경고/위험 색상 강조
    dom.teleTempCell.classList.remove('level-warn', 'level-danger');
    if (snap.chamberTemp >= snap.effectiveTempAbort - 180) {
      dom.teleTempCell.classList.add('level-danger');
    } else if (snap.chamberTemp >= snap.mode.tempWarnLimit) {
      dom.teleTempCell.classList.add('level-warn');
    }

    dom.teleTiltCell.classList.remove('level-warn', 'level-danger');
    const absTilt = Math.abs(snap.tiltAngle);
    if (absTilt >= snap.effectiveTiltAbort - 3) {
      dom.teleTiltCell.classList.add('level-danger');
    } else if (absTilt >= snap.mode.tiltWarnLimit) {
      dom.teleTiltCell.classList.add('level-warn');
    }

    // 하단 노즐·출력 보조 바
    const actualNozSign = snap.actualNozzleAngle > 0.05 ? '+' : '';
    dom.footerNozzleAngle.textContent = `${actualNozSign}${snap.actualNozzleAngle.toFixed(1)} 도`;
    dom.footerThrottle.textContent = `${Math.round(snap.throttle * 100)} %`;

    // 7) 오른쪽 패널 버튼 상태 (일시정지 텍스트, 냉각수 잔량 및 긴급 강조)
    dom.btnPause.textContent = snap.paused ? '▶️ 재개' : '⏸️ 일시정지';
    dom.btnLaunch.classList.toggle('launch-active', snap.state === MISSION_STATES.ASCENT);
    dom.coolantPill.textContent = `잔량 ${snap.coolantRemaining} %`;
    dom.btnCoolant.classList.toggle(
      'urgent',
      snap.state === MISSION_STATES.ASCENT &&
        (snap.overheatActive || snap.chamberTemp >= snap.mode.tempWarnLimit) &&
        snap.coolantRemaining > 0
    );
  }

  function getMissionBadgeClass(state) {
    switch (state) {
      case MISSION_STATES.PAD_IDLE:
        return 'badge-idle';
      case MISSION_STATES.COUNTDOWN:
        return 'badge-warning';
      case MISSION_STATES.ASCENT:
        return 'badge-active';
      case MISSION_STATES.STAGE_SEPARATION:
        return 'badge-normal';
      case MISSION_STATES.EMERGENCY_ABORT:
        return 'badge-danger';
      default:
        return 'badge-idle';
    }
  }

  function getCpuBadgeClass(status) {
    switch (status) {
      case CPU_STATUS.NORMAL:
        return 'badge-normal';
      case CPU_STATUS.REBOOTING:
        return 'badge-warning';
      case CPU_STATUS.RADIATION_FAULT:
      case CPU_STATUS.FROZEN:
        return 'badge-danger';
      default:
        return 'badge-idle';
    }
  }

  function getAtmosphereLabel(altitude, state) {
    if (state === MISSION_STATES.PAD_IDLE || state === MISSION_STATES.COUNTDOWN) {
      return '지상 발사대';
    }
    if (altitude < 12000) return '대류권 (푸른 하늘)';
    if (altitude < 34000) return '성층권 (고고도 대기)';
    return '우주 공간 (저궤도 경계)';
  }

  // ==========================================================================
  // 4. 실시간 블랙박스 로그 & 상태 차단 알림 토스트 & 임무 리포트 팝업
  // ==========================================================================

  function appendLogEntry(entry) {
    const row = document.createElement('div');
    row.className = `log-entry cat-${entry.category}`;

    const timeSpan = document.createElement('span');
    timeSpan.className = 'log-time mono';
    timeSpan.textContent = `[${entry.time}]`;

    const catSpan = document.createElement('span');
    catSpan.className = 'log-cat';
    catSpan.textContent = entry.category;

    const msgSpan = document.createElement('span');
    msgSpan.className = 'log-msg';
    msgSpan.textContent = entry.message;

    row.append(timeSpan, catSpan, msgSpan);
    dom.logContainer.appendChild(row);

    // DOM 노드 과다 누적 방지
    while (dom.logContainer.children.length > 140) {
      dom.logContainer.removeChild(dom.logContainer.firstChild);
    }

    dom.logCount.textContent = `${sim.logs.length} 건`;
    dom.logContainer.scrollTop = dom.logContainer.scrollHeight;
  }

  function rebuildLogList() {
    dom.logContainer.innerHTML = '';
    sim.logs.forEach((entry) => appendLogEntry(entry));
  }

  function showBlockedToast(message) {
    dom.commandToast.textContent = `⛔ 상태 머신 보호: ${message}`;
    dom.commandToast.classList.remove('hidden');

    if (toastTimerId) clearTimeout(toastTimerId);
    toastTimerId = setTimeout(() => {
      dom.commandToast.classList.add('hidden');
    }, 3200);
  }

  function openReportModal(report) {
    if (!report) return;
    latestReport = report;

    const isSuccess = report.outcome === 'SUCCESS';
    dom.reportModeBadge.textContent = `${report.mode.name} (${report.mode.badge})`;
    dom.reportOutcomeBanner.className = `report-outcome-banner ${isSuccess ? 'success' : 'abort'}`;
    dom.reportOutcomeHeadline.textContent = isSuccess
      ? `🎉 임무 성공 — ${report.reason}`
      : `🚨 안전 비상정지 — ${report.reason}`;
    dom.reportOutcomeDetail.textContent = report.detail;

    dom.reportFlightTime.textContent = `${report.flightTime.toFixed(1)} 초`;
    dom.reportMaxAltitude.textContent = `${report.maxAltitude.toLocaleString()} 미터`;
    dom.reportDefendedTotal.textContent = `${report.stats.faultsDefended} 회`;
    dom.reportMaxVelocity.textContent = `${report.maxVelocity.toLocaleString()} 초속 미터`;

    // 세부 고장 방어 내역 배지 생성
    const breakdownItems = [
      { label: '방사선 다수결 방어', value: `${report.stats.radiationDefended}회` },
      { label: '워치독 먹통 복구', value: `${report.stats.watchdogDefended}회` },
      { label: '돌풍 수직 회복', value: `${report.stats.gustRecovered}회` },
      { label: '비상 냉각 진압', value: `${report.stats.coolantDefended}회` },
      { label: '예비 센서 전환', value: `${report.stats.sensorSwitchCount}회` },
      { label: '잘못된 명령 차단', value: `${report.stats.blockedCommands}회` }
    ];

    dom.reportBreakdown.innerHTML = '';
    breakdownItems.forEach((item) => {
      const pill = document.createElement('span');
      pill.className = 'breakdown-pill';
      pill.innerHTML = `${item.label} <strong class="mono">${item.value}</strong>`;
      dom.reportBreakdown.appendChild(pill);
    });

    // 마지막 주요 블랙박스 기록 6건 표시
    dom.reportRecentLogs.innerHTML = '';
    report.recentLogs.forEach((entry) => {
      const li = document.createElement('li');
      const timeEl = document.createElement('span');
      timeEl.className = 'mono';
      timeEl.textContent = `[${entry.time}]`;
      li.append(timeEl, document.createTextNode(`${entry.category} · ${entry.message}`));
      dom.reportRecentLogs.appendChild(li);
    });

    dom.reportModal.classList.remove('hidden');
  }

  function closeReportModal() {
    dom.reportModal.classList.add('hidden');
  }

  // ==========================================================================
  // 5. 이벤트 구독 및 사용자 버튼 바인딩
  // ==========================================================================

  // 시뮬레이터 -> UI 이벤트 연결
  sim.on('log', (entry) => {
    appendLogEntry(entry);
  });

  sim.on('blockedCommand', ({ message }) => {
    showBlockedToast(message);
  });

  sim.on('missionEnd', (report) => {
    latestReport = report;
    if (reportTimerId) clearTimeout(reportTimerId);
    // 1단 분리 또는 엔진 차단 애니메이션을 잠시 보여준 뒤 블랙박스 리포트 팝업 표시
    reportTimerId = setTimeout(() => {
      openReportModal(report);
    }, 900);
  });

  // 회사별 철학 비교 모드 버튼
  dom.modeButtons.forEach((btn) => {
    btn.addEventListener('click', () => {
      const targetMode = btn.dataset.mode;
      if (!PHILOSOPHY_MODES[targetMode]) return;

      if (!sim.setMode(targetMode)) return;
      dom.modeButtons.forEach((b) => {
        const active = b.dataset.mode === targetMode;
        b.classList.toggle('active', active);
        b.setAttribute('aria-selected', String(active));
      });
      dom.modeDescription.textContent = PHILOSOPHY_MODES[targetMode].description;
    });
  });

  // 기본 비행 제어 버튼
  dom.btnLaunch.addEventListener('click', () => {
    sim.startLaunch();
  });

  dom.btnPause.addEventListener('click', () => {
    sim.togglePause();
  });

  function performReset() {
    if (reportTimerId) {
      clearTimeout(reportTimerId);
      reportTimerId = null;
    }
    latestReport = null;
    particles.length = 0;
    closeReportModal();
    sim.reset();
    rebuildLogList();
  }

  dom.btnReset.addEventListener('click', performReset);

  // 고장 주입 실험 버튼 4종 + 비상 냉각수
  dom.btnRadiation.addEventListener('click', () => sim.injectRadiationFault());
  dom.btnFreeze.addEventListener('click', () => sim.injectCpuFreeze());
  dom.btnWind.addEventListener('click', () => sim.injectWindGust());
  dom.btnOverheat.addEventListener('click', () => sim.injectOverheat());
  dom.btnCoolant.addEventListener('click', () => sim.activateCoolant());

  // 블랙박스 리포트 모달 제어
  dom.btnOpenReport.addEventListener('click', () => openReportModal(latestReport));
  dom.btnCloseReportX.addEventListener('click', closeReportModal);
  dom.btnCloseReport.addEventListener('click', closeReportModal);
  dom.btnRetryMission.addEventListener('click', performReset);
  dom.reportModal.addEventListener('click', (event) => {
    if (event.target === dom.reportModal) closeReportModal();
  });

  // ==========================================================================
  // 6. 초기화 및 60FPS 메인 렌더링 루프 시작
  // ==========================================================================

  // 창 크기 변화에 맞춰 캔버스 해상도 자동 맞춤
  resizeCanvas();
  if (typeof ResizeObserver !== 'undefined') {
    const observer = new ResizeObserver(() => resizeCanvas());
    observer.observe(dom.canvasStage);
  } else {
    window.addEventListener('resize', resizeCanvas);
  }

  // 초기 로그 표시
  rebuildLogList();

  let lastFrameTime = performance.now();

  function mainLoop(now) {
    const dt = (now - lastFrameTime) / 1000;
    lastFrameTime = now;

    // 1) 비행 컴퓨터 및 물리 엔진 1스텝 진행
    sim.step(dt);

    // 2) 최신 상태 스냅샷 가져오기
    const snap = sim.getSnapshot();
    const nowSec = now / 1000;

    // 3) Canvas 애니메이션 그리기
    drawSkyAndSpace(snap, nowSec);
    drawLaunchPad(snap);
    drawWindGustEffect(snap, nowSec);
    drawRocketAssembly(snap, Math.min(dt, 0.05), nowSec);
    drawCanvasHud(snap);

    // 4) DOM 계기판 및 CPU 상태 업데이트
    renderUI(snap);

    requestAnimationFrame(mainLoop);
  }

  requestAnimationFrame(mainLoop);
})();
