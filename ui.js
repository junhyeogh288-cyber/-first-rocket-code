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

/**
 * ============================================================================
 * 통합 관제실 3개 탭 전환 & 스토크(8추력기) / 수심(SOOSIM-V1) 리플레이 렌더러
 * ============================================================================
 * Rust 비행 소프트웨어(stoke_rust_fsw)가 생성한 stoke_replay_data.js를
 * 전역 변수(window.STOKE_REPLAY_DATA)로 직접 읽어오므로,
 * 내 컴퓨터에서 index.html을 바로 더블클릭(file://)해도 CORS 오류 없이 동작합니다.
 */
(function () {
  'use strict';

  const tabButtons = Array.from(document.querySelectorAll('.global-tab-btn'));
  const views = {
    obc: document.getElementById('view-obc'),
    stoke: document.getElementById('view-stoke'),
    soosim: document.getElementById('view-soosim')
  };

  if (tabButtons.length === 0 || !views.stoke || !views.soosim) {
    return;
  }

  let activeTab = 'obc';
  const replayData = window.STOKE_REPLAY_DATA || null;

  // 공통 캔버스 HiDPI 리사이즈 도우미
  function fitCanvas(wrapEl, canvasEl, minW, minH) {
    if (!wrapEl || !canvasEl) return { ctx: null, w: 0, h: 0 };
    const rect = wrapEl.getBoundingClientRect();
    const w = Math.max(minW, Math.floor(rect.width));
    const h = Math.max(minH, Math.floor(rect.height));
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvasEl.width !== Math.floor(w * dpr) || canvasEl.height !== Math.floor(h * dpr)) {
      canvasEl.width = Math.floor(w * dpr);
      canvasEl.height = Math.floor(h * dpr);
    }
    const ctx = canvasEl.getContext('2d');
    if (ctx) {
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    return { ctx, w, h };
  }

  function setChannelPill(el, labelText, prefix) {
    if (!el) return;
    const text = labelText || '주 센서';
    el.textContent = prefix ? `${prefix}: ${text}` : text;
    el.classList.toggle('is-backup', text.includes('예비'));
  }

  function stateBadgeClass(stateLabel) {
    const s = stateLabel || '';
    if (s.includes('비상') || s.includes('차단')) return 'status-badge badge-danger';
    if (s.includes('감속') || s.includes('절약')) return 'status-badge badge-warn';
    if (s.includes('완료') || s.includes('정상 추진')) return 'status-badge badge-ok';
    if (s.includes('착륙연소') || s.includes('점화')) return 'status-badge badge-warn';
    return 'status-badge badge-idle';
  }

  function buildEventLog(container, countEl, steps, upToIndex, emptyMessage) {
    if (!container) return;
    const rows = [];
    for (let i = 0; i <= upToIndex && i < steps.length; i++) {
      const st = steps[i];
      if (!st || !Array.isArray(st.events)) continue;
      for (const msg of st.events) {
        rows.push({
          step: st.step,
          timeSec: st.timeSec,
          msg,
          level:
            msg.includes('비상') || msg.includes('차단') || msg.includes('고장 격리') || msg.includes('퀜치')
              ? 'log-error'
              : msg.includes('절약') || msg.includes('감속') || msg.includes('자동 전환') || msg.includes('돌풍') || msg.includes('누설')
                ? 'log-warn'
                : msg.includes('완료') || msg.includes('복귀')
                  ? 'log-ok'
                  : 'log-info'
        });
      }
    }
    if (countEl) countEl.textContent = `${rows.length} 건`;
    container.innerHTML = '';
    if (rows.length === 0) {
      const div = document.createElement('div');
      div.className = 'log-entry log-info';
      div.textContent = emptyMessage;
      container.appendChild(div);
      return;
    }
    for (let i = rows.length - 1; i >= 0; i--) {
      const r = rows[i];
      const div = document.createElement('div');
      div.className = `log-entry ${r.level}`;
      const timeSpan = document.createElement('span');
      timeSpan.className = 'log-time mono';
      timeSpan.textContent = `[${String(r.step).padStart(2, '0')}단계 · ${r.timeSec.toFixed(1)}초] `;
      div.appendChild(timeSpan);
      div.appendChild(document.createTextNode(r.msg));
      container.appendChild(div);
    }
  }

  // ==========================================================================
  // [탭 2] 스토크 재진입 & 8추력기 리플레이 컨트롤러
  // ==========================================================================
  const stokeDom = {
    missing: document.getElementById('stoke-missing-banner'),
    stateBadge: document.getElementById('stoke-state-badge'),
    consBadge: document.getElementById('stoke-conservation-badge'),
    btnPlay: document.getElementById('stoke-btn-play'),
    btnRestart: document.getElementById('stoke-btn-restart'),
    speed: document.getElementById('stoke-speed-select'),
    slider: document.getElementById('stoke-step-slider'),
    stepLabel: document.getElementById('stoke-step-label'),
    alt: document.getElementById('stoke-alt'),
    vel: document.getElementById('stoke-vel'),
    fuel: document.getElementById('stoke-fuel'),
    temp: document.getElementById('stoke-temp'),
    avgThrust: document.getElementById('stoke-avg-thrust'),
    healthyPill: document.getElementById('stoke-healthy-pill'),
    ringWrap: document.getElementById('stoke-ring-wrap'),
    ringCanvas: document.getElementById('stoke-ring-canvas'),
    horizonWrap: document.getElementById('stoke-horizon-wrap'),
    horizonCanvas: document.getElementById('stoke-horizon-canvas'),
    chTemp: document.getElementById('stoke-ch-temp'),
    chRoll: document.getElementById('stoke-ch-roll'),
    chPitch: document.getElementById('stoke-ch-pitch'),
    pitchVal: document.getElementById('stoke-pitch-val'),
    rollVal: document.getElementById('stoke-roll-val'),
    shieldLabel: document.getElementById('stoke-shield-temp-label'),
    shieldBar: document.getElementById('stoke-shield-bar'),
    valveVal: document.getElementById('stoke-valve-val'),
    valveBar: document.getElementById('stoke-valve-bar'),
    coolantVal: document.getElementById('stoke-coolant-val'),
    coolantBar: document.getElementById('stoke-coolant-bar'),
    stressTotal: document.getElementById('stoke-stress-total'),
    stressRate: document.getElementById('stoke-stress-rate'),
    stressCounts: document.getElementById('stoke-stress-counts'),
    stressBar0: document.getElementById('stress-bar-0'),
    stressVal0: document.getElementById('stress-val-0'),
    stressBar1: document.getElementById('stress-bar-1'),
    stressVal1: document.getElementById('stress-val-1'),
    stressBar2: document.getElementById('stress-bar-2'),
    stressVal2: document.getElementById('stress-val-2'),
    stressBarAdj: document.getElementById('stress-bar-adj'),
    stressValAdj: document.getElementById('stress-val-adj'),
    stressWorst: document.getElementById('stoke-stress-worst'),
    eventLog: document.getElementById('stoke-event-log'),
    eventCount: document.getElementById('stoke-event-count')
  };

  const stokeSteps = replayData?.stokeMission?.steps || [];
  const stressData = replayData?.stressTest || null;
  let stokeIndex = 0;
  let stokePlaying = false;
  let stokeTimer = null;

  function renderStressCard() {
    if (!stressData) return;
    stokeDom.stressTotal.textContent = `${stressData.totalRuns.toLocaleString('ko-KR')} 회`;
    stokeDom.stressRate.textContent = `${stressData.successRatePct.toFixed(1)}%`;
    stokeDom.stressCounts.textContent =
      `착륙 ${stressData.landedCount}회 · 비상정지 ${stressData.emergencySafeModeCount}회 (추락 ${stressData.crashCount}회)`;

    const pairs = [
      [stokeDom.stressBar0, stokeDom.stressVal0, stressData.zeroFailRatePct],
      [stokeDom.stressBar1, stokeDom.stressVal1, stressData.oneFailRatePct],
      [stokeDom.stressBar2, stokeDom.stressVal2, stressData.twoFailRatePct],
      [stokeDom.stressBarAdj, stokeDom.stressValAdj, stressData.adjacentTwoFailRatePct]
    ];
    for (const [bar, valEl, pct] of pairs) {
      if (bar) bar.style.width = `${Math.max(0, Math.min(100, pct))}%`;
      if (valEl) valEl.textContent = `${pct.toFixed(1)}%`;
    }
    stokeDom.stressWorst.textContent =
      `⚠️ 최악의 고장 조합: ${stressData.worstFailureCombo} (${stressData.worstComboFailures}/${stressData.worstComboTotal}회 실패)`;
  }

  function drawStokeRing(step) {
    const { ctx, w, h } = fitCanvas(stokeDom.ringWrap, stokeDom.ringCanvas, 260, 260);
    if (!ctx) return;
    ctx.clearRect(0, 0, w, h);

    const cx = w / 2;
    const cy = h / 2;
    const ringR = Math.min(w, h) * 0.34;
    const nodeR = Math.max(20, Math.min(w, h) * 0.088);

    // 열차폐막 외곽 원판 (온도에 따라 은은하게 발광)
    const heatRatio = Math.max(0, Math.min(1, (step.shieldTempC - 250) / 950));
    const discGrad = ctx.createRadialGradient(cx, cy, ringR * 0.1, cx, cy, ringR * 1.24);
    discGrad.addColorStop(0, `rgba(${Math.round(45 + 170 * heatRatio)}, ${Math.round(80 + 40 * heatRatio)}, ${Math.round(130 - 90 * heatRatio)}, 0.35)`);
    discGrad.addColorStop(0.85, 'rgba(15, 29, 54, 0.72)');
    discGrad.addColorStop(1, 'rgba(10, 19, 36, 0.1)');
    ctx.fillStyle = discGrad;
    ctx.beginPath();
    ctx.arc(cx, cy, ringR * 1.24, 0, Math.PI * 2);
    ctx.fill();

    // 기준 원 & 십자 안내선
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.22)';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([5, 5]);
    ctx.beginPath();
    ctx.arc(cx, cy, ringR, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - ringR * 1.28, cy);
    ctx.lineTo(cx + ringR * 1.28, cy);
    ctx.moveTo(cx, cy - ringR * 1.28);
    ctx.lineTo(cx, cy + ringR * 1.28);
    ctx.stroke();

    // 방향 표기 (앞/뒤/좌/우)
    ctx.fillStyle = 'rgba(148, 163, 184, 0.85)';
    ctx.font = '600 11px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('앞 (+피치)', cx, cy - ringR * 1.32);
    ctx.fillText('뒤 (-피치)', cx, cy + ringR * 1.32);
    ctx.textAlign = 'left';
    ctx.fillText('우 (+롤)', cx + ringR * 1.07, cy - 12);
    ctx.textAlign = 'right';
    ctx.fillText('좌 (-롤)', cx - ringR * 1.07, cy - 12);

    // 중앙 요약 텍스트
    ctx.textAlign = 'center';
    ctx.fillStyle = '#e2e8f0';
    ctx.font = '700 13px sans-serif';
    ctx.fillText(`평균 추력 ${step.averageThrustPct.toFixed(1)}%`, cx, cy - 8);
    ctx.fillStyle = step.failedMask.some(Boolean) ? '#fbbf24' : '#38bdf8';
    ctx.font = '600 11px sans-serif';
    const healthy = step.failedMask.filter((f) => !f).length;
    ctx.fillText(healthy < 8 ? `엔진 아웃 (${healthy}/8기)` : '8기 정상 균형', cx, cy + 12);

    // thruster_ring.rs 배치 각도: angle_i = (i + 0.5) * 45도 (반시계, x=cos, y=sin)
    for (let i = 0; i < 8; i++) {
      const angle = ((i + 0.5) * Math.PI) / 4;
      const x = cx + ringR * Math.cos(angle);
      const y = cy - ringR * Math.sin(angle);
      const pct = step.throttlesPct[i] || 0;
      const failed = Boolean(step.failedMask[i]);
      const comp = Boolean(step.compensatingMask[i]) && !failed;

      if (failed) {
        // 고장 추력기: 빨간색 정지
        ctx.fillStyle = 'rgba(127, 29, 29, 0.92)';
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.arc(x, y, nodeR, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        // X 표시
        ctx.strokeStyle = 'rgba(254, 202, 202, 0.55)';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(x - nodeR * 0.45, y - nodeR * 0.45);
        ctx.lineTo(x + nodeR * 0.45, y + nodeR * 0.45);
        ctx.moveTo(x + nodeR * 0.45, y - nodeR * 0.45);
        ctx.lineTo(x - nodeR * 0.45, y + nodeR * 0.45);
        ctx.stroke();
      } else {
        // 보상 가동 중인 양옆 추력기: 밝은 주황색 발광
        if (comp) {
          ctx.save();
          ctx.shadowColor = '#fb923c';
          ctx.shadowBlur = 22;
          ctx.fillStyle = 'rgba(249, 115, 22, 0.25)';
          ctx.beginPath();
          ctx.arc(x, y, nodeR + 6, 0, Math.PI * 2);
          ctx.fill();
          ctx.restore();
        }

        // 어두운 배경 원
        ctx.fillStyle = '#091224';
        ctx.beginPath();
        ctx.arc(x, y, nodeR, 0, Math.PI * 2);
        ctx.fill();

        // 출력 게이지 원호
        const arcColor = comp ? '#fb923c' : pct > 70 ? '#34d399' : '#22d3ee';
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.22)';
        ctx.lineWidth = 5;
        ctx.beginPath();
        ctx.arc(x, y, nodeR - 2, 0, Math.PI * 2);
        ctx.stroke();

        if (pct > 0.1) {
          ctx.strokeStyle = arcColor;
          ctx.lineWidth = 5;
          ctx.beginPath();
          ctx.arc(x, y, nodeR - 2, -Math.PI / 2, -Math.PI / 2 + (Math.PI * 2 * Math.min(100, pct)) / 100);
          ctx.stroke();
        }

        // 내부 채움 강조
        const innerR = nodeR * (0.28 + 0.5 * Math.min(1, pct / 100));
        ctx.fillStyle = comp
          ? `rgba(251, 146, 60, ${0.32 + 0.45 * (pct / 100)})`
          : `rgba(34, 211, 238, ${0.15 + 0.35 * (pct / 100)})`;
        ctx.beginPath();
        ctx.arc(x, y, innerR, 0, Math.PI * 2);
        ctx.fill();
      }

      // 번호 & 출력 라벨
      ctx.textAlign = 'center';
      ctx.fillStyle = failed ? '#fecaca' : '#f8fafc';
      ctx.font = '700 12px sans-serif';
      ctx.fillText(`${i + 1}번`, x, y - 6);
      ctx.font = '600 11px sans-serif';
      ctx.fillStyle = failed ? '#fca5a5' : comp ? '#fed7aa' : '#67e8f9';
      ctx.fillText(failed ? '고장 0%' : `${pct.toFixed(0)}%`, x, y + 10);
    }
  }

  function drawStokeHorizon(step) {
    const { ctx, w, h } = fitCanvas(stokeDom.horizonWrap, stokeDom.horizonCanvas, 260, 180);
    if (!ctx) return;
    ctx.clearRect(0, 0, w, h);

    const cx = w / 2;
    const cy = h / 2;
    const r = Math.min(w, h) * 0.4;

    // 과녁 동심원 (5도 / 10도 / 15도 기준)
    const rings = [
      { deg: 15, color: 'rgba(239, 68, 68, 0.45)', label: '15°' },
      { deg: 10, color: 'rgba(245, 158, 11, 0.42)', label: '10°' },
      { deg: 5, color: 'rgba(16, 185, 129, 0.45)', label: '5°' }
    ];
    for (const rg of rings) {
      const rr = (rg.deg / 18) * r;
      ctx.strokeStyle = rg.color;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.arc(cx, cy, rr, 0, Math.PI * 2);
      ctx.stroke();
      ctx.fillStyle = rg.color;
      ctx.font = '600 10px sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText(rg.label, cx + rr + 3, cy - 3);
    }

    // 십자선
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.25)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - r * 1.15, cy);
    ctx.lineTo(cx + r * 1.15, cy);
    ctx.moveTo(cx, cy - r * 1.1);
    ctx.lineTo(cx, cy + r * 1.1);
    ctx.stroke();

    // 축 라벨
    ctx.fillStyle = '#94a3b8';
    ctx.font = '600 10.5px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('앞(+피치)', cx, cy - r * 1.06);
    ctx.fillText('뒤(-피치)', cx, cy + r * 1.12);
    ctx.textAlign = 'right';
    ctx.fillText('좌(-롤)', cx - r * 1.18, cy + 4);
    ctx.textAlign = 'left';
    ctx.fillText('우(+롤)', cx + r * 1.18, cy + 4);

    // 현재 2축 자세 점 위치
    const clampedPitch = Math.max(-18, Math.min(18, step.pitchDeg));
    const clampedRoll = Math.max(-18, Math.min(18, step.rollDeg));
    const px = cx + (clampedRoll / 18) * r;
    const py = cy - (clampedPitch / 18) * r;
    const totalTilt = Math.hypot(step.pitchDeg, step.rollDeg);
    const dotColor = totalTilt > 10 ? '#ef4444' : totalTilt > 5 ? '#f59e0b' : '#10b981';

    // 중심에서 현재 자세까지 벡터
    ctx.strokeStyle = dotColor;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(px, py);
    ctx.stroke();

    ctx.save();
    ctx.shadowColor = dotColor;
    ctx.shadowBlur = 16;
    ctx.fillStyle = dotColor;
    ctx.beginPath();
    ctx.arc(px, py, 8, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(px, py, 8, 0, Math.PI * 2);
    ctx.stroke();

    ctx.textAlign = 'left';
    ctx.fillStyle = '#e2e8f0';
    ctx.font = '600 11px sans-serif';
    ctx.fillText(`합성 기울기 ${totalTilt.toFixed(1)} 도`, 10, 18);
  }

  function renderStokeStep(idx) {
    if (stokeSteps.length === 0) return;
    stokeIndex = Math.max(0, Math.min(stokeSteps.length - 1, idx));
    const step = stokeSteps[stokeIndex];
    const healthy = step.failedMask.filter((f) => !f).length;

    stokeDom.slider.value = String(stokeIndex);
    stokeDom.stepLabel.textContent =
      `${step.step} / ${stokeSteps.length} 단계 · ${step.timeSec.toFixed(1)} 초`;
    stokeDom.stateBadge.textContent = step.state;
    stokeDom.stateBadge.className = stateBadgeClass(step.state);
    stokeDom.consBadge.classList.toggle('hidden', !step.conservationActive);

    stokeDom.alt.textContent = `${Math.round(step.altitudeM).toLocaleString('ko-KR')} 미터`;
    stokeDom.vel.textContent = `${step.velocityMps.toFixed(0)} 초속 미터`;
    stokeDom.fuel.textContent = `${step.fuelPct.toFixed(1)} %`;
    stokeDom.temp.textContent = `${step.shieldTempC.toFixed(1)} 섭씨`;
    stokeDom.avgThrust.textContent = `${step.averageThrustPct.toFixed(1)} % (${healthy}/8기)`;
    stokeDom.healthyPill.textContent = `정상 ${healthy} / 8기`;

    setChannelPill(stokeDom.chTemp, step.tempChannel, '온도');
    setChannelPill(stokeDom.chRoll, step.rollChannel, '좌우');
    setChannelPill(stokeDom.chPitch, step.pitchChannel, '앞뒤');

    stokeDom.pitchVal.textContent = `${step.pitchDeg >= 0 ? '+' : ''}${step.pitchDeg.toFixed(1)} 도`;
    stokeDom.rollVal.textContent = `${step.rollDeg >= 0 ? '+' : ''}${step.rollDeg.toFixed(1)} 도`;

    const tempPct = Math.max(0, Math.min(100, (step.shieldTempC / 1300) * 100));
    stokeDom.shieldLabel.textContent = `${step.shieldTempC.toFixed(1)} 섭씨`;
    stokeDom.shieldBar.style.width = `${tempPct}%`;
    stokeDom.shieldBar.style.background =
      step.shieldTempC > 1050
        ? 'linear-gradient(90deg, #f59e0b, #ef4444)'
        : step.shieldTempC > 750
          ? 'linear-gradient(90deg, #22d3ee, #f59e0b)'
          : 'linear-gradient(90deg, #0ea5e9, #38bdf8)';

    stokeDom.valveVal.textContent = `${step.valveOpenPct.toFixed(1)} %`;
    stokeDom.valveBar.style.width = `${Math.max(0, Math.min(100, step.valveOpenPct))}%`;

    stokeDom.coolantVal.textContent = `${step.coolantRemainingPct.toFixed(1)} %`;
    stokeDom.coolantBar.style.width = `${Math.max(0, Math.min(100, step.coolantRemainingPct))}%`;
    stokeDom.coolantBar.className =
      step.coolantRemainingPct < 30 ? 'meter-fill fill-amber' : 'meter-fill fill-green';

    drawStokeRing(step);
    drawStokeHorizon(step);
    buildEventLog(
      stokeDom.eventLog,
      stokeDom.eventCount,
      stokeSteps,
      stokeIndex,
      '특이 고장 없이 정상 재진입 비행 중입니다.'
    );
  }

  function stopStokePlay() {
    stokePlaying = false;
    if (stokeTimer) {
      clearInterval(stokeTimer);
      stokeTimer = null;
    }
    stokeDom.btnPlay.textContent = '▶ 재생';
  }

  function startStokePlay() {
    if (stokeSteps.length === 0) return;
    stopStokePlay();
    if (stokeIndex >= stokeSteps.length - 1) stokeIndex = 0;
    stokePlaying = true;
    stokeDom.btnPlay.textContent = '⏸ 일시정지';
    const speed = parseFloat(stokeDom.speed.value) || 1;
    stokeTimer = setInterval(() => {
      if (stokeIndex >= stokeSteps.length - 1) {
        stopStokePlay();
        return;
      }
      renderStokeStep(stokeIndex + 1);
    }, Math.max(120, Math.round(700 / speed)));
  }

  // ==========================================================================
  // [탭 3] 수심(SOOSIM-V1) 엔진 감시·보호 컨트롤러
  // ==========================================================================
  const soosimDom = {
    missing: document.getElementById('soosim-missing-banner'),
    stateBadge: document.getElementById('soosim-state-badge'),
    latchBadge: document.getElementById('soosim-latch-badge'),
    btnPlay: document.getElementById('soosim-btn-play'),
    btnRestart: document.getElementById('soosim-btn-restart'),
    speed: document.getElementById('soosim-speed-select'),
    slider: document.getElementById('soosim-step-slider'),
    stepLabel: document.getElementById('soosim-step-label'),
    cardTemp: document.getElementById('soosim-card-temp'),
    cardFlow: document.getElementById('soosim-card-flow'),
    cardCurr: document.getElementById('soosim-card-curr'),
    cardMag: document.getElementById('soosim-card-mag'),
    chTemp: document.getElementById('soosim-ch-temp'),
    chFlow: document.getElementById('soosim-ch-flow'),
    chCurr: document.getElementById('soosim-ch-curr'),
    chMag: document.getElementById('soosim-ch-mag'),
    tempVal: document.getElementById('soosim-temp-val'),
    tempBar: document.getElementById('soosim-temp-bar'),
    flowVal: document.getElementById('soosim-flow-val'),
    flowBar: document.getElementById('soosim-flow-bar'),
    currVal: document.getElementById('soosim-curr-val'),
    currBar: document.getElementById('soosim-curr-bar'),
    magVal: document.getElementById('soosim-mag-val'),
    magBar: document.getElementById('soosim-mag-bar'),
    canvasWrap: document.getElementById('soosim-canvas-wrap'),
    canvas: document.getElementById('soosim-canvas'),
    canvasStatus: document.getElementById('soosim-canvas-status'),
    powerVal: document.getElementById('soosim-power-val'),
    powerText: document.getElementById('soosim-power-text'),
    powerBar: document.getElementById('soosim-power-bar'),
    sumDerated: document.getElementById('soosim-sum-derated'),
    sumFailover: document.getElementById('soosim-sum-failover'),
    sumMaxTemp: document.getElementById('soosim-sum-maxtemp'),
    sumMinMag: document.getElementById('soosim-sum-minmag'),
    cutoffBox: document.getElementById('soosim-cutoff-box'),
    eventLog: document.getElementById('soosim-event-log'),
    eventCount: document.getElementById('soosim-event-count')
  };

  const soosimSteps = replayData?.soosimMission?.steps || [];
  const soosimSummary = replayData?.soosimMission?.summary || null;
  let soosimIndex = 0;
  let soosimPlaying = false;
  let soosimTimer = null;
  let soosimAnimPhase = 0;

  function renderSoosimSummary() {
    if (!soosimSummary) return;
    soosimDom.sumDerated.textContent = `${soosimSummary.deratedSteps} 단계`;
    soosimDom.sumFailover.textContent = `${soosimSummary.sensorFailovers} 회`;
    soosimDom.sumMaxTemp.textContent = `${soosimSummary.maxBarrelTempC.toFixed(0)} 섭씨`;
    soosimDom.sumMinMag.textContent = `${soosimSummary.minMagneticTesla.toFixed(2)} 테슬라`;
  }

  function applyCardSeverity(cardEl, barEl, level) {
    if (cardEl) {
      cardEl.classList.toggle('state-warn', level === 'warn');
      cardEl.classList.toggle('state-danger', level === 'danger');
    }
    if (barEl) {
      barEl.className =
        level === 'danger'
          ? 'meter-fill fill-red'
          : level === 'warn'
            ? 'meter-fill fill-amber'
            : 'meter-fill fill-cyan';
    }
  }

  function drawSoosimCrossSection(step) {
    const { ctx, w, h } = fitCanvas(soosimDom.canvasWrap, soosimDom.canvas, 320, 220);
    if (!ctx) return;
    ctx.clearRect(0, 0, w, h);

    const cy = h / 2;
    const leftX = Math.max(46, w * 0.14);
    const bodyW = Math.min(w * 0.5, 320);
    const bodyH = Math.min(h * 0.46, 132);
    const nozzleEndX = Math.min(w - 28, leftX + bodyW + bodyW * 0.48);

    const tempRatio = Math.max(0, Math.min(1, step.barrelTempC / 950));
    const magRatio = Math.max(0, Math.min(1, step.magneticFieldTesla / 3.4));
    const flowRatio = Math.max(0, Math.min(1, step.coolingFlowPct / 100));
    const powerRatio = Math.max(0, Math.min(1, step.powerCommandPct / 100));

    // 자기장 곡선 (상하 초전도 자기 노즐)
    const magColor =
      step.magneticFieldTesla < 2.2
        ? 'rgba(239, 68, 68, 0.55)'
        : step.magneticFieldTesla < 2.7
          ? 'rgba(245, 158, 11, 0.65)'
          : `rgba(56, 189, 248, ${0.25 + 0.5 * magRatio})`;
    ctx.strokeStyle = magColor;
    ctx.lineWidth = 1.6;
    for (let k = 1; k <= 3; k++) {
      const spread = bodyH * (0.48 + k * 0.17);
      ctx.beginPath();
      ctx.moveTo(leftX + bodyW * 0.68, cy - bodyH * 0.45);
      ctx.quadraticCurveTo(leftX + bodyW + 45, cy - spread, nozzleEndX, cy - spread * 0.72);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(leftX + bodyW * 0.68, cy + bodyH * 0.45);
      ctx.quadraticCurveTo(leftX + bodyW + 45, cy + spread, nozzleEndX, cy + spread * 0.72);
      ctx.stroke();
    }

    // PART-01 양극 연소실 배럴 외벽
    const barrelColor = `rgb(${Math.round(52 + 185 * tempRatio)}, ${Math.round(70 + 35 * (1 - tempRatio))}, ${Math.round(98 - 55 * tempRatio)})`;
    ctx.fillStyle = barrelColor;
    ctx.strokeStyle = tempRatio > 0.84 ? '#ef4444' : tempRatio > 0.75 ? '#f59e0b' : '#64748b';
    ctx.lineWidth = 2.5;
    ctx.fillRect(leftX, cy - bodyH / 2, bodyW, bodyH);
    ctx.strokeRect(leftX, cy - bodyH / 2, bodyW, bodyH);

    // 나선형 물 냉각 유로 코일 (상·하단 파이프)
    const pipeColor = flowRatio < 0.45 ? '#ef4444' : flowRatio < 0.75 ? '#f59e0b' : '#22d3ee';
    const coils = 7;
    for (let c = 0; c < coils; c++) {
      const cxPipe = leftX + 20 + (c * (bodyW - 40)) / (coils - 1);
      const pulse = 0.6 + 0.4 * Math.sin(soosimAnimPhase - c * 0.8);
      ctx.fillStyle = pipeColor;
      ctx.globalAlpha = 0.35 + 0.55 * flowRatio * pulse;
      ctx.beginPath();
      ctx.arc(cxPipe, cy - bodyH / 2 - 8, 6.5, 0, Math.PI * 2);
      ctx.arc(cxPipe, cy + bodyH / 2 + 8, 6.5, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.globalAlpha = 1;

    // 내부 플라즈마 챔버
    ctx.fillStyle = '#07101f';
    ctx.fillRect(leftX + 10, cy - bodyH / 2 + 12, bodyW - 20, bodyH - 24);

    // 중앙 음극봉
    ctx.fillStyle = '#cbd5e1';
    ctx.fillRect(leftX - 8, cy - 8, bodyW * 0.34, 16);

    // 플라즈마 방전 제트 (차단 래치 시 완전히 꺼짐)
    if (powerRatio > 0.01 && !step.cutoffLatched) {
      const jetLen = (nozzleEndX - (leftX + bodyW * 0.28)) * (0.4 + 0.6 * powerRatio);
      const plumeGrad = ctx.createLinearGradient(leftX + bodyW * 0.28, cy, leftX + bodyW * 0.28 + jetLen, cy);
      plumeGrad.addColorStop(0, 'rgba(255, 255, 255, 0.92)');
      plumeGrad.addColorStop(0.32, step.dischargeCurrentAmp > 560 ? 'rgba(251, 146, 60, 0.85)' : 'rgba(56, 189, 248, 0.85)');
      plumeGrad.addColorStop(1, 'rgba(14, 165, 233, 0.0)');
      ctx.fillStyle = plumeGrad;
      ctx.beginPath();
      ctx.moveTo(leftX + bodyW * 0.28, cy - 10);
      ctx.lineTo(leftX + bodyW * 0.28 + jetLen, cy - (26 + 18 * powerRatio));
      ctx.lineTo(leftX + bodyW * 0.28 + jetLen, cy + (26 + 18 * powerRatio));
      ctx.lineTo(leftX + bodyW * 0.28, cy + 10);
      ctx.closePath();
      ctx.fill();
    }

    // 부품 라벨
    ctx.fillStyle = '#e2e8f0';
    ctx.font = '600 11px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('나선형 물 냉각 유로', leftX + bodyW / 2, cy - bodyH / 2 - 22);
    ctx.fillText(`PART-01 양극 배럴 (${step.barrelTempC.toFixed(0)} 섭씨)`, leftX + bodyW / 2, cy + bodyH / 2 + 28);
    ctx.textAlign = 'left';
    ctx.fillText(`초전도 노즐 (${step.magneticFieldTesla.toFixed(2)} 테슬라)`, leftX + bodyW + 8, cy - bodyH / 2 - 8);
    ctx.fillText(`중앙 음극`, leftX - 4, cy + 26);

    // 비상 차단 잠금 오버레이
    if (step.cutoffLatched) {
      ctx.fillStyle = 'rgba(127, 29, 29, 0.42)';
      ctx.fillRect(0, 0, w, h);
      ctx.strokeStyle = '#ef4444';
      ctx.lineWidth = 3;
      ctx.strokeRect(4, 4, w - 8, h - 8);
      ctx.textAlign = 'center';
      ctx.fillStyle = '#fee2e2';
      ctx.font = '800 18px sans-serif';
      ctx.fillText('🚨 비상 차단 잠금 활성 (방전·추진 0%)', w / 2, cy + 6);
    }
  }

  function renderSoosimStep(idx) {
    if (soosimSteps.length === 0) return;
    soosimIndex = Math.max(0, Math.min(soosimSteps.length - 1, idx));
    const step = soosimSteps[soosimIndex];

    soosimDom.slider.value = String(soosimIndex);
    soosimDom.stepLabel.textContent =
      `${step.step} / ${soosimSteps.length} 단계 · ${step.timeSec.toFixed(1)} 초`;
    soosimDom.stateBadge.textContent = step.state;
    soosimDom.stateBadge.className = stateBadgeClass(step.state);

    soosimDom.latchBadge.textContent = step.cutoffLatched ? '래치 잠김 (재점화 금지)' : '래치 해제';
    soosimDom.latchBadge.className = step.cutoffLatched
      ? 'status-badge badge-danger'
      : 'status-badge badge-ok';

    // 4종 게이지 갱신
    soosimDom.tempVal.textContent = `${step.barrelTempC.toFixed(0)} 섭씨`;
    soosimDom.tempBar.style.width = `${Math.max(0, Math.min(100, (step.barrelTempC / 1000) * 100))}%`;
    applyCardSeverity(
      soosimDom.cardTemp,
      soosimDom.tempBar,
      step.barrelTempC >= 950 ? 'danger' : step.barrelTempC >= 800 ? 'warn' : 'ok'
    );

    soosimDom.flowVal.textContent = `${step.coolingFlowPct.toFixed(1)} % (${step.coolingFlowLpm.toFixed(1)} 분당 리터)`;
    soosimDom.flowBar.style.width = `${Math.max(0, Math.min(100, step.coolingFlowPct))}%`;
    applyCardSeverity(
      soosimDom.cardFlow,
      soosimDom.flowBar,
      step.coolingFlowPct < 45 ? 'danger' : step.coolingFlowPct < 75 ? 'warn' : 'ok'
    );

    soosimDom.currVal.textContent = `${step.dischargeCurrentAmp.toFixed(0)} 암페어`;
    soosimDom.currBar.style.width = `${Math.max(0, Math.min(100, (step.dischargeCurrentAmp / 700) * 100))}%`;
    applyCardSeverity(
      soosimDom.cardCurr,
      soosimDom.currBar,
      step.dischargeCurrentAmp >= 650 ? 'danger' : step.dischargeCurrentAmp >= 560 ? 'warn' : 'ok'
    );

    soosimDom.magVal.textContent = `${step.magneticFieldTesla.toFixed(2)} 테슬라`;
    soosimDom.magBar.style.width = `${Math.max(0, Math.min(100, (step.magneticFieldTesla / 3.8) * 100))}%`;
    const magDanger = step.magneticFieldTesla < 2.2 || step.magneticFieldTesla > 3.6;
    const magWarn = !magDanger && (step.magneticFieldTesla < 2.7 || step.magneticFieldTesla > 3.3);
    applyCardSeverity(soosimDom.cardMag, soosimDom.magBar, magDanger ? 'danger' : magWarn ? 'warn' : 'ok');

    setChannelPill(soosimDom.chTemp, step.tempChannel, '');
    setChannelPill(soosimDom.chFlow, step.flowChannel, '');
    setChannelPill(soosimDom.chCurr, step.currentChannel, '');
    setChannelPill(soosimDom.chMag, step.magnetChannel, '');

    soosimDom.powerVal.textContent = `출력 ${step.powerCommandPct.toFixed(0)}%`;
    soosimDom.powerText.textContent = `${step.powerCommandPct.toFixed(0)} %`;
    soosimDom.powerBar.style.width = `${Math.max(0, Math.min(100, step.powerCommandPct))}%`;
    soosimDom.powerBar.className = step.cutoffLatched
      ? 'meter-fill fill-red'
      : step.powerCommandPct < 100
        ? 'meter-fill fill-amber'
        : 'meter-fill fill-cyan';

    soosimDom.canvasStatus.textContent = step.cutoffLatched
      ? '비상 차단 잠금 중'
      : `${step.state} · 출력 ${step.powerCommandPct.toFixed(0)}%`;

    if (step.cutoffLatched && soosimSummary?.cutoffReason) {
      soosimDom.cutoffBox.classList.remove('hidden');
      soosimDom.cutoffBox.textContent = `🚨 차단 원인: ${soosimSummary.cutoffReason}`;
    } else {
      soosimDom.cutoffBox.classList.add('hidden');
    }

    drawSoosimCrossSection(step);
    buildEventLog(
      soosimDom.eventLog,
      soosimDom.eventCount,
      soosimSteps,
      soosimIndex,
      '모든 수심 엔진 센서가 정상 범위 안에서 가동 중입니다.'
    );
  }

  function stopSoosimPlay() {
    soosimPlaying = false;
    if (soosimTimer) {
      clearInterval(soosimTimer);
      soosimTimer = null;
    }
    soosimDom.btnPlay.textContent = '▶ 재생';
  }

  function startSoosimPlay() {
    if (soosimSteps.length === 0) return;
    stopSoosimPlay();
    if (soosimIndex >= soosimSteps.length - 1) soosimIndex = 0;
    soosimPlaying = true;
    soosimDom.btnPlay.textContent = '⏸ 일시정지';
    const speed = parseFloat(soosimDom.speed.value) || 1;
    soosimTimer = setInterval(() => {
      if (soosimIndex >= soosimSteps.length - 1) {
        stopSoosimPlay();
        return;
      }
      renderSoosimStep(soosimIndex + 1);
    }, Math.max(120, Math.round(750 / speed)));
  }

  // 데이터 유무 확인 및 초기화
  if (stokeSteps.length > 0) {
    stokeDom.slider.max = String(stokeSteps.length - 1);
    renderStressCard();
  } else {
    stokeDom.missing.classList.remove('hidden');
  }

  if (soosimSteps.length > 0) {
    soosimDom.slider.max = String(soosimSteps.length - 1);
    renderSoosimSummary();
  } else {
    soosimDom.missing.classList.remove('hidden');
  }

  // 이벤트 연결: 스토크
  stokeDom.btnPlay.addEventListener('click', () => (stokePlaying ? stopStokePlay() : startStokePlay()));
  stokeDom.btnRestart.addEventListener('click', () => {
    stopStokePlay();
    renderStokeStep(0);
  });
  stokeDom.speed.addEventListener('change', () => {
    if (stokePlaying) startStokePlay();
  });
  stokeDom.slider.addEventListener('input', () => {
    stopStokePlay();
    renderStokeStep(parseInt(stokeDom.slider.value, 10) || 0);
  });

  // 이벤트 연결: 수심 엔진
  soosimDom.btnPlay.addEventListener('click', () => (soosimPlaying ? stopSoosimPlay() : startSoosimPlay()));
  soosimDom.btnRestart.addEventListener('click', () => {
    stopSoosimPlay();
    renderSoosimStep(0);
  });
  soosimDom.speed.addEventListener('change', () => {
    if (soosimPlaying) startSoosimPlay();
  });
  soosimDom.slider.addEventListener('input', () => {
    stopSoosimPlay();
    renderSoosimStep(parseInt(soosimDom.slider.value, 10) || 0);
  });

  // 통합 3개 탭 전환
  function switchTab(tabId) {
    activeTab = tabId;
    for (const btn of tabButtons) {
      const isSelected = btn.dataset.tab === tabId;
      btn.classList.toggle('active', isSelected);
      btn.setAttribute('aria-selected', isSelected ? 'true' : 'false');
    }
    for (const [key, panel] of Object.entries(views)) {
      if (panel) panel.classList.toggle('hidden', key !== tabId);
    }

    if (tabId !== 'stoke') stopStokePlay();
    if (tabId !== 'soosim') stopSoosimPlay();

    // 숨겨져 있던 탭이 열리면 캔버스 크기를 즉시 다시 계산해 선명하게 그립니다.
    requestAnimationFrame(() => {
      if (tabId === 'obc') {
        window.dispatchEvent(new Event('resize'));
      } else if (tabId === 'stoke' && stokeSteps.length > 0) {
        renderStokeStep(stokeIndex);
      } else if (tabId === 'soosim' && soosimSteps.length > 0) {
        renderSoosimStep(soosimIndex);
      }
    });
  }

  for (const btn of tabButtons) {
    btn.addEventListener('click', () => switchTab(btn.dataset.tab));
  }

  window.addEventListener('resize', () => {
    if (activeTab === 'stoke' && stokeSteps.length > 0) {
      renderStokeStep(stokeIndex);
    } else if (activeTab === 'soosim' && soosimSteps.length > 0) {
      renderSoosimStep(soosimIndex);
    }
  });

  // 수심 엔진 탭이 열려 있을 때 냉각수 유로 펄스 애니메이션 유지
  function soosimPulseLoop() {
    if (activeTab === 'soosim' && soosimSteps.length > 0) {
      const st = soosimSteps[soosimIndex];
      const flowSpeed = st.cutoffLatched ? 0.0 : 0.08 * (st.coolingFlowPct / 100);
      soosimAnimPhase += flowSpeed;
      drawSoosimCrossSection(st);
    }
    requestAnimationFrame(soosimPulseLoop);
  }
  requestAnimationFrame(soosimPulseLoop);
})();
