//! ============================================================================
//! thruster_ring.rs — 8개 원형 추력기 2축 '차동 추력(Differential Throttling)' 제어기
//! ============================================================================
//!
//! 스토크 스페이스의 2단 재사용 로켓은 거대한 엔진 노즐을 좌우로 꺾는 대신,
//! 열차폐막 둘레에 원형으로 배치된 소형 추력기들의 출력(0% ~ 100%)을
//! 개별적으로 조절(차동 추력)해서 앞뒤(피치)와 좌우(롤) 2축 자세를 수직(0도)으로 유지합니다.
//!
//! 또한 8개 중 1~2개 추력기가 고장 나더라도 나머지 추력기의 출력을 수학적으로
//! 재분배해 총 추력과 2축 자세 균형을 유지하는 '엔진 아웃(Engine-Out) 보상' 기능을 제공합니다.

use std::fmt;

/// 원형으로 배치된 소형 추력기 총 개수 (1번 ~ 8번)
pub const THRUSTER_COUNT: usize = 8;

/// 안전한 자세 제어를 위해 최소한 살아 있어야 하는 추력기 수
pub const MIN_HEALTHY_THRUSTERS: usize = 6;

/// 개별 추력기의 건강 상태
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ThrusterHealth {
    /// 정상 작동 가능
    Operational,
    /// 고장 격리 (출력 0% 고정)
    Failed,
}

/// 추력기 제어 계산 중 발생할 수 있는 오류
#[derive(Debug, Clone, PartialEq)]
pub enum ThrusterError {
    /// 추력기 번호가 1번~8번 범위를 벗어남
    InvalidThrusterNumber(usize),
    /// 제어 입력값(기본 출력, 기울기, 각속도)이 유효 범위를 벗어남
    InvalidInput { detail: &'static str },
    /// 고장 난 추력기가 너무 많아 안전한 균형 제어가 불가능함
    InsufficientThrusters {
        healthy_count: usize,
        minimum_required: usize,
    },
    /// 남은 추력기 배치가 비대칭으로 무너져 제어 방정식을 풀 수 없음
    ControlMatrixSingular,
    /// 비상 안전 차단이 래치되어 추력기를 재점화할 수 없음
    SafeCutoffLatched,
}

impl fmt::Display for ThrusterError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ThrusterError::InvalidThrusterNumber(num) => {
                write!(f, "유효하지 않은 추력기 번호({}번). 1번~8번만 가능합니다.", num)
            }
            ThrusterError::InvalidInput { detail } => {
                write!(f, "추력기 제어 입력 오류: {}", detail)
            }
            ThrusterError::InsufficientThrusters {
                healthy_count,
                minimum_required,
            } => write!(
                f,
                "정상 추력기 부족({}기 정상, 최소 {}기 필요) — 자세 제어 불가",
                healthy_count, minimum_required
            ),
            ThrusterError::ControlMatrixSingular => {
                write!(f, "추력기 배분 방정식이 특이 상태라 해를 구할 수 없습니다.")
            }
            ThrusterError::SafeCutoffLatched => {
                write!(f, "비상 안전 차단이 래치되어 추력기를 재점화할 수 없습니다.")
            }
        }
    }
}

/// 8기 추력기에 전달할 최종 출력 명령
#[derive(Debug, Clone)]
pub struct ThrusterCommand {
    /// 각 추력기(1번=인덱스0 ~ 8번=인덱스7)의 출력 명령 (0% ~ 100%)
    pub throttles_pct: [f64; THRUSTER_COUNT],
    /// 엔진 아웃 보상을 위해 주변 출력이 강화된 추력기 표시 (웹 시각화용)
    pub compensating: [bool; THRUSTER_COUNT],
    /// 8기 기준 평균 추력 (%)
    pub average_thrust_pct: f64,
    /// 좌우 기울기(롤) 복원 회전력 (양수: 오른쪽 추력 우세 → 오른쪽 기울기 복원)
    pub net_pitch_torque: f64,
    /// 앞뒤 기울기(피치) 복원 회전력 (양수: 앞쪽 추력 우세 → 앞쪽 기울기 복원)
    pub net_y_torque: f64,
    /// 1기 이상 고장으로 엔진 아웃 보상이 가동 중인지 여부
    pub engine_out_active: bool,
    /// 현재 정상 작동 중인 추력기 개수
    pub healthy_count: usize,
}

/// 8개 원형 추력기 2축 차동 추력 제어기
#[derive(Debug, Clone)]
pub struct ThrusterRingController {
    health: [ThrusterHealth; THRUSTER_COUNT],
    /// 각 추력기의 좌우 위치 팔 길이 (양수: 오른쪽, 음수: 왼쪽)
    arm_x: [f64; THRUSTER_COUNT],
    /// 각 추력기의 앞뒤 위치 팔 길이 (양수: 앞쪽, 음수: 뒤쪽)
    arm_y: [f64; THRUSTER_COUNT],
    /// 기울기 오차에 비례해 회전력을 만드는 비례 제어 이득
    kp: f64,
    /// 기울어지는 속도를 억제하는 미분 제어 이득
    kd: f64,
    /// 비상 안전 차단 래치 (true가 되면 모든 추력기가 0%로 잠김)
    safe_cutoff_latched: bool,
}

impl Default for ThrusterRingController {
    fn default() -> Self {
        Self::new()
    }
}

impl ThrusterRingController {
    /// 22.5도 간격 대칭 팔각형으로 8개 추력기(1번~8번)를 배치합니다.
    ///   - 오른쪽(+X): 1번(+0.924), 2번(+0.383), 7번(+0.383), 8번(+0.924)
    ///   - 왼쪽(-X)  : 3번(-0.383), 4번(-0.924), 5번(-0.924), 6번(-0.383)
    pub fn new() -> Self {
        let mut arm_x = [0.0; THRUSTER_COUNT];
        let mut arm_y = [0.0; THRUSTER_COUNT];

        for i in 0..THRUSTER_COUNT {
            let angle_deg = 22.5 + (i as f64) * 45.0;
            let angle_rad = angle_deg.to_radians();
            if let Some(slot_x) = arm_x.get_mut(i) {
                *slot_x = angle_rad.cos();
            }
            if let Some(slot_y) = arm_y.get_mut(i) {
                *slot_y = angle_rad.sin();
            }
        }

        Self {
            health: [ThrusterHealth::Operational; THRUSTER_COUNT],
            arm_x,
            arm_y,
            kp: 6.5,
            kd: 2.2,
            safe_cutoff_latched: false,
        }
    }

    /// 지정한 번호(1번~8번)의 추력기에 고장을 주입합니다.
    pub fn inject_failure(&mut self, thruster_number: usize) -> Result<(), ThrusterError> {
        if !(1..=THRUSTER_COUNT).contains(&thruster_number) {
            return Err(ThrusterError::InvalidThrusterNumber(thruster_number));
        }
        if let Some(slot) = self.health.get_mut(thruster_number - 1) {
            *slot = ThrusterHealth::Failed;
            Ok(())
        } else {
            Err(ThrusterError::InvalidThrusterNumber(thruster_number))
        }
    }

    /// 현재 정상 작동 중인 추력기 개수를 반환합니다.
    pub fn healthy_count(&self) -> usize {
        self.health
            .iter()
            .filter(|h| **h == ThrusterHealth::Operational)
            .count()
    }

    /// 지정한 번호(1번~8번)의 추력기가 고장 격리 상태인지 확인합니다.
    pub fn is_failed(&self, thruster_number: usize) -> bool {
        if !(1..=THRUSTER_COUNT).contains(&thruster_number) {
            return true;
        }
        matches!(
            self.health.get(thruster_number - 1),
            Some(ThrusterHealth::Failed)
        )
    }

    /// 고장 격리된 추력기 번호 목록(1번~8번)을 반환합니다.
    pub fn failed_numbers(&self) -> Vec<usize> {
        let mut out = Vec::new();
        for n in 1..=THRUSTER_COUNT {
            if self.is_failed(n) {
                out.push(n);
            }
        }
        out
    }

    /// 각 추력기의 고장 여부 마스크를 반환합니다.
    pub fn failed_mask(&self) -> [bool; THRUSTER_COUNT] {
        let mut mask = [false; THRUSTER_COUNT];
        for i in 0..THRUSTER_COUNT {
            if let Some(slot) = mask.get_mut(i) {
                *slot = self.is_failed(i + 1);
            }
        }
        mask
    }

    /// 비상 안전 차단이 래치되어 있는지 확인합니다.
    pub fn is_cutoff_latched(&self) -> bool {
        self.safe_cutoff_latched
    }

    /// 비상 안전 차단을 영구 래치하고 모든 추력기를 0%로 정지합니다.
    pub fn engage_safe_cutoff(&mut self) -> ThrusterCommand {
        self.safe_cutoff_latched = true;
        self.shutdown_all()
    }

    /// 각 추력기의 좌우 팔 길이 배열을 읽기 전용으로 반환합니다.
    pub fn arm_x(&self) -> &[f64; THRUSTER_COUNT] {
        &self.arm_x
    }

    /// 각 추력기의 앞뒤 팔 길이 배열을 읽기 전용으로 반환합니다.
    #[allow(dead_code)]
    pub fn arm_y(&self) -> &[f64; THRUSTER_COUNT] {
        &self.arm_y
    }

    /// 모든 추력기를 0%로 정지시키는 안전 명령을 만듭니다.
    pub fn shutdown_all(&self) -> ThrusterCommand {
        let healthy_count = self.healthy_count();
        ThrusterCommand {
            throttles_pct: [0.0; THRUSTER_COUNT],
            compensating: [false; THRUSTER_COUNT],
            average_thrust_pct: 0.0,
            net_pitch_torque: 0.0,
            net_y_torque: 0.0,
            engine_out_active: healthy_count < THRUSTER_COUNT,
            healthy_count,
        }
    }

    /// 기존 1축 호환용 차동 추력 제어 함수 (앞뒤 기울기 0도 기준 2축 제어로 위임)
    pub fn compute_differential_throttling(
        &self,
        base_throttle_pct: f64,
        tilt_deg: f64,
        tilt_rate_deg_s: f64,
    ) -> Result<ThrusterCommand, ThrusterError> {
        self.compute_differential_throttling_2axis(
            base_throttle_pct,
            0.0,
            0.0,
            tilt_deg,
            tilt_rate_deg_s,
        )
    }

    /// 앞뒤 기울기(피치)와 좌우 기울기(롤) 2축을 동시에 복원하는 8기 차동 추력 계산기.
    /// 대각선 돌풍이 불거나 1~2기 추력기가 고장 나도 3x3 대칭 연립방정식으로 최적 배분합니다.
    pub fn compute_differential_throttling_2axis(
        &self,
        base_throttle_pct: f64,
        pitch_deg: f64,
        pitch_rate_deg_s: f64,
        roll_deg: f64,
        roll_rate_deg_s: f64,
    ) -> Result<ThrusterCommand, ThrusterError> {
        if self.safe_cutoff_latched {
            return Err(ThrusterError::SafeCutoffLatched);
        }
        if !base_throttle_pct.is_finite() || !(0.0..=100.0).contains(&base_throttle_pct) {
            return Err(ThrusterError::InvalidInput {
                detail: "기본 출력은 0% ~ 100% 사이여야 합니다.",
            });
        }
        if !pitch_deg.is_finite()
            || !pitch_rate_deg_s.is_finite()
            || !roll_deg.is_finite()
            || !roll_rate_deg_s.is_finite()
        {
            return Err(ThrusterError::InvalidInput {
                detail: "기울기 또는 변화 속도가 유효한 숫자가 아닙니다.",
            });
        }

        // 엔진 정지 명령(0%) 시에는 기울기 오차가 있어도 절대 한쪽 추력기를 점화하지 않습니다.
        if base_throttle_pct == 0.0 {
            return Ok(self.shutdown_all());
        }

        let healthy_count = self.healthy_count();
        if healthy_count < MIN_HEALTHY_THRUSTERS {
            return Err(ThrusterError::InsufficientThrusters {
                healthy_count,
                minimum_required: MIN_HEALTHY_THRUSTERS,
            });
        }

        // 목표: 1) 총 추력 합 유지  2) 좌우(롤) 복원 회전력  3) 앞뒤(피치) 복원 회전력
        let target_thrust_sum = (THRUSTER_COUNT as f64) * base_throttle_pct;
        let target_x_torque = (self.kp * roll_deg + self.kd * roll_rate_deg_s).clamp(-140.0, 140.0);
        let target_y_torque =
            (self.kp * pitch_deg + self.kd * pitch_rate_deg_s).clamp(-140.0, 140.0);

        // 정상 작동 추력기만으로 3x3 대칭 그람(Gram) 행렬 구성
        let mut g00 = 0.0;
        let mut g01 = 0.0;
        let mut g02 = 0.0;
        let mut g11 = 0.0;
        let mut g12 = 0.0;
        let mut g22 = 0.0;

        for i in 0..THRUSTER_COUNT {
            let is_ok = matches!(self.health.get(i), Some(ThrusterHealth::Operational));
            if !is_ok {
                continue;
            }
            let x = match self.arm_x.get(i) {
                Some(v) => *v,
                None => continue,
            };
            let y = match self.arm_y.get(i) {
                Some(v) => *v,
                None => continue,
            };
            g00 += 1.0;
            g01 += x;
            g02 += y;
            g11 += x * x;
            g12 += x * y;
            g22 += y * y;
        }

        let (a0, a1, a2) = solve_3x3_symmetric(
            [
                [g00, g01, g02],
                [g01, g11, g12],
                [g02, g12, g22],
            ],
            [target_thrust_sum, target_x_torque, target_y_torque],
        )?;

        let mut throttles_pct = [0.0; THRUSTER_COUNT];
        let mut compensating = [false; THRUSTER_COUNT];
        let mut sum_thrust = 0.0;
        let mut net_pitch_torque = 0.0;
        let mut net_y_torque = 0.0;
        let engine_out_active = healthy_count < THRUSTER_COUNT;

        for i in 0..THRUSTER_COUNT {
            let is_ok = matches!(self.health.get(i), Some(ThrusterHealth::Operational));
            if !is_ok {
                continue;
            }
            let x = match self.arm_x.get(i) {
                Some(v) => *v,
                None => continue,
            };
            let y = match self.arm_y.get(i) {
                Some(v) => *v,
                None => continue,
            };
            let cmd = (a0 + a1 * x + a2 * y).clamp(0.0, 100.0);
            if let Some(slot) = throttles_pct.get_mut(i) {
                *slot = cmd;
            }

            if engine_out_active {
                let left_neighbor_failed = self.is_failed(((i + THRUSTER_COUNT - 1) % THRUSTER_COUNT) + 1);
                let right_neighbor_failed = self.is_failed(((i + 1) % THRUSTER_COUNT) + 1);
                let boosted = cmd > base_throttle_pct + 8.0;
                if left_neighbor_failed || right_neighbor_failed || boosted {
                    if let Some(flag) = compensating.get_mut(i) {
                        *flag = true;
                    }
                }
            }

            sum_thrust += cmd;
            net_pitch_torque += cmd * x;
            net_y_torque += cmd * y;
        }

        Ok(ThrusterCommand {
            throttles_pct,
            compensating,
            average_thrust_pct: sum_thrust / (THRUSTER_COUNT as f64),
            net_pitch_torque,
            net_y_torque,
            engine_out_active,
            healthy_count,
        })
    }
}

/// 크래머 공식(Cramer's Rule)으로 3x3 연립방정식을 인덱스 없이 구조 분해하여 안전하게 풉니다.
fn det3(m: [[f64; 3]; 3]) -> f64 {
    let [[a, b, c], [d, e, f], [g, h, i]] = m;
    a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
}

fn solve_3x3_symmetric(m: [[f64; 3]; 3], b: [f64; 3]) -> Result<(f64, f64, f64), ThrusterError> {
    let [[m00, m01, m02], [m10, m11, m12], [m20, m21, m22]] = m;
    let [b0, b1, b2] = b;

    let d = det3(m);
    if !d.is_finite() || d.abs() < 1e-6 {
        return Err(ThrusterError::ControlMatrixSingular);
    }

    let d0 = det3([[b0, m01, m02], [b1, m11, m12], [b2, m21, m22]]);
    let d1 = det3([[m00, b0, m02], [m10, b1, m12], [m20, b2, m22]]);
    let d2 = det3([[m00, m01, b0], [m10, m11, b1], [m20, m21, b2]]);

    Ok((d0 / d, d1 / d, d2 / d))
}
