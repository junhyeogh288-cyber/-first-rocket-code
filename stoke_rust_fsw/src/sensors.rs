//! ============================================================================
//! sensors.rs — 주/예비 이중화 센서 모듈 및 자동 페일오버 (Failover)
//! ============================================================================
//!
//! 우주 방사선이나 극심한 재진입 진동 때문에 센서 1개가 고장 날 수 있습니다.
//! 그래서 스토크 스타일 비행 컴퓨터는 온도 센서와 기울기 센서를 각각
//! [주 센서]와 [예비 센서] 2개씩 장착하고, 매 순간 다음을 검사합니다.
//!   1) 하드웨어 단선/통신 끊김 여부 (`Err`)
//!   2) 물리적으로 불가능한 이상 값 여부 (예: 온도 9,999 섭씨, NaN 등)
//!   3) 주·예비 센서 간 비정상 불일치(허용 범위 안쪽의 급변 오류) 교차 검증
//!
//! 주 센서에 문제가 생기면 즉시 로그를 남기고 예비 센서로 전환하며,
//! 둘 다 고장 나면 `DualSensorFailure` 오류를 반환해 [비상안전모드]를 유도합니다.

use std::fmt;

/// 현재 채택 중인 센서 채널
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SensorChannel {
    Primary,
    Backup,
}

impl SensorChannel {
    pub fn label(self) -> &'static str {
        match self {
            SensorChannel::Primary => "주 센서",
            SensorChannel::Backup => "예비 센서",
        }
    }
}

/// 테스트 및 시뮬레이션용 센서 고장 주입 종류
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FaultInjection {
    /// 고장 없음 (정상 작동)
    None,
    /// 배선 단선 또는 통신 무응답 등 하드웨어 고장
    HardwareDisconnect,
    /// 물리 범위를 벗어나거나 실제값과 크게 다른 오염된 값 출력 (예: 9,999 섭씨, 1,400 섭씨 스파이크)
    CorruptedValue(f64),
}

/// 센서 읽기 중 발생할 수 있는 오류 목록
#[derive(Debug, Clone, PartialEq)]
pub enum SensorError {
    /// 센서 하드웨어 단선 / 응답 없음
    HardwareFault {
        sensor_name: &'static str,
        detail: &'static str,
    },
    /// 물리적으로 불가능한 이상 값 (범위 초과 또는 숫자 아님)
    OutOfPhysicalRange {
        sensor_name: &'static str,
        value: f64,
        min: f64,
        max: f64,
        unit: &'static str,
    },
    /// 주 센서와 예비 센서가 모두 고장 나서 더 이상 측정값을 믿을 수 없음
    DualSensorFailure { kind: &'static str },
}

impl fmt::Display for SensorError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SensorError::HardwareFault {
                sensor_name,
                detail,
            } => write!(f, "{} 하드웨어 고장: {}", sensor_name, detail),
            SensorError::OutOfPhysicalRange {
                sensor_name,
                value,
                min,
                max,
                unit,
            } => {
                if !value.is_finite() {
                    write!(
                        f,
                        "{} 이상 값 감지(숫자 아님(NaN/무한대), 허용 범위: {:.1}~{:.1} {})",
                        sensor_name, min, max, unit
                    )
                } else {
                    write!(
                        f,
                        "{} 이상 값 감지({:.1} {}, 허용 범위: {:.1}~{:.1} {})",
                        sensor_name, value, unit, min, max, unit
                    )
                }
            }
            SensorError::DualSensorFailure { kind } => {
                write!(f, "주/예비 {} 센서가 모두 고장 났습니다!", kind)
            }
        }
    }
}

/// 검증이 끝난 안전한 센서 측정 결과
#[derive(Debug, Clone)]
pub struct SensorReading {
    /// 비행 제어가 실제로 사용할 검증된 측정값
    pub value: f64,
    /// 이번 값을 읽어온 센서 채널 (주 센서 / 예비 센서)
    pub active_channel: SensorChannel,
    /// 이번 주기에 주 -> 예비 자동 전환이 일어났다면 기록할 안내 문구
    pub failover_notice: Option<String>,
}

/// 물리 센서 1개를 표현하는 내부 구조체
#[derive(Debug, Clone)]
struct SingleSensor {
    name: &'static str,
    unit: &'static str,
    min_valid: f64,
    max_valid: f64,
    fault: FaultInjection,
}

impl SingleSensor {
    fn read(&self, true_value: f64) -> Result<f64, SensorError> {
        let measured = match self.fault {
            FaultInjection::None => true_value,
            FaultInjection::HardwareDisconnect => {
                return Err(SensorError::HardwareFault {
                    sensor_name: self.name,
                    detail: "신호 응답 없음(단선 의심)",
                });
            }
            FaultInjection::CorruptedValue(bad) => bad,
        };

        // NaN, 무한대, 물리 한계 초과 값을 모두 차단합니다.
        if !measured.is_finite() || measured < self.min_valid || measured > self.max_valid {
            return Err(SensorError::OutOfPhysicalRange {
                sensor_name: self.name,
                value: measured,
                min: self.min_valid,
                max: self.max_valid,
                unit: self.unit,
            });
        }

        Ok(measured)
    }
}

/// 주 센서와 예비 센서를 한 쌍으로 묶어 자동 전환(Failover)을 수행하는 이중화 센서
#[derive(Debug, Clone)]
pub struct DualRedundantSensor {
    kind: &'static str,
    unit: &'static str,
    primary: SingleSensor,
    backup: SingleSensor,
    active: SensorChannel,
    failover_count: u32,
    /// 주 센서와 예비 센서 간 허용 가능한 최대 편차 (초과 시 교차 검증으로 급변한 센서 격리)
    max_channel_mismatch: f64,
    /// 직전 제어 주기에서 정상으로 채택된 측정값
    last_valid: Option<f64>,
}

impl DualRedundantSensor {
    pub fn new(
        kind: &'static str,
        unit: &'static str,
        primary_name: &'static str,
        backup_name: &'static str,
        min_valid: f64,
        max_valid: f64,
        max_channel_mismatch: f64,
    ) -> Self {
        Self {
            kind,
            unit,
            primary: SingleSensor {
                name: primary_name,
                unit,
                min_valid,
                max_valid,
                fault: FaultInjection::None,
            },
            backup: SingleSensor {
                name: backup_name,
                unit,
                min_valid,
                max_valid,
                fault: FaultInjection::None,
            },
            active: SensorChannel::Primary,
            failover_count: 0,
            max_channel_mismatch,
            last_valid: None,
        }
    }

    pub fn active_channel(&self) -> SensorChannel {
        self.active
    }

    pub fn failover_count(&self) -> u32 {
        self.failover_count
    }

    /// 테스트/시뮬레이션용으로 주 센서에 고장을 주입합니다.
    pub fn inject_primary_fault(&mut self, fault: FaultInjection) {
        self.primary.fault = fault;
    }

    /// 테스트/시뮬레이션용으로 예비 센서에 고장을 주입합니다.
    pub fn inject_backup_fault(&mut self, fault: FaultInjection) {
        self.backup.fault = fault;
    }

    /// 검증된 측정값을 반환합니다. 주 센서 오류 또는 교차 불일치 시 즉시 예비 센서로 전환합니다.
    pub fn read(&mut self, true_value: f64) -> Result<SensorReading, SensorError> {
        match self.active {
            SensorChannel::Primary => {
                let primary_res = self.primary.read(true_value);
                let backup_res = self.backup.read(true_value);

                match (primary_res, backup_res) {
                    (Ok(p_val), Ok(b_val)) => {
                        if (p_val - b_val).abs() > self.max_channel_mismatch {
                            // 직전 정상값(없으면 0.0)에서 더 크게 튄 센서를 이상치로 판별합니다.
                            let ref_val = self.last_valid.unwrap_or(0.0);
                            if (p_val - ref_val).abs() >= (b_val - ref_val).abs() {
                                self.active = SensorChannel::Backup;
                                self.failover_count = self.failover_count.saturating_add(1);
                                self.last_valid = Some(b_val);
                                let notice = format!(
                                    "{}·{} 값 불일치 감지(주 {:.1} {}, 예비 {:.1} {}) → 급변한 주 센서 격리 및 예비 {} 센서로 자동 전환 완료!",
                                    self.primary.name,
                                    self.backup.name,
                                    p_val,
                                    self.unit,
                                    b_val,
                                    self.unit,
                                    self.kind
                                );
                                return Ok(SensorReading {
                                    value: b_val,
                                    active_channel: SensorChannel::Backup,
                                    failover_notice: Some(notice),
                                });
                            }
                        }

                        self.last_valid = Some(p_val);
                        Ok(SensorReading {
                            value: p_val,
                            active_channel: SensorChannel::Primary,
                            failover_notice: None,
                        })
                    }
                    (Ok(p_val), Err(_)) => {
                        self.last_valid = Some(p_val);
                        Ok(SensorReading {
                            value: p_val,
                            active_channel: SensorChannel::Primary,
                            failover_notice: None,
                        })
                    }
                    (Err(primary_err), Ok(b_val)) => {
                        self.active = SensorChannel::Backup;
                        self.failover_count = self.failover_count.saturating_add(1);
                        self.last_valid = Some(b_val);
                        let notice = format!(
                            "{} 오류 감지({}) → 예비 {} 센서로 무중단 자동 전환 완료!",
                            self.primary.name, primary_err, self.kind
                        );
                        Ok(SensorReading {
                            value: b_val,
                            active_channel: SensorChannel::Backup,
                            failover_notice: Some(notice),
                        })
                    }
                    (Err(_), Err(_)) => Err(SensorError::DualSensorFailure { kind: self.kind }),
                }
            }
            SensorChannel::Backup => match self.backup.read(true_value) {
                Ok(val) => {
                    self.last_valid = Some(val);
                    Ok(SensorReading {
                        value: val,
                        active_channel: SensorChannel::Backup,
                        failover_notice: None,
                    })
                }
                Err(_) => Err(SensorError::DualSensorFailure { kind: self.kind }),
            },
        }
    }
}

/// 로켓 비행 컴퓨터에 연결된 전체 이중화 센서 묶음 (열차폐막 온도 + 좌우/앞뒤 기울기)
#[derive(Debug, Clone)]
pub struct SensorSuite {
    /// 열차폐막 온도 이중화 센서 (허용 범위: 영하 100 ~ 2,500 섭씨, 채널 편차 한계: 120 섭씨)
    pub temperature: DualRedundantSensor,
    /// 로켓 좌우 기울기(롤) 이중화 센서 (허용 범위: -85 ~ +85 도, 채널 편차 한계: 12 도)
    pub tilt: DualRedundantSensor,
    /// 로켓 앞뒤 기울기(피치) 이중화 센서 (허용 범위: -85 ~ +85 도, 채널 편차 한계: 12 도)
    pub pitch_tilt: DualRedundantSensor,
}

impl Default for SensorSuite {
    fn default() -> Self {
        Self::new()
    }
}

impl SensorSuite {
    pub fn new() -> Self {
        Self {
            temperature: DualRedundantSensor::new(
                "온도",
                "섭씨",
                "주 온도 센서",
                "예비 온도 센서",
                -100.0,
                2500.0,
                120.0,
            ),
            tilt: DualRedundantSensor::new(
                "좌우 기울기",
                "도",
                "주 기울기 센서",
                "예비 기울기 센서",
                -85.0,
                85.0,
                12.0,
            ),
            pitch_tilt: DualRedundantSensor::new(
                "앞뒤 기울기",
                "도",
                "주 앞뒤 기울기 센서",
                "예비 앞뒤 기울기 센서",
                -85.0,
                85.0,
                12.0,
            ),
        }
    }
}
