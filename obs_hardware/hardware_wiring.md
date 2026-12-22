# 🔧 로켓 중앙 장치 OBS(OBC) 하드웨어 설계서 & 배선도

이 문서는 중앙 장치 **OBS(On-Board System / OBC 중앙 비행 컴퓨터)**를 실제 물리 보드(PCB)로 구현할 때의 **시스템 블록도, 핀맵(Pinout), 전원 이중화, 권장 부품표(BOM)**를 정리한 설계서입니다.  
[obs_config.h](../obs_software/obs_config.h)(C 소프트웨어 핀 정의) 및 [tmr_voter_watchdog.v](./tmr_voter_watchdog.v)(FPGA 하드웨어 회로)와 1:1로 대응됩니다.

---

## 1. 중앙 장치 OBS 전체 하드웨어 블록도

```mermaid
flowchart LR
    subgraph SENSORS["이중화 센서 계통"]
        IMU1["주 자세 센서 (Primary IMU · SPI)"]
        IMU2["예비 자세 센서 (Backup IMU · SPI)"]
        TEMP["연소실 열전대 (Thermocouple + ADC)"]
    end

    subgraph CPUS["3중화 비행 컴퓨터 (C 펌웨어)"]
        C1["CPU-1 (MCU / Cortex-R5)"]
        C2["CPU-2 (MCU / Cortex-R5)"]
        C3["CPU-3 (MCU / Cortex-R5)"]
    end

    subgraph FPGA["중앙 FPGA 중재기 (tmr_voter_watchdog.v)"]
        WD["3채널 하드웨어 워치독 (심장박동 감시 -> 리셋 핀)"]
        VOTER["3중화 다수결 투표기 (CDC 동기화 · 병렬 비교)"]
        INTERLOCK["안전 차단 인터록 (과열·기울기·복합 경고)"]
    end

    subgraph ACTUATORS["구동기 및 안전 차단 장치"]
        PWM["엔진 노즐 유압 구동기 (±15도 PWM/CAN)"]
        VALVE["주 엔진 추진제 밸브 (Engine Enable 릴레이)"]
        ABORT["비상정지 안전 차단 릴레이 (Safe Abort 래치)"]
        COOL["비상 냉각수 솔레노이드"]
    end

    IMU1 --> C1 & C2 & C3
    IMU2 --> C1 & C2 & C3
    TEMP --> C1 & C2 & C3
    TEMP --> INTERLOCK

    C1 & C2 & C3 -->|"노즐 명령 (16bit)"| VOTER
    C1 & C2 & C3 -->|"심장박동 핀 (HB)"| WD
    WD -->|"개별 리셋 핀 (RST_N)"| C1 & C2 & C3

    VOTER --> PWM
    VOTER --> INTERLOCK
    INTERLOCK --> VALVE
    INTERLOCK --> ABORT
    C1 --> COOL
```

---

## 2. 소프트웨어 ↔ 하드웨어 핀맵 대응표

| 논리 신호명 | C 소프트웨어 상수 (`obs_config.h`) | FPGA 포트 (`tmr_voter_watchdog.v`) | 방향 | 전기적 특성 및 역할 |
| :--- | :--- | :--- | :---: | :--- |
| CPU-1~3 심장박동 | `PIN_CPU1~3_HEARTBEAT_IN` (`10~12`) | `cpu_hb_in[2:0]` | MCU → FPGA | 매 100ms 토글 (멈추면 워치독 발동) |
| CPU-1~3 강제 리셋 | `PIN_CPU1~3_RESET_N_OUT` (`20~22`) | `cpu_reset_n[2:0]` | FPGA → MCU | Active-Low (`0V` 인가 시 해당 CPU만 즉시 재부팅) |
| CPU-1~3 노즐 명령 | `computed_cmd_x10` | `cpu1~3_cmd[15:0]` | MCU → FPGA | 부호 있는 16비트 고정소수점 (`0.1도` 단위, `-150 ~ +150`) |
| 노즐 구동기 출력 | `PIN_NOZZLE_GIMBAL_PWM_OUT` (`30`) | `voted_nozzle_cmd[15:0]` | FPGA → 구동기 | 50Hz/400Hz PWM 또는 CAN-FD로 유압 짐벌 각도 제어 |
| 주 엔진 점화 허용 | `PIN_ENGINE_VALVE_EN_OUT` (`31`) | `engine_enable_out` | FPGA → 릴레이 | **Fail-Safe 설계**: 신호가 `0`이 되면 스프링 복귀로 밸브 자동 폐쇄 |
| 비상정지 릴레이 | `PIN_SAFE_ABORT_RELAY_OUT` (`32`) | `safe_abort_out` | FPGA → 릴레이 | 이상 발생 시 래치(Latch)되어 리셋 전까지 점화 재투입 원천 차단 |
| 비상 냉각수 밸브 | `PIN_EMERGENCY_COOLANT_OUT` (`33`) | *(MCU 직접/보조 제어)* | MCU → 솔레노이드 | 연소실 과열 시 극저온 냉각수 긴급 분사 |

---

## 3. 전원 이중화 및 내방사선(Fail-Safe) 설계 원칙

1. **3중화 전원 공급 (28V → 5V / 3.3V Ideal Diode ORing)**
   - 배터리 팩 2개 + 지상 외부 전원(발사 직전 분리)을 이상적 다이오드(ORing 컨트롤러)로 묶어 배터리 1개가 단선되어도 중앙 장치가 꺼지지 않습니다.
   - `CPU-1`, `CPU-2`, `CPU-3`는 서로 독립된 DC-DC 컨버터를 사용해 한 대가 합선(Short)되어도 나머지 두 대의 전원이 흔들리지 않습니다.
2. **하드웨어 페일세이프 (Fail-Safe Engine Cutoff)**
   - 주 엔진 밸브는 `engine_enable_out == 1`일 때만 열리는 **상시 닫힘(Normally-Closed)** 솔레노이드/파이로 밸브를 사용합니다.
   - 따라서 중앙 장치 전원이 완전히 끊기거나 FPGA가 `safe_abort_out = 1`을 걸면 물리적으로 즉시 추진제 공급이 차단됩니다.
3. **비동기 신호 동기화 및 글리치 필터 (`tmr_voter_watchdog.v`)**
   - 서로 다른 클럭 도메인의 MCU에서 들어오는 모든 단일 비트 입력에는 **2단 동기화 플립플롭(CDC Synchronizer)**을 배치해 메타스테이빌리티 전파를 억제합니다.
   - 16비트 노즐 명령 버스는 **2클럭 연속 동일할 때만 래치를 갱신**해 버스 전이 도중의 잘못된 값을 차단하고, 소수 격리(`ISOLATE_FILTER_CYCLES = 2`) 및 전원 불일치 비상정지(`DISAGREE_FILTER_CYCLES = 3`)에도 연속 확인 필터를 적용해 1클럭 잡음으로 인한 오차단을 막습니다.

---

## 4. 권장 부품표 (학습용 프로토타입 vs 실제 항공우주급)

| 구성 부품 | 학습/취미 로켓 제작용 (저비용 프로토타입) | 실제 궤도 발사체급 (우주 인증 하드웨어) |
| :--- | :--- | :--- |
| **3중화 CPU × 3** | STM32H743 또는 STM32F405 × 3개 | TI TMS570 (ARM Cortex-R5F Lockstep) 또는 x86 3중화 노드 |
| **중앙 투표·워치독 FPGA** | Lattice iCE40UP5K 또는 Xilinx Artix-7 | Microchip RTG4 / PolarFire (내방사선 플래시 기반 FPGA) |
| **주/예비 자세 센서(IMU)** | Bosch BMI088 × 2개 (진동 내성 우수) | 광섬유 자이로(FOG) + MEMS 3중화 INS |
| **연소실 온도 센서** | K-Type / C-Type 고온 열전대 + MAX31855 | 텅스텐-레늄 열전대 + 이중화 절연 ADC |
| **블랙박스 저장장치** | FRAM (MB85RS2MT, 방사선/충격 내성 우수) | 내방사선 MRAM / MRAM-NOR 이중화 저장소 |
