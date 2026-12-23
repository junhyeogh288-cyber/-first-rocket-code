# 🚀 통합 로켓 비행 컴퓨터 통제실 시뮬레이터 (OBC · 스토크 8추력기 · 수심 SOOSIM-V1)

[![Rocket Flight Software CI](https://github.com/junhyeogh288-cyber/-first-rocket-code/actions/workflows/ci.yml/badge.svg)](https://github.com/junhyeogh288-cyber/-first-rocket-code/actions/workflows/ci.yml)

> 별도 서버 설치나 빌드 없이 브라우저에서 바로 실행되는 **순수 HTML / CSS / JavaScript 통합 로켓 관제 시뮬레이터**입니다.  
> 실제 우주 발사체 두뇌 원리인 **3중화 다수결 투표(TMR)**, **스토크 스페이스 스타일 2축 물리 & 8기 원형 추력기(Rust)**, **수심(SOOSIM-V1) 플라즈마 엔진 감시·보호**, 그리고 **임베디드 C · FPGA Verilog** 검증 코드를 한 저장소에 담았습니다.

---

## 🖥️ 통합 웹 대시보드 (3개 탭 구성)

`index.html`을 내 컴퓨터에서 **더블 클릭(`file://`)** 하거나 **GitHub Pages** 웹사이트로 열면 별도 서버 없이 똑같이 3개 탭이 작동합니다.  
(`stoke_replay_data.js`를 `<script>` 태그로 직접 불러와 CORS 보안 오류가 발생하지 않습니다.)

1. **탭 1 — `🚀 중앙 비행 컴퓨터 (기존)`**
   - `CPU-1`, `CPU-2`, `CPU-3` 3중화 다수결 투표(TMR), 워치독 자동 재부팅, 상태 머신, 자동 노즐 균형 제어
   - 회사별 철학 비교 모드: **스페이스X 모드**, **스토크 스페이스 모드**, **정통 항공우주 모드(블루오리진·한화 스타일)**
   - 고장 주입 실험 4종(`방사선 공격`, `CPU 먹통`, `강한 돌풍`, `연소실 과열`) + `비상 냉각수 투입` + 임무 종료 **블랙박스 분석 리포트**

2. **탭 2 — `🛰️ 스토크 재진입 & 8추력기`**
   - Rust 2축 물리 엔진이 생성한 실제 리플레이 데이터 재생 (`재생`/`일시정지`/`처음부터`/`0.5배·1배·2배·4배`/단계 이동 슬라이더)
   - **위에서 내려다본 8개 추력기 원형 게이지**: 고장 추력기는 빨간색 정지(`0%`), 엔진 아웃 보상 가동 중인 이웃 추력기는 밝은 주황색 발광 표시
   - **2축 기울기(앞뒤·좌우) 수평계**, **금속 열차폐막 온도 색상 바(안전 한계 1,200 섭씨)**, **냉각 밸브 & 잔량 게이지(30% 미만 절약 방어 표시)**
   - **1,000회 무작위 스트레스 테스트 생존율 카드**: 전체 착륙 성공률(`72.3%`), 0·1·2·인접 2기 생존율, 최악의 고장 조합 요약

3. **탭 3 — `⚡ 수심(SOOSIM-V1) 엔진 관제`**
   - 핵심 4종 계기판: **PART-01 양극 배럴 온도(`섭씨`)**, **나선형 물 냉각 유량(`%` · `분당 리터`)**, **중앙 음극 방전 전류(`500 암페어` 기준)**, **초전도 자기 노즐 자기장(`3.00 테슬라` 기준)**
   - 실시간 **SOOSIM-V1 단면도 Canvas 시각화**: 플라즈마 제트, 나선형 냉각수 흐름, 자기장 곡선, 치명적 이상 시 **비상 차단 잠금** 오버레이 및 보호 로그 재생

---

## ✨ 핵심 구현 원리

### 1. 중앙 비행 컴퓨터 (`obc.js` / `obs_software/` / `obs_hardware/`)
- **상태 머신**: `[발사대기] → [카운트다운] → [상승중] → [1단 분리 완료]` (위험 시 `[비상정지]`)
- **3중화 CPU 다수결 투표(TMR)**:
```javascript
if (cpu1_cmd == cpu2_cmd)      execute(cpu1_cmd);
else if (cpu2_cmd == cpu3_cmd) execute(cpu2_cmd);
else if (cpu1_cmd == cpu3_cmd) execute(cpu1_cmd);
else                           trigger_safe_abort(); // 3대 모두 불일치 시 즉시 비상정지
```
- **워치독 감시**: 멈춘(프리징) CPU를 감지해 강제 재부팅
- **자동 균형 제어 & 안전 감시**: 돌풍 시 노즐을 반대 방향으로 최대 `±15도` 꺾어 수직 유지, 과열·과도 기울기 시 자동 비상정지

### 2. 스토크 스페이스 스타일 Rust 비행 소프트웨어 (`stoke_rust_fsw/`)
외부 의존성 0개의 순수 Rust 프로젝트이며, **비행 제어 코드와 테스트 전체에서 `.unwrap()`, `.expect()`, `panic!`, `unsafe`를 사용하지 않고** 오직 `Result`와 `match`로만 오류를 처리합니다.

- **2축(앞뒤 피치·좌우 롤) 실제 물리 연동 (`physics_sim.rs`)**: 고정 숫자표 대신 지수 대기 밀도, 공기저항, 8기 합산 추력, 중력, 연료 소모, 공기 마찰 가열 및 복사 냉각을 매 단계 실시간 적분합니다.
- **이중화 센서 자동 전환 (`sensors.rs`)**: 온도·좌우 기울기·앞뒤 기울기 센서를 각각 주/예비로 구성해 이상치(`9,999 섭씨` 등)나 단선 시 예비 센서로 무중단 자동 전환합니다.
- **냉각제 배관 누설 & 30% 미만 절약 방어 모드 (`thermal_shield.rs`)**: 누설로 잔량이 `30%` 아래로 떨어지면 냉각제 소모를 줄이면서 열차폐막 온도를 **섭씨 1,200도 이하**로 방어합니다.
- **8기 추력기 차동 추력 & 엔진 아웃 보상 (`thruster_ring.rs`)**: 3번 추력기 고장 시에도 나머지 7기의 출력을 재분배해 대각선 돌풍을 복구하고 부드럽게 수직 착륙합니다.
- **1,000회 무작위 고장 스트레스 테스트 (`--stress-test`)**: 돌풍, 센서 오류, 0~2기 추력기 고장을 무작위로 조합해 전체 생존율(`72.3%`), 비상안전모드 전환 횟수(`277회`, 추락 `192회`), 최악의 고장 조합(`인접 추력기 1번·8번 동시 고장`)을 요약 출력합니다.
- **수심(SOOSIM-V1) 엔진 감시·제어 모듈 (`soosim_v1.rs`, `--soosim`)**: 양극 배럴 온도, 물 냉각 유량, 방전 전류(`500 암페어`), 초전도 자기장(`3.00 테슬라`)을 감시해 경미한 이상은 **단계적 안전 감속**, 치명적 이상(예: 자기장 퀜치 `1.65 테슬라`)은 **즉시 방전·추진 차단(래치 잠금)** 으로 보호합니다.
- **리플레이 데이터 자동 내보내기 (`replay_export.rs`)**: 실행 시 저장소 루트에 `stoke_replay_data.json`과 `stoke_replay_data.js`를 자동 저장합니다.

---

## 📁 폴더 및 파일 구조

```text
.
├── .github/workflows/ci.yml          # GitHub Actions 4개 언어 자동 테스트(CI) 신호등
├── index.html                        # 통합 3개 탭 웹 대시보드 (OBC · 스토크 · 수심 엔진)
├── style.css                         # 우주 발사 통제실 다크 모드 디자인 및 반응형 스타일
├── obc.js                            # 웹 시뮬레이터: 3중화 CPU 핵심 로직
├── ui.js                             # 웹 시뮬레이터: 3개 탭 전환 및 Canvas 렌더러
├── stoke_replay_data.json            # Rust 실행 결과 통합 리플레이 데이터 (JSON)
├── stoke_replay_data.js              # CORS 없는 브라우저 직접 로드용 리플레이 데이터 (JS)
├── obs_software/                     # 중앙 장치 OBS 임베디드 C 소프트웨어
│   ├── obs_config.h                  #   하드웨어 핀맵, 고정소수점 상수, 안전 한계치
│   ├── obs_core.h                    #   센서 패킷, 3중화 CPU, 순환 블랙박스 구조체
│   ├── obs_core.c                    #   상태 머신, TMR 투표기, 워치독, 이중 센서, PD 제어
│   └── main_sim.c                    #   12종 자동 검증 테스트 러너 (gcc + ASan/UBSan)
├── obs_hardware/                     # 중앙 장치 OBS FPGA Verilog 하드웨어 설계
│   ├── tmr_voter_watchdog.v          #   합성 가능한 Verilog-2001 TMR 투표기·워치독·릴레이
│   ├── tb_tmr_voter_watchdog.v       #   9종 하드웨어 자동 검증 테스트벤치 (iverilog)
│   └── hardware_wiring.md            #   블록도, MCU↔FPGA 핀맵, 전원, 권장 부품표(BOM)
├── tests/
│   └── test_obc.js                   # 웹 시뮬레이터 obc.js 7종 자동 테스트 (Node.js)
├── stoke_rust_fsw/                   # 스토크 스페이스 스타일 2단 재사용 로켓 & 수심 엔진 (Rust)
│   ├── Cargo.toml                    #   외부 의존성 0개 순수 Rust 설정
│   └── src/
│       ├── state.rs                  #   엄격한 비행 상태 머신
│       ├── sensors.rs                #   주/예비 이중화 센서 (온도·좌우 기울기·앞뒤 기울기)
│       ├── thruster_ring.rs          #   8기 원형 추력기 2축 차동 추력 + 엔진 아웃 보상
│       ├── thermal_shield.rs         #   능동 냉각 금속 열차폐막 + 누설 절약 방어 모드
│       ├── physics_sim.rs            #   실제 2축 물리 적분 + 1,000회 몬테카를로 검증
│       ├── soosim_v1.rs              #   수심(SOOSIM-V1) 엔진 전용 감시·보호 제어기
│       ├── replay_export.rs          #   stoke_replay_data.json / .js 자동 저장기
│       └── main.rs                   #   CLI 실행기 & 자동 단위 테스트 18종
└── README.md                         # 프로젝트 소개 및 실행 가이드
```

> 모든 코드와 출력 로그는 초보자도 이해하기 쉽게 친절한 한국어 주석과 직관적인 단위(`미터`, `초속 미터`, `도`, `섭씨`, `테슬라`, `암페어`, `분당 리터`, `%`)로 작성했습니다.

---

## ▶️ 실행 및 자동 테스트 방법

### 1. 웹 대시보드 바로 실행
- 저장소를 내려받은 뒤 `index.html`을 **더블 클릭**해 브라우저에서 바로 엽니다. (또는 GitHub Pages 주소 접속)

### 2. 스토크 & 수심 엔진 Rust 실행 및 테스트 (테스트 18종)
```bash
cd stoke_rust_fsw
cargo clippy --all-targets -- -D warnings -W clippy::unwrap_used -W clippy::expect_used -W clippy::indexing_slicing -W clippy::panic
cargo test                     # 전체 18종 단위 테스트 실행
cargo run                      # 2축 물리 재진입~수직 착륙 시뮬레이션 + 리플레이 저장
cargo run -- --stress-test     # 1,000회 무작위 고장 스트레스 테스트 리포트 + 저장
cargo run -- --soosim          # 수심(SOOSIM-V1) 엔진 감시·보호 시뮬레이션 + 저장
```

### 3. 중앙 장치 OBS 임베디드 C 테스트 (테스트 12종 + ASan/UBSan)
```bash
gcc -O2 -Wall -Wextra -Werror -Wconversion -Wformat-truncation=2 -std=c99 obs_software/obs_core.c obs_software/main_sim.c -o /tmp/obs_test
/tmp/obs_test
```

### 4. 중앙 장치 OBS FPGA Verilog 테스트 (테스트 9종)
```bash
iverilog -g2001 -Wall -o /tmp/voter_sim obs_hardware/tmr_voter_watchdog.v obs_hardware/tb_tmr_voter_watchdog.v
vvp /tmp/voter_sim
```

### 5. 웹 JavaScript 문법 및 단위 테스트 (테스트 7종)
```bash
node --check obc.js && node --check ui.js && node --check stoke_replay_data.js
node tests/test_obc.js
```

### 6. GitHub Actions 자동 테스트(CI)
- `main` 브랜치에 푸시하거나 PR을 열 때마다 `.github/workflows/ci.yml`이 **Rust · C · Verilog · Web JS** 4가지 검사를 자동으로 실행해 맨 위 상태 배지에 신호등(통과/실패)으로 표시합니다.

---

## 🧪 추천 비교 실험 시나리오

1. **탭 1 — 방사선 1발 vs 연속 2발 테스트 (스페이스X 모드)**
   - 이륙 후 `☢️ 우주 방사선 공격`을 1번 누르면 2대 다수결로 방어하고 2초 만에 자동 복구됩니다. 복구 전 한 번 더 누르면 즉시 안전 비상정지가 발동합니다.
2. **탭 2 — 10단계 돌풍 + 3번 추력기 고장 & 17단계 냉각제 절약 방어**
   - 슬라이더를 **10단계**로 옮기면 3번 추력기는 빨간색 꺼짐, 양옆 보상 추력기는 밝은 주황색 발광, 합성 기울기 화살표가 대각선으로 크게 움직입니다.
   - **17단계**로 옮기면 냉각제 잔량이 `30%` 아래로 떨어지며 `냉각제 절약 방어` 배지가 켜집니다.
3. **탭 3 — 수심(SOOSIM-V1) 엔진 감속 → 초전도 퀜치 비상 차단 잠금**
   - **8~10단계** 냉각 유량 저하로 `안전 감속(70% → 55%)`이 동작하고, **17단계**에서 초전도 자기장이 `1.65 테슬라`로 떨어지며 `비상 차단 잠금`이 영구 활성화됩니다.
