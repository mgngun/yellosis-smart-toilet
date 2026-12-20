# 🚽 Smart Toilet Seat Hub & Yellosis Care Web App

ESP32-S3 기반 스마트토일렛 변좌 허브(**Board 2: `HealthMonitor`**), 발판 체중계(**Board 1: `Scale_Board1`**), 그리고 Web Bluetooth 기반 웹 애플리케이션(**Yellosis Care: `index.html`**)의 통합 동작 시나리오 및 연동 명세 문서입니다.

---

## 1. 시스템 개요 및 하드웨어 아키텍처

본 시스템은 **BLE Dual Role(Client + Server)** 구조를 사용하여, Board 2가 발판 체중계(Board 1)로부터 체중 데이터를 수신하는 동시에 휴대폰 웹앱에 통합 건강 데이터를 실시간 송출합니다.

### 1.1 하드웨어 및 통신 구성

| 구성 요소 | 통신 역할 | 주요 사양 및 핀 / UUID |
| :--- | :--- | :--- |
| **Board 1 (`Scale_Board1`)** | BLE Peripheral | 발판 체중계 (HX711 로드셀)<br>• Service: `000018d0-0000-1000-8000-00805f9b34fb`<br>• Weight Char: `beb5483e-36e1-4688-b7f5-ea07361b26a8` (Notify)<br>• Cmd Char: `beb5483e-36e1-4688-b7f5-ea07361b26a9` (Write) |
| **Board 2 (`HealthMonitor`)** | BLE Dual Role<br>(Client + Server) | 스마트토일렛 변좌 허브 (ESP32-S3 Dev Board)<br>• I2C: `SDA = GPIO 8`, `SCL = GPIO 9` (100kHz)<br>• 착좌 센서 (`XKC-Y25-V`): `GPIO 4` (NC 반전, `LOW`=착좌 / `HIGH`=이석)<br>• WebApp Service: `0000fff0-0000-1000-8000-00805f9b34fb`<br>• Phone Char: `beb5483e-36e1-4688-b7f5-ea07361b26a8` (Read/Write/Notify) |
| **체온 센서** | I2C (`0x5A`) | `MLX90614` 비접촉 적외선 온도 센서 (착좌 시 100ms 간격 폴링) |
| **심박 센서** | I2C (`0x57`) | `MAX30102` PPG 광혈류 센서 (대기 시 `shutDown` ~0.7uA 저전력) |
| **웹앱 (`index.html`)** | BLE Central<br>(Web Bluetooth) | Yellosis Care UI — 실시간 측정/확정 표시, 용변 전·후 비교, 체중 보정 중계, 로컬 스토리지 자동 저장 및 7일 휴지통, CSV 내보내기 |

### 1.2 핵심 타이머 및 임계치 상수

| 상수명 | 설정값 | 역할 및 동작 설명 |
| :--- | :---: | :--- |
| `SEAT_ON_DEBOUNCE_MS` | `300 ms` | 착좌 센서 `LOW` 연속 감지 시 착좌 확정 |
| `SEAT_OFF_DEBOUNCE_MS` | `2,000 ms` | 착좌 센서 `HIGH` 연속 미감지 시 이석 확정 |
| `WEIGHT_ONLY_HOLD_MS` | `30,000 ms` | 체중 확정 후 발판에서 내려온 채 30초 경과 시 무게 단독 종료(`WEIGHT_DONE`) |
| `WEIGH_EMPTY_TIMEOUT_MS` | `60,000 ms` | 발판 무하중 상태 60초 지속 시 Board 1 슬립 & `STANDBY` 복귀 |
| `POST_SESSION_RESET_MS` | `45,000 ms` | 이석(또는 용변 후 체중 확정) 후 45초 경과 시 버퍼 리셋 후 `STANDBY` 복귀 |
| `CALIBRATION_TIMEOUT_MS` | `300,000 ms` | 보정 모드 5분 안전 타임아웃 (자동 `STANDBY` 복귀) |
| `STANDBY_SCAN_GAP_MS` | `2,000 ms` | 대기 중 `Scale_Board1` 주기적 BLE 스캔 간격 (1초 스캔) |
| `CAL_RESCAN_GAP_MS` | `2,500 ms` | 보정 모드 중 Board 1 미연결 시 재스캔 간격 |
| `ADV_ENSURE_GAP_MS` | `3,000 ms` | 휴대폰 미연결 시 `HealthMonitor` 광고 생존 확인 주기 |
| `WEIGHT_MIN_VALID` / `EMPTY` | `1.0 kg` / `0.5 kg` | 유효 하중 인식 기준 / 발판 무하중 판정 기준 |
| `B2_STABLE_TOL` / `REFINE_DELTA` | `0.45 kg` / `0.20 kg` | Board 2 자체 안정화 허용 오차 / 백그라운드 정밀 보정 갱신 기준 |

---

## 2. 전체 상태 머신(State Machine) 및 동작 시나리오

Board 2의 시스템 상태(`SystemState`)는 총 **6개 상태**로 구성되며, Bluedroid의 스캔 종료 후에도 `ensurePhoneAdvertising()`으로 휴대폰 연결용 광고를 상시 유지합니다.

| 상태 (`ST`) | 하드웨어 / 전원 상태 | 주요 동작 및 송출 주기 | 전이 조건 (Next State) |
| :--- | :--- | :--- | :--- |
| **`STANDBY`**<br>(대기) | `MAX30102` 셧다운, Board 1 슬립.<br>`HealthMonitor` 상시 광고 유지. | 2초 간격 `Scale_Board1` 스캔(1초) 및 착좌 인터럽트 감시. 휴대폰 연결 시 1초마다 `STANDBY` 패킷 전송. | • Board 1 연결 성공 → `WEIGHING`<br>• 착좌 확정(0.3s) → `SEATED`<br>• 웹앱 `CAL_START` → `CALIBRATING` |
| **`WEIGHING`**<br>(발판 승강) | Board 1 연결(`B1:1`), 실시간 체중 수신.<br>생체 센서는 셧다운 유지. | 250ms 간격 웹앱 전송. Board 1 안정화(`S:1`) 또는 Board 2 자체 4샘플 허용오차(`0.45kg`) 충족 시 체중 고정. | • 체중 안정화 → `WEIGHT_LOCKED`<br>• 착좌 확정 → `SEATED` (최고값 보완 고정)<br>• 무하중 60s / 연결 끊김 8s → `STANDBY` |
| **`WEIGHT_LOCKED`**<br>(체중 확정) | `lockedWeight` 고정(Latch).<br>발판에서 내려와도 값 유지. | 300ms 간격 고정 체중 전송. 발판 위에서 `0.20kg` 이상 유의미한 정밀 보정값 수신 시 갱신. | • 착좌 확정 → `SEATED`<br>• 무하중 30s 경과 → `WEIGHT_DONE` 전송 후 `STANDBY` |
| **`SEATED`**<br>(이동·착좌) | Board 1 `SLEEP` 명령 및 연결 해제.<br>CPU 160MHz, `MAX30102`/`MLX90614` 활성. | 100ms 간격 실시간 BPM/체온/IR 송출. 심박(1s), 체온(2s 워밍업 후 0.5s) 세션 버퍼(최대 120개) 수집. | • 이석 확정(2.0s `HIGH`) → `DONE`<br>• *(웹앱은 5초 평균 UI 리프레쉬 수행)* |
| **`DONE`**<br>(이석·용변 후) | 생체 센서 즉시 셧다운.<br>`Trimmed Mean`으로 BPM·체온 확정. | `DONE` 패킷 2회 즉시 전송(60ms 간격). 동시에 `Scale_Board1` 재스캔·연결하여 용변 후 체중(`PW`/`PWL`) 측정·고정. 후체중 확정 후 하차 4초 뒤 B1 절전. | • 45초 경과 → 버퍼 리셋 후 `STANDBY`<br>• 재착좌 확정 → `SEATED` (새 세션 시작) |
| **`CALIBRATING`**<br>(체중 보정) | 생체 센서 셧다운, CPU 160MHz.<br>실시간 체중 그대로 표시. | Board 1 연결 시 `CAL_ON` 전송. 웹앱의 `CAL:<kg>`, `TARE` 명령을 Board 1으로 중계하고 응답(`OK`/`ERR`/`TARE_OK`) 반환. | • 웹앱 `CAL_END` → `WEIGHING`<br>• 5분 타임아웃 → `STANDBY` |

---

## 3. BLE 통신 프로토콜 명세

### 3.1 Board 2 → 휴대폰 웹앱 상태 패킷 (Notify)

MTU는 `185`로 설정되며, 공백으로 구분된 `Key:Value` ASCII 문자열(`\r\n` 종료)로 전송됩니다.

```text
ST:<state> B1:<0|1> W:<kg|-> WL:<0|1> PW:<kg|-> PWL:<0|1> BPM:<val|-> BS:<status> T:<temp|NO_TOUCH> Seat:<ON|OFF> CAL:<status> IR:<ir>\r\n
```

| 필드 | 가능한 값 | 설명 |
| :--- | :--- | :--- |
| `ST` | `STANDBY` \| `WEIGHING` \| `WEIGHT_LOCKED` \| `WEIGHT_DONE` \| `SEATED` \| `DONE` \| `CALIBRATING` | 현재 시스템 상태 머신 값 |
| `B1` | `0` \| `1` | Board 1 (`Scale_Board1`) 연결 여부 |
| `W` | 실수(소수 2자리) \| `-` | 용변 전 체중 또는 보정 중 실시간 체중 (kg) |
| `WL` | `0` \| `1` | 용변 전 체중 확정(Latch) 여부 |
| `PW` | 실수(소수 2자리) \| `-` | 용변 후 재측정 체중 (`ST:DONE` 구간에서만 유효) |
| `PWL` | `0` \| `1` | 용변 후 체중 확정 여부 |
| `BPM` | 정수 \| `-` | 현재 또는 확정된 심박수 (`45~180 bpm`) |
| `BS` | `IDLE` \| `STABILIZING` \| `CALIBRATING` \| `MEASURING` \| `NO_FINGER` \| `OK` \| `LOCKED` | `MAX30102` PPG 신호 처리 상태 |
| `T` | 실수(소수 1자리) \| `NO_TOUCH` | 보정된 체온 (°C) 또는 미접촉 상태 |
| `Seat` | `ON` \| `OFF` | `XKC-Y25-V` 착좌 센서 디바운스 확정 상태 |
| `CAL` | `IDLE` \| `WAIT` \| `OK` \| `ERR` \| `TARE_OK` | 보정 응답 상태 (1회 전송 후 `IDLE` 자동 복귀) |
| `IR` | 정수 (`long`) | `MAX30102` 원시 IR 값 (유효 접촉 범위: `3,000 ~ 200,000`) |

### 3.2 양방향 제어 명령어

| 방향 | 명령어 | 동작 설명 |
| :--- | :--- | :--- |
| **Phone → B2** | `CAL_START` | 보정 모드 진입 (`enterCalibrating`) |
| **Phone → B2** | `CAL_END` | 보정 모드 종료 (Board 1에 `CAL_OFF` 전달 후 `WEIGHING` 복귀) |
| **Phone → B2** | `TARE` | 영점 조절 요청 (Board 1에 `TARE` 중계, 응답 시 `TARE_OK`) |
| **Phone → B2** | `CAL:<kg>` | 기준 무게 보정 요청 (예: `CAL:65.00` → Board 1 중계) |
| **Phone → B2** | `PING` | 즉시 현재 상태 패킷 1회 회신 |
| **Phone → B2** | `STANDBY` / `SLEEP` | 강제 대기 모드 전환 (`enterStandby`) |
| **B2 → B1** | `SLEEP` | 발판 체중계 광고 중지 및 슬립 진입 지시 후 BLE 연결 해제 |
| **B2 → B1** | `CAL_ON` / `CAL_OFF` | 발판 체중계 보정 모드 활성화 / 비활성화 지시 |

---

## 4. 센서 신호처리 및 통계 알고리즘

1. **`MAX30102` 심박수(PPG) 검출**
   - IR 원시값이 `3,000 ~ 200,000` 범위일 때 유효 접촉으로 판단하고, 초기 `3초`간 안정화(`STABILIZATION_TIME`)를 거칩니다.
   - DC 제거 필터(`ALPHA_DC = 0.95`) 및 `0.8 / 0.2` 스무딩 후 동적 임계값(`signal_min + (signal_max - signal_min) * 0.4`)으로 피크를 검출합니다.
   - `333ms ~ 1,300ms` 범위의 IBI 버퍼(4개)에서 상·하위 25%를 제외한 평균으로 BPM을 산출하고, 8샘플 이동평균 및 변동폭 제한(`MAX_BPM_CHANGE = 15`, `OUTLIER_THRESHOLD = 30`) 필터를 적용합니다.

2. **`MLX90614` 체온 보정**
   - I2C 충돌 및 NaN 방지를 위해 `getIR()` 이후 `100ms` 간격으로 읽으며, 지수이동평균(`FILTER_ALPHA = 0.2`)을 적용합니다.
   - 객체 온도 `30~42°C` 및 주변 온도 대비 `2.0°C` 이상 차이 시 신체 접촉으로 판정(2초 홀드)하며, 구간별 선형 보정식을 적용합니다:
     - $30^\circ\text{C} \le T_{obj} < 34^\circ\text{C}$: $35.5 + (T_{obj} - 30) \times 0.25 + 0.5$
     - $34^\circ\text{C} \le T_{obj} < 36^\circ\text{C}$: $36.5 + (T_{obj} - 34) \times 0.30 + 0.5$

3. **세션 대표값(Trimmed Mean) 산출**
   - 이석(`DONE`) 시점에는 착좌 중 수집된 심박·체온 버퍼(최대 120개)를 삽입 정렬한 뒤, 샘플이 5개 이상이면 상·하위 10%(최소 1개) 이상치를 제거하고 평균을 계산하여 `lockedBpm`, `lockedTemp`로 확정합니다.

4. **체중 2중 안정화 & 백그라운드 정밀 보정**
   - Board 1 안정화 플래그(`S:1`) 또는 Board 2 자체 4샘플 변동폭(`<= 0.45kg`)으로 1차 체중을 빠르게 확정(Latch)합니다.
   - 발판 위에서 정밀 안정화 값이 `0.20kg` 이상 유의미하게 변동되면 최종 고정값을 갱신합니다.

---

## 5. 웹앱(Yellosis Care) UI·UX 및 데이터 저장

- **자동 연결 및 재연결 루프**: 최초 1회 `[기기 연결]` 승인 후 페이지 로드 시 `getDevices()`로 자동 탐색합니다. 연결 해제나 화면 복귀(`visibilitychange`) 시 `watchAdvertisements()`와 2초 주기 폴링을 병행해 자동 재연결합니다.
- **체중 깜박임 확정**: 체중 확정(`WL:1` 또는 `PWL:1`) 시 `1.3초`간 3회 깜박임(`scaleLockBlink`) 후 확정 스타일(`is-locked`)로 전환됩니다.
- **착좌 중 5초 주기 리프레쉬**: `SEATED` 상태에서 심박·체온 첫 유효값을 즉시 표시한 뒤, 5초 타이머(`refreshBio5Sec`)마다 누적 버퍼 평균을 부드럽게 갱신합니다.
- **용변 전/후 체중 비교 바**: `DONE` 상태에서 발판에 재승강하면 실시간 용변 후 체중(`PW`)과 함께 변화량(`kg` 및 `g`) 비교 바가 표시되며, 확정 시 기존 세션 기록에 `postWeight`, `voidDiff`가 자동 반영됩니다.
- **로컬 저장 및 7일 휴지통**:
  - 저장 키: `yellosis_health_history_v1` / 휴지통 키: `yellosis_health_trash_v1`
  - 삭제된 기록은 **7일간** 휴지통에서 복구 가능하며 이후 자동 영구 삭제됩니다.
  - 페이지네이션(페이지당 5건) 및 UTF-8 BOM 포함 CSV 내보내기(`yellosis_health_history_YYYYMMDD_HHMM.csv`)를 지원합니다.