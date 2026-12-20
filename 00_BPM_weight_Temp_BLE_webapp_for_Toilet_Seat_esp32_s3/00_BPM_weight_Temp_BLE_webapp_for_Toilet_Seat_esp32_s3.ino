/*
 * ============================================================================
 *  SMART TOILET SEAT HUB — Board 2 (ESP32-S3 Dev Board)
 *  구성:
 *    - MLX90614 (체온, I2C SDA=8, SCL=9)
 *    - MAX30102 (심박, I2C SDA=8, SCL=9)
 *    - XKC-Y25-V 착좌센서 (GPIO 4, NC 반전 출력: LOW=착좌/ON, HIGH=이석/OFF)
 *    - BLE Dual Role:
 *        * BLE Client → Board 1 ("Scale_Board1") 스캔·연결·체중수신·보정/절전명령
 *        * BLE Server → 휴대폰 웹앱 ("HealthMonitor") 자동연결·상태/데이터 송출·보정명령 수신
 *
 *  동작 시나리오:
 *    1. 대기(STANDBY): MAX30102 셧다운 상태로 Scale_Board1 주기 스캔 + 착좌 인터럽트 감시
 *       (HealthMonitor BLE 광고/휴대폰 연결은 항상 유지 → 휴대폰이 가까이 오면 언제든 자동 연결)
 *    2. 발판 승강(WEIGHING → WEIGHT_LOCKED): Board1 신호 수신 즉시 연결(B1:1) →
 *       안정화 체중 lockedWeight 고정(Latch) 및 웹앱 전송
 *       - 무게만 재고 내려간 경우: 30초 경과 시 Board1 SLEEP 명령 후 Board2 대기 복귀 (웹앱엔 결정값 유지)
 *    3. 이동·착좌(SEATED): 착좌 감지 즉시 Board1 SLEEP 명령(광고 중지/슬립) + lockedWeight 유지 +
 *       MAX30102/MLX90614 활성화 → 실시간 심박·체온 송출 및 안정 구간 샘플 수집
 *    4. 이석·저장(DONE): 이석(2초 디바운스) 판정 즉시 심박·체온 측정 중지(센서 셧다운) →
 *       안정 구간 평균 결정값(lockedBpm, lockedTemp) + 용변 전 체중(W)을 ST:DONE으로 전송하며
 *       동시에 Board1(Scale_Board1)을 재스캔·연결하여 용변 후 체중(PW/PWL)을 다시 측정·고정
 *    5. 초기화: 이석(또는 용변 후 체중 확정) 후 45초 경과 시 버퍼 리셋 후 STANDBY 복귀 (휴대폰 연결 유지)
 *    6. 체중 보정(CALIBRATING): 웹앱 CAL_START / CAL:<kg> / TARE / CAL_END 명령을 Board1으로 중계
 *
 *  BLE 전송 포맷 (Board2 → WebApp, \r\n 종료):
 *    "ST:<state> B1:<0|1> W:<kg|-> WL:<0|1> PW:<kg|-> PWL:<0|1> BPM:<val|-> BS:<status> T:<temp|NO_TOUCH> Seat:<ON|OFF> CAL:<status> IR:<ir>\r\n"
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <MAX30105.h>
#include <Adafruit_MLX90614.h>
#include <math.h>

// ── 핀 설정 (시나리오 고정) ────────────────────────────────────────────────
#define I2C_SDA             8
#define I2C_SCL             9
#define PRESENCE_SENSOR_PIN 4   // XKC-Y25-V (NC 반전: LOW=착좌 ON, HIGH=이석 OFF)

// ── BLE 식별자 (Phone WebApp 용 Server) ────────────────────────────────────
#define BLE_DEVICE_NAME      "HealthMonitor"
#define PHONE_SERVICE_UUID   "0000fff0-0000-1000-8000-00805f9b34fb"
#define PHONE_CHAR_UUID      "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// ── BLE 식별자 (Board 1 Scale 용 Client) ───────────────────────────────────
#define BOARD1_DEVICE_NAME   "Scale_Board1"
static BLEUUID BOARD1_SERVICE_UUID("000018d0-0000-1000-8000-00805f9b34fb");
static BLEUUID BOARD1_WEIGHT_CHAR_UUID("beb5483e-36e1-4688-b7f5-ea07361b26a8");
static BLEUUID BOARD1_CMD_CHAR_UUID("beb5483e-36e1-4688-b7f5-ea07361b26a9");

// ── 타이머 상수 ────────────────────────────────────────────────────────────
const unsigned long SEAT_ON_DEBOUNCE_MS    = 300;    // 0.3초 연속 감지 시 착좌 확정
const unsigned long SEAT_OFF_DEBOUNCE_MS   = 2000;   // 2.0초 연속 미감지 시 이석 확정
const unsigned long WEIGHT_ONLY_HOLD_MS    = 30000;  // 무게만 재고 내려간 뒤 30초 후 절전
const unsigned long WEIGH_EMPTY_TIMEOUT_MS = 60000;  // 발판 무하중 60초 시 B1 슬립 & 대기 복귀 (B1 1분 슬립과 일치)
const unsigned long POST_SESSION_RESET_MS  = 45000;  // 이석 후 45초 경과 시 리셋 후 대기 복귀 (30~60초)
const unsigned long CALIBRATION_TIMEOUT_MS = 300000; // 보정 모드 5분 안전 타임아웃
const unsigned long STANDBY_SCAN_GAP_MS    = 2000;   // 대기 중 Board1 스캔 간격 (2초)
const unsigned long CAL_RESCAN_GAP_MS      = 2500;   // 보정 모드 중 Board1 미연결 시 재스캔 간격
const unsigned long ADV_ENSURE_GAP_MS      = 3000;   // 미연결 시 HealthMonitor 광고 생존 확인 주기

// ── 시스템 상태 머신 ───────────────────────────────────────────────────────
enum SystemState {
    STATE_STANDBY = 0,
    STATE_WEIGHING,
    STATE_WEIGHT_LOCKED,
    STATE_SEATED,
    STATE_DONE,
    STATE_CALIBRATING
};

SystemState g_state = STATE_STANDBY;
bool g_advActive = false;

// ── 착좌 센서 인터럽트 및 디바운스 ─────────────────────────────────────────
volatile bool g_seatIrqTriggered = false;
unsigned long g_seatLowSinceMs   = 0;
unsigned long g_seatHighSinceMs  = 0;
bool          g_seatConfirmed    = false;

void IRAM_ATTR onSeatFallingISR() {
    g_seatIrqTriggered = true;
}

static inline bool isSeatRawOn() {
    return digitalRead(PRESENCE_SENSOR_PIN) == LOW; // NC 반전 모드
}

// ── BLE Server (Phone WebApp) ──────────────────────────────────────────────
BLEServer*         pServer         = nullptr;
BLECharacteristic* pPhoneChar      = nullptr;
volatile bool      phoneConnected  = false;
bool               oldPhoneConn    = false;
volatile uint16_t  g_phoneConnId   = 0;

volatile bool g_phoneCmdPending    = false;
char          g_phoneCmdBuf[48]    = {0};

// ── BLE Client (Board 1 Scale) ─────────────────────────────────────────────
BLEScan*                 pBLEScan        = nullptr;
BLEClient*               pB1Client       = nullptr;
BLERemoteCharacteristic* pB1WeightChar   = nullptr;
BLERemoteCharacteristic* pB1CmdChar      = nullptr;
BLEAdvertisedDevice*     g_foundB1Device = nullptr;

volatile bool g_b1DeviceFound = false;
volatile bool g_b1Connected   = false;
volatile bool g_b1RxPending   = false;
char          g_b1RxBuf[48]   = {0};

unsigned long g_lastScanMs      = 0;
unsigned long g_b1LastRxMs      = 0;
unsigned long g_lastAdvEnsureMs = 0;

// ── 체중 및 보정 상태 변수 ─────────────────────────────────────────────────
float g_liveWeight            = 0.0f;
float g_peakWeight            = 0.0f;
float g_lockedWeight          = 0.0f;   // 용변 전 확정 체중 (W)
bool  g_weightLocked          = false;

// 용변 후 재측정 체중 (이석 시 STATE_DONE에서 발판 재승강으로 측정·고정, PW)
float g_postLiveWeight        = 0.0f;
float g_postPeakWeight        = 0.0f;
float g_postLockedWeight      = 0.0f;
bool  g_postWeightLocked      = false;
unsigned long g_postEmptyMs   = 0;

const float WEIGHT_MIN_VALID        = 1.0f;   // kg
const float WEIGHT_EMPTY_KG         = 0.5f;   // kg
const float B2_STABLE_TOL           = 0.45f;  // kg (Board1 빠른 안정화와 동일)
const float WEIGHT_REFINE_DELTA_KG  = 0.20f;  // kg (백그라운드 유의미 변화 갱신 기준)
float g_wHist[4]              = {0};
int   g_wHistCount            = 0;

unsigned long g_scaleEmptySinceMs = 0;
unsigned long g_weighStartMs      = 0;
unsigned long g_sessionDoneMs     = 0;
unsigned long g_calStartMs        = 0;

String g_calStatus = "IDLE"; // IDLE, WAIT, OK, ERR, TARE_OK
bool   g_calNotifiedB1 = false;

// ── 세션 대표값(안정 구간 평균) 버퍼 ───────────────────────────────────────
const int MAX_SESSION_SAMPLES = 120;
float g_sessBpmBuf[MAX_SESSION_SAMPLES];
int   g_sessBpmCount = 0;
float g_sessTempBuf[MAX_SESSION_SAMPLES];
int   g_sessTempCount = 0;

int   g_lastValidBpm   = 0;
float g_lastValidTemp  = 0.0f;
int   g_lockedBpm      = 0;
float g_lockedTemp     = 0.0f;

unsigned long g_lastBpmSampleMs  = 0;
unsigned long g_lastTempSampleMs = 0;
unsigned long g_firstTouchMs     = 0;

// ============================================================================
//  MAX30102 — 심박 관련 변수 (기존 검증 알고리즘 유지)
// ============================================================================
MAX30105 particleSensor;
bool g_maxReady    = false;
bool g_bioActive   = false;

const float ALPHA_DC             = 0.95f;
float ir_dc_level                = 0;
float ir_ac_signal_old           = 0;
float smoothed_ac_signal         = 0;
float beatsPerMinute             = 0;
int   beatAvg                    = 0;

float signal_max                 = 0;
float signal_min                 = 0;
float dynamic_threshold          = 0;
const int THRESHOLD_SAMPLES      = 5;
int   threshold_sample_count     = 0;

const int IBI_BUFFER_SIZE        = 4;
long  ibi_buffer[IBI_BUFFER_SIZE] = {0};
int   ibi_buffer_index           = 0;
long  last_beat_detected_time    = 0;
long  last_peak_time             = 0;
bool  beat_is_descending         = false;

unsigned long fingerPlacedTime        = 0;
const unsigned long STABILIZATION_TIME = 3000;
bool  is_stabilizing             = false;

const long MIN_IR_VALUE          = 3000;
const long MAX_IR_VALUE          = 200000;

const int AVG_WINDOW_SIZE        = 8;
float bpmBuffer[AVG_WINDOW_SIZE] = {0};
int   bufferIndex                = 0;

unsigned long noFingerStartTime       = 0;
const unsigned long NO_FINGER_TIMEOUT = 150;

float filtered_bpm               = 0;
bool  first_beat_detected        = false;
float last_valid_bpm             = 0;
const float MAX_BPM_CHANGE       = 15.0f;
int   stable_bpm_count           = 0;
const int REQUIRED_STABLE_COUNT  = 1;
int   initial_measurement_count  = 0;
bool  is_initial_phase           = true;

unsigned long lastBpmUpdateTime       = 0;
const unsigned long BPM_UPDATE_INTERVAL = 1000;
int   currentBpm                 = 0;

float running_average_bpm        = 0;
const int MIN_BEATS_FOR_CALCULATION = 2;
const float OUTLIER_THRESHOLD    = 30.0f;
float recent_bpm_history[5]      = {0};
int   history_index              = 0;
long  g_lastIrValue              = 0;

// ============================================================================
//  MLX90614 — 체온 관련 변수 (기존 검증 알고리즘 유지)
// ============================================================================
Adafruit_MLX90614 mlx;
bool  g_mlxReady                 = false;

float smoothObjectTemp           = 0.0f;
const float FILTER_ALPHA         = 0.2f;

bool  isBodyTouch                = false;
unsigned long lastTouchTime      = 0;
const unsigned long TOUCH_HOLD_TIME = 2000;

const float TEMP_MIN_OBJECT      = 30.0f;
const float TEMP_MAX_OBJECT      = 42.0f;
const float TEMP_MIN_DIFF        = 2.0f;

unsigned long lastTempReadTime        = 0;
const unsigned long TEMP_READ_INTERVAL = 100;
unsigned long lastBleSendTime         = 0;
unsigned long lastBioLogTime          = 0;
float latestAmbient              = 25.0f;
float latestCompensated          = 0.0f;

// ── 전방 선언 ──────────────────────────────────────────────────────────────
void sendStatusToPhone(const char* overrideState = nullptr);
void enterStandby();
void enterSeated();
void enterDone();
void enterCalibrating();
void putBoard1ToSleep();
void bioSensorsWake();
void bioSensorsSleep();

// ============================================================================
//  BLE 콜백 클래스들
// ============================================================================
class PhoneServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pSrv) override {
        phoneConnected = true;
        g_phoneConnId  = pSrv->getConnId();
        Serial.println("[B2][BLE-Phone] Connected");
    }
    void onDisconnect(BLEServer* pSrv) override {
        phoneConnected = false;
        Serial.println("[B2][BLE-Phone] Disconnected");
    }
};

class PhoneCharCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic* pChar) override {
        String rx = String(pChar->getValue().c_str());
        rx.trim();
        if (rx.length() == 0) return;
        strncpy(g_phoneCmdBuf, rx.c_str(), sizeof(g_phoneCmdBuf) - 1);
        g_phoneCmdBuf[sizeof(g_phoneCmdBuf) - 1] = '\0';
        g_phoneCmdPending = true;
    }
};

class B1ClientCallbacks : public BLEClientCallbacks {
    void onConnect(BLEClient* pCli) override {
        Serial.println("[B2][BLE-B1] Client onConnect");
    }
    void onDisconnect(BLEClient* pCli) override {
        g_b1Connected = false;
        pB1WeightChar = nullptr;
        pB1CmdChar    = nullptr;
        Serial.println("[B2][BLE-B1] Client disconnected");
    }
};

class B1ScanCallbacks : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice advertisedDevice) override {
        bool matchName = (advertisedDevice.haveName() &&
                          advertisedDevice.getName() == BOARD1_DEVICE_NAME);
        bool matchSvc  = (advertisedDevice.haveServiceUUID() &&
                          advertisedDevice.isAdvertisingService(BOARD1_SERVICE_UUID));
        if (matchName || matchSvc) {
            Serial.printf("[B2][SCAN] Found Scale_Board1: %s (RSSI %d)\n",
                          advertisedDevice.getAddress().toString().c_str(),
                          advertisedDevice.getRSSI());
            if (g_foundB1Device != nullptr) {
                delete g_foundB1Device;
                g_foundB1Device = nullptr;
            }
            g_foundB1Device = new BLEAdvertisedDevice(advertisedDevice);
            g_b1DeviceFound = true;
            BLEDevice::getScan()->stop();
        }
    }
};

static void b1NotifyCallback(BLERemoteCharacteristic* pChar,
                             uint8_t* pData, size_t length, bool isNotify) {
    if (!pData || length == 0) return;
    size_t copyLen = (length < sizeof(g_b1RxBuf) - 1) ? length : (sizeof(g_b1RxBuf) - 1);
    memcpy(g_b1RxBuf, pData, copyLen);
    g_b1RxBuf[copyLen] = '\0';
    g_b1RxPending = true;
}

// ============================================================================
//  심박 헬퍼 함수 (기존 알고리즘 유지)
// ============================================================================
bool isValidBpm(float bpm) { return (bpm >= 45.0f && bpm <= 180.0f); }

bool isReasonableChange(float newBpm, float lastBpm) {
    if (lastBpm == 0) return true;
    return (fabs(newBpm - lastBpm) <= MAX_BPM_CHANGE);
}

bool isOutlier(float newBpm) {
    if (running_average_bpm == 0) return false;
    return (fabs(newBpm - running_average_bpm) > OUTLIER_THRESHOLD);
}

float applyStableBpmFilter(float newBpm) {
    if (!isValidBpm(newBpm) || isOutlier(newBpm)) return filtered_bpm;

    if (is_initial_phase) {
        initial_measurement_count++;
        if (initial_measurement_count > 0) is_initial_phase = false;
    }

    bpmBuffer[bufferIndex] = newBpm;
    bufferIndex = (bufferIndex + 1) % AVG_WINDOW_SIZE;

    float sum = 0; int validCount = 0;
    for (int i = 0; i < AVG_WINDOW_SIZE; i++) {
        if (bpmBuffer[i] > 0) { sum += bpmBuffer[i]; validCount++; }
    }
    if (validCount < 1) { if (filtered_bpm == 0) filtered_bpm = newBpm; return filtered_bpm; }

    float avg = sum / validCount;
    if (filtered_bpm == 0) {
        filtered_bpm = running_average_bpm = last_valid_bpm = avg;
        stable_bpm_count = 1;
        return filtered_bpm;
    }

    if (!isReasonableChange(avg, last_valid_bpm)) return filtered_bpm;

    float change = fabs(avg - filtered_bpm);
    float alpha  = (change > 15.0f) ? 0.1f : (change > 8.0f) ? 0.2f : 0.4f;
    filtered_bpm = filtered_bpm * (1.0f - alpha) + avg * alpha;

    if (fabs(filtered_bpm - last_valid_bpm) <= 8.0f) stable_bpm_count++;
    else stable_bpm_count = 1;

    if (stable_bpm_count >= REQUIRED_STABLE_COUNT) {
        last_valid_bpm      = filtered_bpm;
        running_average_bpm = running_average_bpm * 0.9f + filtered_bpm * 0.1f;
        recent_bpm_history[history_index] = filtered_bpm;
        history_index       = (history_index + 1) % 5;
        stable_bpm_count    = 0;
    }
    return filtered_bpm;
}

void resetBPMCalculation() {
    ir_dc_level = 0; ir_ac_signal_old = 0; smoothed_ac_signal = 0;
    beat_is_descending = false; signal_max = 0; signal_min = 0;
    dynamic_threshold = 0; threshold_sample_count = 0;
    filtered_bpm = 0; first_beat_detected = false; currentBpm = 0;
    beatAvg = 0; beatsPerMinute = 0;
    lastBpmUpdateTime = 0; last_valid_bpm = 0; stable_bpm_count = 0;
    is_initial_phase = true; initial_measurement_count = 0;
    running_average_bpm = 0;
    for (int i = 0; i < IBI_BUFFER_SIZE; i++) ibi_buffer[i] = 0;
    ibi_buffer_index = 0; last_beat_detected_time = 0; last_peak_time = 0;
    for (int i = 0; i < AVG_WINDOW_SIZE; i++) bpmBuffer[i] = 0;
    bufferIndex = 0;
    for (int i = 0; i < 5; i++) recent_bpm_history[i] = 0;
    history_index = 0;
    g_lastIrValue = 0;
}

void updateDynamicThreshold(float ac_signal) {
    if (threshold_sample_count < THRESHOLD_SAMPLES) {
        if (threshold_sample_count == 0) signal_max = signal_min = ac_signal;
        else {
            if (ac_signal > signal_max) signal_max = ac_signal;
            if (ac_signal < signal_min) signal_min = ac_signal;
        }
        threshold_sample_count++;
        if (threshold_sample_count >= THRESHOLD_SAMPLES)
            dynamic_threshold = signal_min + (signal_max - signal_min) * 0.4f;
    } else {
        signal_max = signal_max * 0.98f;
        if (ac_signal > signal_max) signal_max = ac_signal;
        if (ac_signal < signal_min) signal_min = signal_min * 0.98f + ac_signal * 0.02f;
        dynamic_threshold = signal_min + (signal_max - signal_min) * 0.4f;
    }
}

// ============================================================================
//  체온 보정 함수 (기존 검증 식 유지)
// ============================================================================
float compensateTemp(float objectTemp, float ambientTemp) {
    (void)ambientTemp;
    if (objectTemp < 28.0f || objectTemp > 42.0f) return objectTemp;
    float compensated = objectTemp;
    if      (objectTemp >= 30.0f && objectTemp < 34.0f) compensated = 35.5f + (objectTemp - 30.0f) * 0.25f;
    else if (objectTemp >= 34.0f && objectTemp < 36.0f) compensated = 36.5f + (objectTemp - 34.0f) * 0.30f;
    compensated += 0.5f;
    return (compensated > 42.0f) ? 42.0f : (compensated < 30.0f ? 30.0f : compensated);
}

// ============================================================================
//  통계 헬퍼: 안정 구간 Trimmed Mean 산출
// ============================================================================
float computeTrimmedMean(const float* arr, int n) {
    if (n <= 0) return 0.0f;
    if (n == 1) return arr[0];

    float tmp[MAX_SESSION_SAMPLES];
    int count = (n > MAX_SESSION_SAMPLES) ? MAX_SESSION_SAMPLES : n;
    for (int i = 0; i < count; i++) tmp[i] = arr[i];

    // 삽입 정렬
    for (int i = 1; i < count; i++) {
        float key = tmp[i];
        int j = i - 1;
        while (j >= 0 && tmp[j] > key) {
            tmp[j + 1] = tmp[j];
            j--;
        }
        tmp[j + 1] = key;
    }

    int trim = (count >= 5) ? (count / 10) : 0; // 상/하위 10% 이상치 제거
    if (count >= 5 && trim == 0) trim = 1;
    int start = trim;
    int end   = count - trim;
    if (end <= start) { start = 0; end = count; }

    float sum = 0.0f;
    for (int i = start; i < end; i++) sum += tmp[i];
    return sum / (float)(end - start);
}

void resetSessionBioBuffers() {
    g_sessBpmCount     = 0;
    g_sessTempCount    = 0;
    g_lastValidBpm     = 0;
    g_lastValidTemp    = 0.0f;
    g_lockedBpm        = 0;
    g_lockedTemp       = 0.0f;
    g_lastBpmSampleMs  = 0;
    g_lastTempSampleMs = 0;
    g_firstTouchMs     = 0;
    smoothObjectTemp   = 0.0f;
    isBodyTouch        = false;
    lastTouchTime      = 0;
    latestCompensated  = 0.0f;
}

void resetPostWeightBuffers() {
    g_postLiveWeight   = 0.0f;
    g_postPeakWeight   = 0.0f;
    g_postLockedWeight = 0.0f;
    g_postWeightLocked = false;
    g_postEmptyMs      = 0;
    g_wHistCount       = 0;
}

void resetWeightBuffers() {
    g_liveWeight        = 0.0f;
    g_peakWeight        = 0.0f;
    g_lockedWeight      = 0.0f;
    g_weightLocked      = false;
    g_wHistCount        = 0;
    g_scaleEmptySinceMs = 0;
    resetPostWeightBuffers();
}

// ============================================================================
//  생체 센서 (MAX30102 / MLX90614) 전원 관리
// ============================================================================
void bioSensorsWake() {
    resetBPMCalculation();
    resetSessionBioBuffers();
    noFingerStartTime = millis(); // 첫 접촉 시 안정화 구간(STABILIZATION_TIME) 정상 진입 보장
    is_stabilizing    = false;

    if (g_maxReady) {
        particleSensor.wakeUp();
        particleSensor.setPulseAmplitudeRed(0x0A);
        particleSensor.setPulseAmplitudeIR(0x0A);
        particleSensor.clearFIFO();
    }
    g_bioActive = true;
    Serial.println("[B2][BIO] MAX30102 & MLX90614 ACTIVATED (Seated)");
}

void bioSensorsSleep() {
    if (g_maxReady) {
        particleSensor.setPulseAmplitudeRed(0x00);
        particleSensor.setPulseAmplitudeIR(0x00);
        particleSensor.shutDown(); // ~0.7uA 저전력
    }
    g_bioActive   = false;
    g_lastIrValue = 0;
    Serial.println("[B2][BIO] MAX30102 SHUTDOWN & Temp polling STOPPED");
}

// ============================================================================
//  BLE Server 광고 제어 (HealthMonitor — 항상 검색/자동연결 가능하도록 유지)
// ============================================================================
void startPhoneAdvertising(bool forceRestart = false) {
    if (phoneConnected) return;
    if (forceRestart || !g_advActive) {
        BLEAdvertising* pAdv = BLEDevice::getAdvertising();
        if (pAdv) {
            pAdv->addServiceUUID(PHONE_SERVICE_UUID);
            pAdv->setScanResponse(true);
            pAdv->setMinPreferred(0x06);
            pAdv->start();
            g_advActive = true;
            if (!forceRestart) {
                Serial.println("[B2][BLE-Phone] Advertising STARTED (HealthMonitor)");
            }
        }
    }
}

void ensurePhoneAdvertising() {
    if (!phoneConnected) {
        startPhoneAdvertising(true);
    }
}

// ============================================================================
//  BLE Client (Board 1 연결 / 명령 / 슬립 지시)
// ============================================================================
bool connectToBoard1() {
    if (!g_foundB1Device || !pB1Client) return false;
    if (g_b1Connected && pB1Client->isConnected()) return true;

    Serial.println("[B2][BLE-B1] Connecting to Scale_Board1...");
    delay(40); // 스캔 종료 직후 Bluedroid 상태 안정화 대기
    if (!pB1Client->connect(g_foundB1Device)) {
        Serial.println("[B2][BLE-B1] Connection failed.");
        ensurePhoneAdvertising(); // Bluedroid 클라이언트 연결 시도 후 서버 광고 복구
        return false;
    }

    BLERemoteService* pSvc = pB1Client->getService(BOARD1_SERVICE_UUID);
    if (!pSvc) {
        Serial.println("[B2][BLE-B1] Weight service not found!");
        pB1Client->disconnect();
        ensurePhoneAdvertising();
        return false;
    }

    pB1WeightChar = pSvc->getCharacteristic(BOARD1_WEIGHT_CHAR_UUID);
    if (!pB1WeightChar) {
        Serial.println("[B2][BLE-B1] Weight characteristic not found!");
        pB1Client->disconnect();
        ensurePhoneAdvertising();
        return false;
    }

    if (pB1WeightChar->canNotify()) {
        pB1WeightChar->registerForNotify(b1NotifyCallback);
    }

    pB1CmdChar = pSvc->getCharacteristic(BOARD1_CMD_CHAR_UUID);
    if (!pB1CmdChar) {
        Serial.println("[B2][BLE-B1] Warning: Command char not found.");
    }

    g_b1Connected = true;
    g_b1LastRxMs  = millis();
    ensurePhoneAdvertising(); // B1 연결 완료 후에도 휴대폰 광고 유지 보장
    Serial.println("[B2][BLE-B1] Connected & subscribed to Scale_Board1!");
    return true;
}

bool sendCommandToBoard1(const char* cmd) {
    if (!g_b1Connected || !pB1CmdChar) return false;
    pB1CmdChar->writeValue((uint8_t*)cmd, strlen(cmd), false);
    Serial.printf("[B2][BLE-B1] Sent CMD: %s\n", cmd);
    return true;
}

void putBoard1ToSleep() {
    if (g_b1Connected) {
        sendCommandToBoard1("SLEEP");
        delay(60);
        if (pB1Client && pB1Client->isConnected()) {
            pB1Client->disconnect();
        }
        g_b1Connected = false;
        pB1WeightChar = nullptr;
        pB1CmdChar    = nullptr;
        Serial.println("[B2][BLE-B1] Board1 put to sleep & disconnected.");
    }
    g_b1DeviceFound = false;
}

// ============================================================================
//  상태 전이 함수들
// ============================================================================
const char* stateToStr(SystemState st) {
    switch (st) {
        case STATE_STANDBY:       return "STANDBY";
        case STATE_WEIGHING:      return "WEIGHING";
        case STATE_WEIGHT_LOCKED: return "WEIGHT_LOCKED";
        case STATE_SEATED:        return "SEATED";
        case STATE_DONE:          return "DONE";
        case STATE_CALIBRATING:   return "CALIBRATING";
        default:                  return "STANDBY";
    }
}

void enterStandby() {
    Serial.println("[B2][STATE] >>> STANDBY (Always-Advertising & B1 Scan Mode)");
    bioSensorsSleep();
    putBoard1ToSleep();

    resetWeightBuffers();
    resetSessionBioBuffers();
    g_calStatus     = "IDLE";
    g_calNotifiedB1 = false;
    g_state         = STATE_STANDBY;
    g_lastScanMs    = 0;

    // 휴대폰 연결은 끊지 않고 유지하며, 미연결 상태면 항상 HealthMonitor 광고 유지
    ensurePhoneAdvertising();
    sendStatusToPhone();
}

void enterWeighing() {
    Serial.println("[B2][STATE] >>> WEIGHING (Board1 Connected)");
    bioSensorsSleep();
    resetWeightBuffers();
    resetSessionBioBuffers();
    g_calStatus    = "IDLE";
    g_weighStartMs = millis();
    g_state        = STATE_WEIGHING;
    ensurePhoneAdvertising();
    sendStatusToPhone(); // 즉시 B1:1 상태를 휴대폰 웹앱에 통보
}

void enterSeated() {
    Serial.println("[B2][STATE] >>> SEATED");
    setCpuFrequencyMhz(160);

    // 착좌 직전까지 발판에 하중이 있었으나 미확정 상태였다면 최고값으로 보완 고정
    if (!g_weightLocked && g_peakWeight >= WEIGHT_MIN_VALID) {
        g_lockedWeight = g_peakWeight;
        g_weightLocked = true;
        Serial.printf("[B2][WEIGHT] Best-effort latch on seat: %.2f kg\n", g_lockedWeight);
    }

    // 시나리오: 스마트토일렛에 착석하면 Board1 BLE 광고 중지(슬립)
    putBoard1ToSleep();
    resetPostWeightBuffers();

    // 체온/심박 센서 활성화
    bioSensorsWake();

    g_state = STATE_SEATED;
    ensurePhoneAdvertising();
    sendStatusToPhone();
}

void enterDone() {
    Serial.println("[B2][STATE] >>> DONE (Session Complete, Values Locked)");

    // 시나리오: 일어나면 심박·체온 센서 측정 즉시 멈춤
    bioSensorsSleep();

    // 안정 구간 평균 결정값 계산
    if (g_sessBpmCount >= 2) {
        g_lockedBpm = (int)roundf(computeTrimmedMean(g_sessBpmBuf, g_sessBpmCount));
    } else if (g_sessBpmCount == 1) {
        g_lockedBpm = (int)roundf(g_sessBpmBuf[0]);
    } else {
        g_lockedBpm = g_lastValidBpm;
    }

    if (g_sessTempCount >= 2) {
        g_lockedTemp = computeTrimmedMean(g_sessTempBuf, g_sessTempCount);
    } else if (g_sessTempCount == 1) {
        g_lockedTemp = g_sessTempBuf[0];
    } else {
        g_lockedTemp = g_lastValidTemp;
    }

    Serial.printf("[B2][DONE] Locked => PreWeight: %.2f kg | BPM: %d (%d samples) | Temp: %.1f C (%d samples)\n",
                  g_weightLocked ? g_lockedWeight : 0.0f,
                  g_lockedBpm, g_sessBpmCount,
                  g_lockedTemp, g_sessTempCount);

    // 이석과 동시에 용변 후 체중 측정 대기 시작 (즉시 Board1 재스캔 가능하도록 g_lastScanMs=0)
    resetPostWeightBuffers();
    g_lastScanMs    = 0;
    g_sessionDoneMs = millis();
    g_state         = STATE_DONE;

    // 웹앱 수신 보장을 위해 즉시 2회 전송
    sendStatusToPhone();
    delay(60);
    sendStatusToPhone();
}

void enterCalibrating() {
    Serial.println("[B2][STATE] >>> CALIBRATING");
    setCpuFrequencyMhz(160);
    bioSensorsSleep();
    g_weightLocked  = false; // 보정 중에는 실시간 체중 표시
    g_calStatus     = "IDLE";
    g_calStartMs    = millis();
    g_calNotifiedB1 = false;
    g_state         = STATE_CALIBRATING;
    ensurePhoneAdvertising();

    if (g_b1Connected) {
        sendCommandToBoard1("CAL_ON");
        g_calNotifiedB1 = true;
    }
    sendStatusToPhone();
}

// ============================================================================
//  Board 1 수신 패킷 파싱 (loop 문맥)
// ============================================================================
void processBoard1Packet() {
    if (!g_b1RxPending) return;
    g_b1RxPending = false;

    String msg = String(g_b1RxBuf);
    msg.trim();
    if (msg.length() == 0) return;

    g_b1LastRxMs = millis();

    // 1. 보정 / 영점 응답 처리
    if (msg.startsWith("CAL:OK")) {
        int comma = msg.indexOf(',');
        if (comma > 0) {
            g_liveWeight = msg.substring(comma + 1).toFloat();
        }
        g_calStatus = "OK";
        Serial.printf("[B2][CAL] Board1 calibrated OK (%.2f kg)\n", g_liveWeight);
        sendStatusToPhone();
        return;
    }
    if (msg.startsWith("CAL:ERR")) {
        g_calStatus = "ERR";
        Serial.println("[B2][CAL] Board1 calibration ERROR");
        sendStatusToPhone();
        return;
    }
    if (msg.startsWith("TARE:OK")) {
        g_liveWeight = 0.0f;
        g_calStatus  = "TARE_OK";
        Serial.println("[B2][CAL] Board1 tare OK");
        sendStatusToPhone();
        return;
    }

    // 2. 체중 패킷 파싱 ("W:65.42,S:1" 또는 순수 실수 폴백)
    float w = 0.0f;
    bool b1Stable = false;
    if (msg.startsWith("W:")) {
        int comma = msg.indexOf(',');
        if (comma > 0) {
            w = msg.substring(2, comma).toFloat();
            int sIdx = msg.indexOf("S:");
            if (sIdx >= 0) {
                b1Stable = (msg.substring(sIdx + 2).toInt() == 1);
            }
        } else {
            w = msg.substring(2).toFloat();
        }
    } else {
        w = msg.toFloat();
    }

    if (isnan(w) || w < 0.0f || w > 300.0f) return;
    g_liveWeight = w;

    // 3. 상태별 체중 처리
    if (g_state == STATE_CALIBRATING) {
        // 보정 중에는 실시간 값만 그대로 유지
        return;
    }

    if (g_state == STATE_WEIGHING) {
        if (w >= WEIGHT_MIN_VALID) {
            g_scaleEmptySinceMs = 0;
            if (w > g_peakWeight) g_peakWeight = w;

            // Board2 자체 안정화 보조 판정
            if (g_wHistCount < 4) {
                g_wHist[g_wHistCount++] = w;
            } else {
                for (int i = 0; i < 3; i++) g_wHist[i] = g_wHist[i + 1];
                g_wHist[3] = w;
            }

            bool b2Stable = false;
            if (g_wHistCount >= 4) {
                float mn = g_wHist[0], mx = g_wHist[0], sm = 0;
                for (int i = 0; i < 4; i++) {
                    if (g_wHist[i] < mn) mn = g_wHist[i];
                    if (g_wHist[i] > mx) mx = g_wHist[i];
                    sm += g_wHist[i];
                }
                if ((mx - mn) <= B2_STABLE_TOL) {
                    b2Stable = true;
                    w = sm / 4.0f;
                }
            }

            if (b1Stable || b2Stable) {
                g_lockedWeight = w;
                g_weightLocked = true;
                g_state        = STATE_WEIGHT_LOCKED;
                Serial.printf("[B2][WEIGHT] LOCKED = %.2f kg\n", g_lockedWeight);
                sendStatusToPhone();
            }
        } else {
            g_wHistCount = 0;
            if (g_scaleEmptySinceMs == 0) g_scaleEmptySinceMs = millis();
        }
    } else if (g_state == STATE_WEIGHT_LOCKED) {
        // 발판에서 내려온 경우: 체중 저하 수신 무시 (lockedWeight 유지) 및 무게 단독 종료 타이머 추적
        if (w < WEIGHT_EMPTY_KG) {
            if (g_scaleEmptySinceMs == 0) g_scaleEmptySinceMs = millis();
        } else {
            // 발판 위에 아직 서 있는 상태에서 Board1 백그라운드 정밀 안정화 값이 유의미(>=0.20kg)하게 바뀌면 갱신
            if (g_scaleEmptySinceMs == 0 && b1Stable && w >= WEIGHT_MIN_VALID &&
                fabs(w - g_lockedWeight) >= WEIGHT_REFINE_DELTA_KG) {
                Serial.printf("[B2][WEIGHT] BG-refined lockedWeight: %.2f -> %.2f kg\n",
                              g_lockedWeight, w);
                g_lockedWeight = w;
                sendStatusToPhone();
            }
            g_scaleEmptySinceMs = 0;
        }
    } else if (g_state == STATE_DONE) {
        // ── 이석 직후 용변 후 체중 재측정 및 고정 (PW / PWL) ──
        if (!g_postWeightLocked) {
            g_postLiveWeight = w;
            if (w >= WEIGHT_MIN_VALID) {
                g_postEmptyMs   = 0;
                g_sessionDoneMs = millis(); // 용변 후 측정 중 45초 타임아웃 방지
                if (w > g_postPeakWeight) g_postPeakWeight = w;

                if (g_wHistCount < 4) {
                    g_wHist[g_wHistCount++] = w;
                } else {
                    for (int i = 0; i < 3; i++) g_wHist[i] = g_wHist[i + 1];
                    g_wHist[3] = w;
                }

                bool b2Stable = false;
                if (g_wHistCount >= 4) {
                    float mn = g_wHist[0], mx = g_wHist[0], sm = 0;
                    for (int i = 0; i < 4; i++) {
                        if (g_wHist[i] < mn) mn = g_wHist[i];
                        if (g_wHist[i] > mx) mx = g_wHist[i];
                        sm += g_wHist[i];
                    }
                    if ((mx - mn) <= B2_STABLE_TOL) {
                        b2Stable = true;
                        w = sm / 4.0f;
                    }
                }

                if (b1Stable || b2Stable) {
                    g_postLockedWeight = w;
                    g_postWeightLocked = true;
                    g_sessionDoneMs    = millis(); // 확정 후 45초간 전/후 비교 결과 충분히 노출
                    Serial.printf("[B2][POST-WEIGHT] LOCKED = %.2f kg (Pre: %.2f kg, Diff: %+.2f kg)\n",
                                  g_postLockedWeight,
                                  g_weightLocked ? g_lockedWeight : 0.0f,
                                  g_weightLocked ? (g_postLockedWeight - g_lockedWeight) : 0.0f);
                    sendStatusToPhone();
                }
            } else {
                g_wHistCount = 0;
            }
        } else {
            // 용변 후 체중이 이미 확정된 상태: 내려오면 값 유지 + 백그라운드 정밀 안정화 반영
            if (w < WEIGHT_EMPTY_KG) {
                if (g_postEmptyMs == 0) g_postEmptyMs = millis();
            } else {
                if (g_postEmptyMs == 0 && b1Stable && w >= WEIGHT_MIN_VALID &&
                    fabs(w - g_postLockedWeight) >= WEIGHT_REFINE_DELTA_KG) {
                    Serial.printf("[B2][POST-WEIGHT] BG-refined: %.2f -> %.2f kg\n",
                                  g_postLockedWeight, w);
                    g_postLockedWeight = w;
                    g_sessionDoneMs    = millis();
                    sendStatusToPhone();
                }
                g_postEmptyMs = 0;
            }
        }
    }
}

// ============================================================================
//  Phone WebApp 명령 처리 (loop 문맥)
// ============================================================================
void processPhoneCommand() {
    if (!g_phoneCmdPending) return;
    g_phoneCmdPending = false;

    String cmd = String(g_phoneCmdBuf);
    cmd.trim();
    Serial.printf("[B2][PHONE-CMD] %s\n", cmd.c_str());

    if (cmd == "CAL_START") {
        enterCalibrating();
    } else if (cmd == "CAL_END") {
        g_calStatus = "IDLE";
        if (g_b1Connected) {
            sendCommandToBoard1("CAL_OFF");
            enterWeighing();
        } else {
            // Board1 미연결 시 보정 화면 종료 → 대기 상태로 복귀하되 휴대폰 연결 유지 원할 시 WEIGHT/STANDBY 처리
            g_state = STATE_WEIGHING;
            g_weighStartMs = millis();
            g_scaleEmptySinceMs = millis();
            sendStatusToPhone();
        }
    } else if (cmd == "TARE") {
        g_calStartMs = millis();
        if (g_b1Connected) {
            g_calStatus = "WAIT";
            sendCommandToBoard1("TARE");
        } else {
            g_calStatus = "ERR";
        }
        sendStatusToPhone();
    } else if (cmd.startsWith("CAL:")) {
        g_calStartMs = millis();
        if (g_b1Connected) {
            g_calStatus = "WAIT";
            sendCommandToBoard1(cmd.c_str());
        } else {
            g_calStatus = "ERR";
        }
        sendStatusToPhone();
    } else if (cmd == "PING") {
        sendStatusToPhone();
    } else if (cmd == "STANDBY" || cmd == "SLEEP") {
        enterStandby();
    }
}

// ============================================================================
//  착좌 센서 디바운스 갱신
// ============================================================================
void updateSeatSensor() {
    unsigned long now = millis();
    if (isSeatRawOn()) {
        g_seatHighSinceMs = 0;
        if (g_seatLowSinceMs == 0) g_seatLowSinceMs = now;
        if (!g_seatConfirmed && (now - g_seatLowSinceMs >= SEAT_ON_DEBOUNCE_MS)) {
            g_seatConfirmed = true;
            Serial.println("[B2][SEAT] Confirmed: ON (Seated)");
        }
    } else {
        g_seatLowSinceMs = 0;
        if (g_seatHighSinceMs == 0) g_seatHighSinceMs = now;
        if (g_seatConfirmed && (now - g_seatHighSinceMs >= SEAT_OFF_DEBOUNCE_MS)) {
            g_seatConfirmed = false;
            Serial.println("[B2][SEAT] Confirmed: OFF (Stand up)");
        }
    }
}

// ============================================================================
//  착좌 중 심박(MAX30102) + 체온(MLX90614) 측정 루틴
// ============================================================================
void runBioSensorsLoop() {
    unsigned long now = millis();

    // 1. MAX30102 심박 처리 (먼저 I2C 점유)
    if (g_maxReady) {
        particleSensor.check();
        long irValue = particleSensor.getIR();
        g_lastIrValue = irValue;

        if (irValue > MIN_IR_VALUE && irValue < MAX_IR_VALUE) {
            if (noFingerStartTime != 0) {
                fingerPlacedTime  = now;
                is_stabilizing    = true;
                resetBPMCalculation();
                g_lastIrValue     = irValue;
                noFingerStartTime = 0;
                is_initial_phase  = true;
            }

            if (is_stabilizing && (now - fingerPlacedTime > STABILIZATION_TIME)) {
                is_stabilizing = false;
            }

            if (!is_stabilizing) {
                if (ir_dc_level == 0) ir_dc_level = (float)irValue;
                else ir_dc_level = ir_dc_level * ALPHA_DC + (1.0f - ALPHA_DC) * (float)irValue;

                float raw_ac_signal = (float)irValue - ir_dc_level;
                if (smoothed_ac_signal == 0) smoothed_ac_signal = raw_ac_signal;
                smoothed_ac_signal = smoothed_ac_signal * 0.8f + raw_ac_signal * 0.2f;

                updateDynamicThreshold(smoothed_ac_signal);

                if (threshold_sample_count >= THRESHOLD_SAMPLES) {
                    if (smoothed_ac_signal < ir_ac_signal_old) beat_is_descending = true;

                    if (beat_is_descending && (smoothed_ac_signal > ir_ac_signal_old)) {
                        beat_is_descending = false;
                        long current_time  = (long)now;

                        if (fabs(ir_ac_signal_old) > (dynamic_threshold * 0.5f) &&
                            (current_time - last_peak_time) > 300) {
                            last_peak_time = current_time;

                            if (last_beat_detected_time == 0) {
                                last_beat_detected_time = current_time;
                            } else {
                                long ibi = current_time - last_beat_detected_time;
                                if (ibi > 333 && ibi < 1300) {
                                    ibi_buffer[ibi_buffer_index] = ibi;
                                    ibi_buffer_index = (ibi_buffer_index + 1) % IBI_BUFFER_SIZE;

                                    long tempIBI[IBI_BUFFER_SIZE];
                                    int count = 0;
                                    for (int i = 0; i < IBI_BUFFER_SIZE; i++)
                                        if (ibi_buffer[i] > 0) tempIBI[count++] = ibi_buffer[i];

                                    if (count >= MIN_BEATS_FOR_CALCULATION) {
                                        for (int i = 1; i < count; i++) {
                                            long key = tempIBI[i]; int j = i - 1;
                                            while (j >= 0 && tempIBI[j] > key) {
                                                tempIBI[j + 1] = tempIBI[j];
                                                j--;
                                            }
                                            tempIBI[j + 1] = key;
                                        }
                                        int start = count / 4;
                                        int end   = count - count / 4;
                                        if (end > start) {
                                            long avgIBI = 0;
                                            for (int i = start; i < end; i++) avgIBI += tempIBI[i];
                                            avgIBI /= (end - start);
                                            beatsPerMinute = 60000.0f / (float)avgIBI;

                                            if (beatsPerMinute >= 45.0f && beatsPerMinute <= 180.0f) {
                                                float smoothedBpm = applyStableBpmFilter(beatsPerMinute);
                                                beatAvg = (int)roundf(smoothedBpm);
                                                first_beat_detected = true;
                                            }
                                        }
                                    }
                                }
                                last_beat_detected_time = current_time;
                            }
                        }
                    }
                    ir_ac_signal_old = smoothed_ac_signal;
                }
            }
        } else {
            if (noFingerStartTime == 0) noFingerStartTime = now;
            if ((now - noFingerStartTime) > NO_FINGER_TIMEOUT) {
                resetBPMCalculation();
                is_stabilizing = false;
                beatAvg        = 0;
            }
        }

        // 1초마다 currentBpm 갱신 및 안정 구간 세션 버퍼 기록
        if (now - lastBpmUpdateTime >= BPM_UPDATE_INTERVAL) {
            lastBpmUpdateTime = now;
            currentBpm        = beatAvg;
            if (!is_stabilizing && currentBpm >= 45 && currentBpm <= 180) {
                g_lastValidBpm = currentBpm;
                if (now - g_lastBpmSampleMs >= 1000 && g_sessBpmCount < MAX_SESSION_SAMPLES) {
                    g_lastBpmSampleMs = now;
                    g_sessBpmBuf[g_sessBpmCount++] = (float)currentBpm;
                }
            }
        }
    }

    // 2. MLX90614 체온 처리 (getIR 이후 100ms 간격 — I2C 충돌/NaN 방지)
    if (g_mlxReady && (now - lastTempReadTime >= TEMP_READ_INTERVAL)) {
        lastTempReadTime = now;

        float rawObject = mlx.readObjectTempC();
        float ambient   = mlx.readAmbientTempC();

        if (isnan(rawObject) || rawObject <= 0.0f || rawObject > 85.0f)
            rawObject = (smoothObjectTemp > 0.0f) ? smoothObjectTemp : 25.0f;
        if (isnan(ambient) || ambient <= 0.0f || ambient > 85.0f)
            ambient = latestAmbient;

        latestAmbient = ambient;

        if (smoothObjectTemp == 0.0f || isnan(smoothObjectTemp)) smoothObjectTemp = rawObject;
        smoothObjectTemp = rawObject * FILTER_ALPHA + smoothObjectTemp * (1.0f - FILTER_ALPHA);

        bool currentlyTouching = (smoothObjectTemp >= TEMP_MIN_OBJECT &&
                                  smoothObjectTemp <= TEMP_MAX_OBJECT &&
                                  (smoothObjectTemp - ambient) >= TEMP_MIN_DIFF);

        if (currentlyTouching) {
            if (!isBodyTouch) g_firstTouchMs = now;
            isBodyTouch       = true;
            lastTouchTime     = now;
            latestCompensated = compensateTemp(smoothObjectTemp, ambient);
            g_lastValidTemp   = latestCompensated;

            // 접촉 후 2초 워밍업 이후 안정 구간 샘플 수집 (0.5초 간격)
            if ((now - g_firstTouchMs >= 2000) &&
                (now - g_lastTempSampleMs >= 500) &&
                (g_sessTempCount < MAX_SESSION_SAMPLES)) {
                g_lastTempSampleMs = now;
                g_sessTempBuf[g_sessTempCount++] = latestCompensated;
            }
        } else if (now - lastTouchTime > TOUCH_HOLD_TIME) {
            isBodyTouch = false;
        }
    }

    // 시리얼 디버그 로그 (500ms 간격)
    if (now - lastBioLogTime >= 500) {
        lastBioLogTime = now;
        Serial.printf("[B2][BIO] IR=%ld BPM=%d(cur=%d) | smooth=%.2f amb=%.2f touch=%s comp=%.1f | samples(B=%d,T=%d)\n",
                      g_lastIrValue, beatAvg, currentBpm,
                      smoothObjectTemp, latestAmbient,
                      isBodyTouch ? "YES" : "NO",
                      isBodyTouch ? latestCompensated : 0.0f,
                      g_sessBpmCount, g_sessTempCount);
    }
}

// ============================================================================
//  Phone WebApp으로 상태 패킷 송출
// ============================================================================
void sendStatusToPhone(const char* overrideState) {
    if (!phoneConnected || !pPhoneChar) return;

    const char* stStr = overrideState ? overrideState : stateToStr(g_state);

    // 체중 문자열 결정
    // - 보정 모드(CALIBRATING): 실시간 체중 그대로 전송
    // - 체중 확정(g_weightLocked): 고정 체중 전송 (착좌 전 백그라운드 유의미 갱신 반영, 착좌/이석 후 변경 금지)
    // - 안정화 측정 중(WEIGHING): 안정화 중인 실시간 체중 변화값 그대로 전송
    String wStr = "-";
    if (g_state == STATE_CALIBRATING) {
        wStr = g_b1Connected ? String(g_liveWeight, 2) : "-";
    } else if (g_weightLocked) {
        wStr = String(g_lockedWeight, 2);
    } else if (g_b1Connected && g_liveWeight >= 0.05f) {
        wStr = String(g_liveWeight, 2);
    } else if (g_b1Connected) {
        wStr = "0.00";
    }

    // 용변 후 체중 문자열 결정 (STATE_DONE에서 이석 후 재측정)
    String pwStr = "-";
    if (g_state == STATE_DONE) {
        if (g_postWeightLocked) {
            pwStr = String(g_postLockedWeight, 2);
        } else if (g_b1Connected && g_postLiveWeight >= 0.05f) {
            pwStr = String(g_postLiveWeight, 2);
        } else if (g_b1Connected) {
            pwStr = "0.00";
        }
    }

    // 심박 / 상태 / 체온 문자열 결정
    String bpmStr    = "-";
    String bsStr     = "IDLE";
    String tempStr   = "NO_TOUCH";

    if (g_state == STATE_SEATED) {
        if (g_lastIrValue > MIN_IR_VALUE && g_lastIrValue < MAX_IR_VALUE) {
            if      (is_stabilizing)                             bsStr = "STABILIZING";
            else if (currentBpm > 0)                             { bpmStr = String(currentBpm); bsStr = "OK"; }
            else if (threshold_sample_count < THRESHOLD_SAMPLES) bsStr = "CALIBRATING";
            else                                                 bsStr = "MEASURING";
        } else {
            bsStr = "NO_FINGER";
        }
        tempStr = isBodyTouch ? String(latestCompensated, 1) : "NO_TOUCH";
    } else if (g_state == STATE_DONE) {
        bpmStr  = (g_lockedBpm > 0) ? String(g_lockedBpm) : "-";
        bsStr   = (g_lockedBpm > 0) ? "LOCKED" : "IDLE";
        tempStr = (g_lockedTemp > 0.0f) ? String(g_lockedTemp, 1) : "NO_TOUCH";
    }

    String seatStr = g_seatConfirmed ? "ON" : "OFF";

    char pkt[160];
    snprintf(pkt, sizeof(pkt),
             "ST:%s B1:%d W:%s WL:%d PW:%s PWL:%d BPM:%s BS:%s T:%s Seat:%s CAL:%s IR:%ld\r\n",
             stStr,
             g_b1Connected ? 1 : 0,
             wStr.c_str(),
             g_weightLocked ? 1 : 0,
             pwStr.c_str(),
             g_postWeightLocked ? 1 : 0,
             bpmStr.c_str(),
             bsStr.c_str(),
             tempStr.c_str(),
             seatStr.c_str(),
             g_calStatus.c_str(),
             g_lastIrValue);

    pPhoneChar->setValue((uint8_t*)pkt, strlen(pkt));
    pPhoneChar->notify();

    // 1회성 보정 결과 응답 후 IDLE로 복구
    if (g_calStatus == "OK" || g_calStatus == "ERR" || g_calStatus == "TARE_OK") {
        g_calStatus = "IDLE";
    }
}

// ============================================================================
//  setup()
// ============================================================================
void setup() {
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(100000); // MLX90614 + MAX30102 공용 표준 100kHz

    Serial.begin(115200);
    delay(200);
    Serial.println("=== SMART TOILET SEAT HUB (Board 2, ESP32-S3) ===");

    // 착좌 센서 설정 (NC 반전 모드: LOW=착좌, HIGH=이석)
    pinMode(PRESENCE_SENSOR_PIN, INPUT);
    attachInterrupt(digitalPinToInterrupt(PRESENCE_SENSOR_PIN), onSeatFallingISR, FALLING);

    // MLX90614 초기화 (무한 대기 방지: 3회 재시도)
    for (int i = 0; i < 3; i++) {
        if (mlx.begin()) { g_mlxReady = true; break; }
        delay(100);
    }
    Serial.println(g_mlxReady ? "[OK] MLX90614 initialized" : "[WARN] MLX90614 not found");

    // MAX30102 초기화 (3회 재시도 후 즉시 셧다운 — 착좌 전까지 LED 소등)
    for (int i = 0; i < 3; i++) {
        if (particleSensor.begin(Wire, I2C_SPEED_STANDARD)) { g_maxReady = true; break; }
        delay(100);
    }
    if (g_maxReady) {
        particleSensor.setup(60, 4, 2, 60, 411, 4096);
        bioSensorsSleep();
        Serial.println("[OK] MAX30102 initialized (shutdown until seated)");
    } else {
        Serial.println("[WARN] MAX30102 not found");
    }

    // BLE Dual Role 초기화 (Server + Client)
    BLEDevice::init(BLE_DEVICE_NAME);
    BLEDevice::setMTU(185);

    // 1. BLE Server (HealthMonitor → Phone WebApp)
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new PhoneServerCallbacks());

    BLEService* pService = pServer->createService(PHONE_SERVICE_UUID);
    pPhoneChar = pService->createCharacteristic(
        PHONE_CHAR_UUID,
        BLECharacteristic::PROPERTY_READ  |
        BLECharacteristic::PROPERTY_WRITE |
        BLECharacteristic::PROPERTY_NOTIFY
    );
    pPhoneChar->addDescriptor(new BLE2902());
    pPhoneChar->setCallbacks(new PhoneCharCallbacks());
    pService->start();

    BLEAdvertising* pAdv = BLEDevice::getAdvertising();
    pAdv->addServiceUUID(PHONE_SERVICE_UUID);
    pAdv->setScanResponse(true);
    pAdv->setMinPreferred(0x06);

    // 2. BLE Client + Scanner (Scale_Board1 탐색용, 전역 1회 생성으로 메모리 누수 차단)
    pB1Client = BLEDevice::createClient();
    pB1Client->setClientCallbacks(new B1ClientCallbacks());

    pBLEScan = BLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new B1ScanCallbacks(), true);
    pBLEScan->setInterval(160);
    pBLEScan->setWindow(60);
    pBLEScan->setActiveScan(true);

    // HealthMonitor 광고 즉시 시작 (휴대폰이 언제든 검색·자동 연결 가능)
    startPhoneAdvertising(true);
    Serial.println("[B2][BLE-Phone] Always-On Advertising READY (HealthMonitor)");

    // 부팅 직후: 착좌 센서 초기 상태 로그 및 상태 진입
    bool seatAtBoot = isSeatRawOn();
    Serial.printf("[B2][BOOT] Seat sensor pin(GPIO%d) = %s (%s)\n",
                  PRESENCE_SENSOR_PIN,
                  seatAtBoot ? "LOW" : "HIGH",
                  seatAtBoot ? "SEATED" : "EMPTY");
    if (seatAtBoot) {
        g_seatConfirmed = true;
        enterSeated();
    } else {
        enterStandby();
    }
}

// ============================================================================
//  loop()
// ============================================================================
void loop() {
    unsigned long now = millis();

    // 0. 휴대폰 연결 상태 전환 처리 & 항상 광고 유지
    if (phoneConnected && !oldPhoneConn) {
        oldPhoneConn = true;
        g_advActive  = false;
        Serial.println("[B2][BLE-Phone] Connection confirmed");
        sendStatusToPhone();
    }
    if (!phoneConnected && oldPhoneConn) {
        oldPhoneConn = false;
        delay(120);
        startPhoneAdvertising(true);
        Serial.println("[B2][BLE-Phone] Restarted advertising after disconnect");
    }
    if (!phoneConnected && (now - g_lastAdvEnsureMs >= ADV_ENSURE_GAP_MS)) {
        g_lastAdvEnsureMs = now;
        ensurePhoneAdvertising();
    }

    // 1. 공통 입력 갱신 (착좌센서 디바운스 + Board1 수신 + Phone 명령)
    updateSeatSensor();
    processBoard1Packet();
    processPhoneCommand();

    // ========================================================================
    //  상태별 동작 처리
    // ========================================================================
    switch (g_state) {
        // --------------------------------------------------------------------
        // [단계 1] 대기 (STANDBY): HealthMonitor 광고/연결 유지 + Scale_Board1 주기 스캔 + 착좌 감시
        // --------------------------------------------------------------------
        case STATE_STANDBY: {
            if (g_seatIrqTriggered || g_seatConfirmed || isSeatRawOn()) {
                g_seatIrqTriggered = false;
                if (g_seatConfirmed) {
                    enterSeated();
                    return;
                }
                delay(20);
                return;
            }

            // 휴대폰이 연결되어 있으면 1초마다 STANDBY 상태 전송 (B2 연결 유지 확인용)
            if (phoneConnected && (now - lastBleSendTime >= 1000)) {
                lastBleSendTime = now;
                sendStatusToPhone();
            }

            // 주기적 BLE 스캔으로 Scale_Board1 탐색 (1초 스캔)
            if (now - g_lastScanMs >= STANDBY_SCAN_GAP_MS) {
                g_lastScanMs    = now;
                g_b1DeviceFound = false;
                pBLEScan->start(1, false); // 리턴값 미사용 → Core 2.x/3.x 완벽 호환
                pBLEScan->clearResults();

                // Bluedroid는 스캔 종료 후 서버 광고가 멈출 수 있으므로 즉시 복구
                ensurePhoneAdvertising();

                if (g_b1DeviceFound) {
                    if (connectToBoard1()) {
                        enterWeighing();
                        return;
                    }
                    g_b1DeviceFound = false;
                }
            }
            delay(40);
            break;
        }

        // --------------------------------------------------------------------
        // [단계 2] 발판 승강 (WEIGHING): Board1 체중 수신 & 안정화 대기
        // --------------------------------------------------------------------
        case STATE_WEIGHING: {
            if (g_seatConfirmed) {
                enterSeated();
                return;
            }

            // 250ms 간격으로 실시간 체중을 웹앱에 전송
            if (now - lastBleSendTime >= 250) {
                lastBleSendTime = now;
                sendStatusToPhone();
            }

            // Board1 연결 끊김 또는 무하중 타임아웃 시 대기 복귀
            bool emptyTimeout = (g_scaleEmptySinceMs > 0 && (now - g_scaleEmptySinceMs >= WEIGH_EMPTY_TIMEOUT_MS));
            bool initTimeout  = (!g_weightLocked && g_peakWeight < WEIGHT_MIN_VALID &&
                                 (now - g_weighStartMs >= WEIGH_EMPTY_TIMEOUT_MS));
            bool b1Lost       = (!g_b1Connected && (now - g_b1LastRxMs >= 8000));

            if (emptyTimeout || initTimeout || b1Lost) {
                Serial.println("[B2][WEIGH] Timeout without load/seat -> STANDBY");
                enterStandby();
                return;
            }

            delay(20);
            break;
        }

        // --------------------------------------------------------------------
        // [단계 2→3] 체중 확정 (WEIGHT_LOCKED): 고정 체중 유지, 착좌 대기 또는 무게만 측정 후 절전
        // --------------------------------------------------------------------
        case STATE_WEIGHT_LOCKED: {
            if (g_seatConfirmed) {
                enterSeated();
                return;
            }

            // 300ms 간격으로 고정 체중 전송
            if (now - lastBleSendTime >= 300) {
                lastBleSendTime = now;
                sendStatusToPhone();
            }

            // 무게만 재고 내려간 경우 (Board1이 이미 연결 끊겼거나 발판이 빈 채 30초 경과)
            if (!g_b1Connected && g_scaleEmptySinceMs == 0) {
                g_scaleEmptySinceMs = now;
            }
            if (g_scaleEmptySinceMs > 0 && (now - g_scaleEmptySinceMs >= WEIGHT_ONLY_HOLD_MS)) {
                Serial.println("[B2][WEIGHT_LOCKED] Weight-only session complete -> sleep both boards");
                // 웹앱에 무게 결정값 최종 유지 신호 전송
                sendStatusToPhone("WEIGHT_DONE");
                delay(100);
                sendStatusToPhone("WEIGHT_DONE");
                delay(100);
                enterStandby();
                return;
            }

            delay(20);
            break;
        }

        // --------------------------------------------------------------------
        // [단계 3] 이동·착좌 (SEATED): 고정 체중 유지 + 실시간 심박·체온 측정
        // --------------------------------------------------------------------
        case STATE_SEATED: {
            // 착좌 해제(이석 2초 디바운스 확정) → 즉시 센서 종료 & 결정값 고정
            if (!g_seatConfirmed) {
                enterDone();
                return;
            }

            runBioSensorsLoop();

            // 100ms 간격으로 웹앱에 실시간 데이터 전송
            if (now - lastBleSendTime >= 100) {
                lastBleSendTime = now;
                sendStatusToPhone();
            }

            delay(15); // MAX30102 PPG 처리 주기 유지
            break;
        }

        // --------------------------------------------------------------------
        // [단계 4→5] 이석·용변 후 체중 재측정 (DONE):
        //   - 심박·체온 결정값 고정 노출
        //   - 동시에 Scale_Board1 재스캔·연결 → 발판 승강 시 용변 후 체중(PW/PWL) 측정·고정
        //   - 45초 경과 시 리셋 후 STANDBY 복귀
        // --------------------------------------------------------------------
        case STATE_DONE: {
            // 45초 대기 중 사용자가 다시 착좌하면 새 착좌 세션 시작
            if (g_seatConfirmed) {
                enterSeated();
                return;
            }

            // 용변 후 체중 미확정 & Board1 미연결 시: 즉시/주기적으로 Scale_Board1 스캔·연결
            if (!g_b1Connected && !g_postWeightLocked &&
                (g_lastScanMs == 0 || (now - g_lastScanMs >= STANDBY_SCAN_GAP_MS))) {
                g_lastScanMs    = now;
                g_b1DeviceFound = false;
                pBLEScan->start(1, false);
                pBLEScan->clearResults();
                ensurePhoneAdvertising();

                if (g_b1DeviceFound && connectToBoard1()) {
                    sendStatusToPhone();
                }
            }

            // 용변 후 체중 확정 후 발판에서 내려온 지 4초 경과 시 Board1 절전(배터리 절약, 확정값 유지)
            if (g_b1Connected && g_postWeightLocked && g_postEmptyMs > 0 &&
                (now - g_postEmptyMs >= 4000)) {
                putBoard1ToSleep();
                sendStatusToPhone();
            }

            // 용변 후 실시간 측정 중에는 250ms, 확정/대기 중에는 500ms 간격으로 전송
            unsigned long doneInterval = (g_b1Connected && !g_postWeightLocked) ? 250 : 500;
            if (now - lastBleSendTime >= doneInterval) {
                lastBleSendTime = now;
                sendStatusToPhone();
            }

            // 이석(또는 후체중 확정) 후 45초 경과 시 버퍼 리셋 후 대기 복귀
            if (now - g_sessionDoneMs >= POST_SESSION_RESET_MS) {
                Serial.println("[B2][DONE] 45s elapsed -> resetting buffers & returning to STANDBY");
                enterStandby();
                return;
            }

            delay(30);
            break;
        }

        // --------------------------------------------------------------------
        // [추가 기능] 체중 보정 모드 (CALIBRATING): Board1 연결 유지 + 보정 명령 중계
        // --------------------------------------------------------------------
        case STATE_CALIBRATING: {
            // Board1이 연결되어 있지 않으면 주기적으로 스캔해 연결 시도
            if (!g_b1Connected && (now - g_lastScanMs >= CAL_RESCAN_GAP_MS)) {
                g_lastScanMs    = now;
                g_b1DeviceFound = false;
                pBLEScan->start(1, false);
                pBLEScan->clearResults();
                ensurePhoneAdvertising();

                if (g_b1DeviceFound && connectToBoard1()) {
                    sendCommandToBoard1("CAL_ON");
                    g_calNotifiedB1 = true;
                }
            } else if (g_b1Connected && !g_calNotifiedB1) {
                sendCommandToBoard1("CAL_ON");
                g_calNotifiedB1 = true;
            }

            if (now - lastBleSendTime >= 250) {
                lastBleSendTime = now;
                sendStatusToPhone();
            }

            if (now - g_calStartMs >= CALIBRATION_TIMEOUT_MS) {
                Serial.println("[B2][CAL] Calibration timeout -> STANDBY");
                if (g_b1Connected) sendCommandToBoard1("CAL_OFF");
                enterStandby();
                return;
            }

            delay(20);
            break;
        }
    }
}
