/*
 * ============================================================
 *  SMART TOILET SEAT MONITOR — BPM + 체온 통합 (ESP32-S3 Dev Board)
 *  BPM_ble_only.ino + temp_ble_only.ino 합본 (ESP32-C3 → ESP32-S3 포팅)
 *
 *  BLE 전송 포맷 (한 줄, \r\n 종료):
 *    "BPM:72 Status:OK Temp:36.5\r\n"
 *    "BPM:- Status:MEASURING Temp:NO_TOUCH\r\n"
 *
 *  웹앱(health_monitor_webapp_fixed_5초리프레쉬.html) 파싱:
 *    /BPM:\s*([\d.]+)/      → 심박수
 *    /Status:\s*([A-Z_]+)/  → 상태
 *    /Temp:\s*([\d.]+)/     → 체온 (숫자, 미접촉 시 NO_TOUCH)
 * ============================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <esp_sleep.h>
#include <math.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <MAX30105.h>
#include <Adafruit_MLX90614.h>

// ── I2C 핀 (ESP32-S3 Dev Board 기본 I2C: SDA=8, SCL=9) ───────
#define I2C_SDA 8
#define I2C_SCL 9

// ── 착좌 센서(XKC-Y25-V) 핀설정 (ESP32-S3 RTC_GPIO4, ext0 기상 지원) ──
#define PRESENCE_SENSOR_PIN 4
unsigned long emptySeatStartTime = 0;
const unsigned long EMPTY_SEAT_SLEEP_DELAY = 3000; // 3초 동안 하이(착좌) 신호가 없으면 수면

// ── BLE 식별자 ────────────────────────────────────────────────
#define BLE_DEVICE_NAME     "HealthMonitor"
#define SERVICE_UUID        "0000fff0-0000-1000-8000-00805f9b34fb"
#define CHARACTERISTIC_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"

// ============================================================
//  MAX30102 — 심박 관련 변수 (BPM_ble_only.ino 그대로)
// ============================================================
MAX30105 particleSensor;

const float ALPHA_DC        = 0.95f;
float ir_dc_level           = 0;
float ir_ac_signal_old      = 0;
float smoothed_ac_signal    = 0;
float beatsPerMinute        = 0;
int   beatAvg               = 0;

float signal_max            = 0;
float signal_min            = 0;
float dynamic_threshold     = 0;
const int THRESHOLD_SAMPLES = 5;
int   threshold_sample_count = 0;

const int IBI_BUFFER_SIZE       = 4;
long  ibi_buffer[IBI_BUFFER_SIZE] = {0};
int   ibi_buffer_index          = 0;
long  last_beat_detected_time   = 0;
long  last_peak_time            = 0;
bool  beat_is_descending        = false;

unsigned long fingerPlacedTime       = 0;
const unsigned long STABILIZATION_TIME = 3000;
bool  is_stabilizing            = false;

const long MIN_IR_VALUE         = 3000;
const long MAX_IR_VALUE         = 200000;

const int AVG_WINDOW_SIZE       = 8;
float bpmBuffer[AVG_WINDOW_SIZE];
int   bufferIndex               = 0;

unsigned long noFingerStartTime     = 0;
const unsigned long NO_FINGER_TIMEOUT = 150;

float filtered_bpm              = 0;
bool  first_beat_detected       = false;
float last_valid_bpm            = 0;
const float MAX_BPM_CHANGE      = 15.0f;
int   stable_bpm_count          = 0;
const int REQUIRED_STABLE_COUNT = 1;
int   initial_measurement_count = 0;
bool  is_initial_phase          = true;

unsigned long lastBpmUpdateTime     = 0;
const unsigned long BPM_UPDATE_INTERVAL = 1000;
int   currentBpm                = 0;

float running_average_bpm       = 0;
const int MIN_BEATS_FOR_CALCULATION = 2;
const float OUTLIER_THRESHOLD   = 30.0f;
float recent_bpm_history[5]     = {0};
int   history_index             = 0;

// ============================================================
//  MLX90614 — 체온 관련 변수 (temp_ble_only.ino 그대로)
// ============================================================
Adafruit_MLX90614 mlx;

float smoothObjectTemp          = 0.0f;
const float FILTER_ALPHA        = 0.2f;

bool  isBodyTouch               = false;
unsigned long lastTouchTime     = 0;
const unsigned long TOUCH_HOLD_TIME = 2000;  // 2초 유지 후 해제

const float TEMP_MIN_OBJECT     = 30.0f;
const float TEMP_MAX_OBJECT     = 42.0f;
const float TEMP_MIN_DIFF       = 2.0f;

// 온도 측정 주기 타이머
// ★ 핵심: MAX30102(getIR)와 MLX90614가 같은 I2C 버스 사용
//   두 센서를 같은 루프 tick에서 동시에 읽으면 I2C 충돌 → NaN 발생
//   → 온도는 200ms 간격으로, BPM getIR() 직후가 아닌 별도 타이밍에 읽음
unsigned long lastTempReadTime  = 0;
const unsigned long TEMP_READ_INTERVAL = 100;  // temp_ble_only.ino와 동일한 100ms
unsigned long lastBleSendTime   = 0;
const unsigned long BLE_SEND_INTERVAL  = 100;  // BLE notify 주기 100ms
float latestAmbient             = 25.0f;
float latestCompensated         = 0.0f;

// ============================================================
//  BLE
// ============================================================
BLEServer*         pServer         = NULL;
BLECharacteristic* pCharacteristic = NULL;
bool deviceConnected    = false;
bool oldDeviceConnected = false;

class MyServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer* pSrv) override {
        deviceConnected = true;
        Serial.println("[BLE] 연결됨");
    }
    void onDisconnect(BLEServer* pSrv) override {
        deviceConnected = false;
        Serial.println("[BLE] 연결 해제");
    }
};

// ============================================================
//  심박 헬퍼 함수 (BPM_ble_only.ino 동일)
// ============================================================
bool isValidBpm(float bpm)  { return (bpm >= 45 && bpm <= 180); }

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
    float alpha  = (change > 15) ? 0.1f : (change > 8) ? 0.2f : 0.4f;
    filtered_bpm = filtered_bpm * (1.0f - alpha) + avg * alpha;

    if (fabs(filtered_bpm - last_valid_bpm) <= 8) stable_bpm_count++;
    else stable_bpm_count = 1;

    if (stable_bpm_count >= REQUIRED_STABLE_COUNT) {
        last_valid_bpm        = filtered_bpm;
        running_average_bpm   = running_average_bpm * 0.9f + filtered_bpm * 0.1f;
        recent_bpm_history[history_index] = filtered_bpm;
        history_index         = (history_index + 1) % 5;
        stable_bpm_count      = 0;
    }
    return filtered_bpm;
}

void resetBPMCalculation() {
    ir_dc_level = 0; ir_ac_signal_old = 0; smoothed_ac_signal = 0;
    beat_is_descending = false; signal_max = 0; signal_min = 0;
    dynamic_threshold = 0; threshold_sample_count = 0;
    filtered_bpm = 0; first_beat_detected = false; currentBpm = 0;
    lastBpmUpdateTime = 0; last_valid_bpm = 0; stable_bpm_count = 0;
    is_initial_phase = true; initial_measurement_count = 0;
    running_average_bpm = 0;
    for (int i = 0; i < IBI_BUFFER_SIZE; i++) ibi_buffer[i] = 0;
    ibi_buffer_index = 0; last_beat_detected_time = 0; last_peak_time = 0;
    for (int i = 0; i < AVG_WINDOW_SIZE; i++) bpmBuffer[i] = 0;
    bufferIndex = 0;
    for (int i = 0; i < 5; i++) recent_bpm_history[i] = 0;
    history_index = 0;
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

// ============================================================
//  체온 헬퍼 함수 (temp_ble_only.ino 동일)
// ============================================================
float compensateTemp(float objectTemp, float ambientTemp) {
    if (objectTemp < 28 || objectTemp > 42) return objectTemp;
    float compensated = objectTemp;
    if      (objectTemp >= 30 && objectTemp < 34) compensated = 35.5f + (objectTemp - 30) * 0.25f;
    else if (objectTemp >= 34 && objectTemp < 36) compensated = 36.5f + (objectTemp - 34) * 0.30f;
    compensated += 0.5f;
    return (compensated > 42) ? 42 : (compensated < 30 ? 30 : compensated);
}

// ============================================================
//  setup()
// ============================================================
void setup() {
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(100000); // ESP32-S3: MLX90614(SMBus 100kHz) + MAX30102 공용 표준 속도
    Serial.begin(115200);
    delay(200);
    Serial.println("=== SMART TOILET SEAT MONITOR (ESP32-S3) ===");

    // 착좌 센서 핀 설정 및 절전 모드 웨이크업 설정
    // 알림: 센서의 검은색 선이 GND에 연결되어 반전 출력(NC) 모드로 동작 중입니다.
    // 감지(빨간불) 시 LOW 출력, 미감지 시 HIGH 출력이므로, 0(LOW) 신호가 들어왔을 때 기상하도록 설정합니다.
    pinMode(PRESENCE_SENSOR_PIN, INPUT);
    // ESP32-S3 딥슬립 기상 설정: 4번 핀(RTC_GPIO4)에 0(LOW) 신호가 들어오면 기상 (ext0 사용)
    esp_sleep_enable_ext0_wakeup((gpio_num_t)PRESENCE_SENSOR_PIN, 0);

    // MLX90614
    if (!mlx.begin()) {
        Serial.println("[ERROR] MLX90614 not found");
        while (1) delay(100);
    }
    Serial.println("[OK] MLX90614 initialized");

    // MAX30102 (I2C 속도를 STANDARD로 낮추어 MLX90614와의 충돌/NaN 에러 방지)
    if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
        Serial.println("[ERROR] MAX30102 not found");
        while (1) delay(100);
    }
    particleSensor.setup(60, 4, 2, 60, 411, 4096);
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeIR(0x0A);
    Serial.println("[OK] MAX30102 initialized");

    // BLE (MTU 확장으로 20바이트 초과 패킷 잘림 방지)
    BLEDevice::init(BLE_DEVICE_NAME);
    BLEDevice::setMTU(128);
    pServer = BLEDevice::createServer();
    pServer->setCallbacks(new MyServerCallbacks());

    BLEService* pService = pServer->createService(SERVICE_UUID);
    pCharacteristic = pService->createCharacteristic(
        CHARACTERISTIC_UUID,
        BLECharacteristic::PROPERTY_READ  |
        BLECharacteristic::PROPERTY_WRITE |
        BLECharacteristic::PROPERTY_NOTIFY
    );
    pCharacteristic->addDescriptor(new BLE2902());
    pService->start();

    BLEAdvertising* pAdv = BLEDevice::getAdvertising();
    pAdv->addServiceUUID(SERVICE_UUID);
    pAdv->setScanResponse(true);
    pAdv->setMinPreferred(0x06);
    pAdv->start();
    Serial.println("[BLE] Advertising – HealthMonitor");
}

// ============================================================
//  loop()
// ============================================================
void loop() {
    // ── 착좌 유무 판단 및 딥 슬립 제어 (반전 모드) ────────────────────────
    if (digitalRead(PRESENCE_SENSOR_PIN) == HIGH) { // HIGH = 사람이 일어남(미감지)
        if (emptySeatStartTime == 0) {
            emptySeatStartTime = millis();
        } else if (millis() - emptySeatStartTime > EMPTY_SEAT_SLEEP_DELAY) {
            Serial.println("[SLEEP] 변좌에서 사람이 일어났습니다. 절전 모드로 진입합니다.");

            // MAX30102 LED 소등 및 셧다운 (~0.7uA 저전력)
            particleSensor.setPulseAmplitudeRed(0x00);
            particleSensor.setPulseAmplitudeIR(0x00);
            particleSensor.shutDown();

            delay(50);
            esp_deep_sleep_start();
        }
    } else {
        emptySeatStartTime = 0; // 착좌 중이면 타이머 초기화 (깨어있음 유지)
    }

    // ── BLE 재연결 관리 ─────────────────────────────────────
    if (deviceConnected && !oldDeviceConnected) {
        oldDeviceConnected = true;
        Serial.println("[BLE] 연결 확인");
    }
    if (!deviceConnected && oldDeviceConnected) {
        delay(500);
        pServer->startAdvertising();
        Serial.println("[BLE] 재광고 시작");
        oldDeviceConnected = false;
    }

    // ── 심박 처리 먼저 (getIR로 I2C 점유) ──────────────────
    particleSensor.check();          // FIFO 비우기 — 없으면 버퍼 넘침으로 I2C 장시간 점유
    long irValue = particleSensor.getIR();

    if (irValue > MIN_IR_VALUE && irValue < MAX_IR_VALUE) {
        if (noFingerStartTime != 0) {
            fingerPlacedTime = millis();
            is_stabilizing   = true;
            resetBPMCalculation();
            noFingerStartTime = 0;
            is_initial_phase  = true;
        }

        if (is_stabilizing && (millis() - fingerPlacedTime > STABILIZATION_TIME)) {
            is_stabilizing = false;
        }

        if (!is_stabilizing) {
            // DC 제거
            if (ir_dc_level == 0) ir_dc_level = (float)irValue;
            else ir_dc_level = ir_dc_level * ALPHA_DC + (1.0f - ALPHA_DC) * (float)irValue;

            float raw_ac_signal = (float)irValue - ir_dc_level;

            // 저역통과 필터
            if (smoothed_ac_signal == 0) smoothed_ac_signal = raw_ac_signal;
            smoothed_ac_signal = smoothed_ac_signal * 0.8f + raw_ac_signal * 0.2f;

            updateDynamicThreshold(smoothed_ac_signal);

            if (threshold_sample_count >= THRESHOLD_SAMPLES) {
                if (smoothed_ac_signal < ir_ac_signal_old) beat_is_descending = true;

                if (beat_is_descending && (smoothed_ac_signal > ir_ac_signal_old)) {
                    beat_is_descending = false;
                    long current_time  = millis();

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

                                long tempIBI[IBI_BUFFER_SIZE]; int count = 0;
                                for (int i = 0; i < IBI_BUFFER_SIZE; i++)
                                    if (ibi_buffer[i] > 0) tempIBI[count++] = ibi_buffer[i];

                                if (count >= MIN_BEATS_FOR_CALCULATION) {
                                    // 삽입 정렬
                                    for (int i = 1; i < count; i++) {
                                        long key = tempIBI[i]; int j = i - 1;
                                        while (j >= 0 && tempIBI[j] > key)
                                            { tempIBI[j+1] = tempIBI[j]; j--; }
                                        tempIBI[j+1] = key;
                                    }
                                    int  start = count / 4, end = count - count / 4;
                                    if (end > start) {
                                        long avgIBI = 0;
                                        for (int i = start; i < end; i++) avgIBI += tempIBI[i];
                                        avgIBI /= (end - start);
                                        beatsPerMinute = 60000.0f / avgIBI;

                                        if (beatsPerMinute >= 45 && beatsPerMinute <= 180) {
                                            float smoothedBpm = applyStableBpmFilter(beatsPerMinute);
                                            beatAvg = (int)smoothedBpm;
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
        if (noFingerStartTime == 0) noFingerStartTime = millis();
        if ((millis() - noFingerStartTime) > NO_FINGER_TIMEOUT) {
            resetBPMCalculation();
            is_stabilizing = false;
            beatAvg = 0;
        }
    }

    // ── 체온 처리 (getIR 이후 — I2C 충돌 방지) ──────────────
    // ★ MAX30102 getIR()이 끝난 직후에 MLX90614를 읽어야
    //   같은 I2C 버스에서의 충돌(NaN)을 방지할 수 있음
    unsigned long now = millis();
    if (now - lastTempReadTime >= TEMP_READ_INTERVAL) {
        lastTempReadTime = now;

        float rawObject = mlx.readObjectTempC();
        float ambient   = mlx.readAmbientTempC();

        // ★ NaN 방어: I2C 오류 시 이전 값 유지 (한번 NaN이면 EMA도 영구 NaN)
        if (isnan(rawObject) || rawObject <= 0 || rawObject > 85) rawObject = smoothObjectTemp > 0 ? smoothObjectTemp : 25.0f;
        if (isnan(ambient)   || ambient   <= 0 || ambient   > 85) ambient   = latestAmbient;

        latestAmbient = ambient;

        // EMA 필터 (temp_ble_only.ino 동일)
        if (smoothObjectTemp == 0 || isnan(smoothObjectTemp)) smoothObjectTemp = rawObject;
        smoothObjectTemp = rawObject * FILTER_ALPHA + smoothObjectTemp * (1.0f - FILTER_ALPHA);

        bool currentlyTouching = (smoothObjectTemp >= TEMP_MIN_OBJECT &&
                                   smoothObjectTemp <= TEMP_MAX_OBJECT &&
                                  (smoothObjectTemp - ambient) >= TEMP_MIN_DIFF);

        if (currentlyTouching) {
            isBodyTouch       = true;
            lastTouchTime     = millis();
            latestCompensated = compensateTemp(smoothObjectTemp, ambient);
        } else if (millis() - lastTouchTime > TOUCH_HOLD_TIME) {
            isBodyTouch = false;
        }

        Serial.printf("[TEMP] raw=%.2f smooth=%.2f amb=%.2f diff=%.2f touch=%s comp=%.1f\n",
                      rawObject, smoothObjectTemp, ambient,
                      smoothObjectTemp - ambient,
                      isBodyTouch ? "YES" : "NO",
                      isBodyTouch ? latestCompensated : 0.0f);
    }

    // ── BLE 전송 (100ms마다) ─────────────────────────────────
    if (deviceConnected) {
        unsigned long ct = millis();

        // 3초마다 BPM 캡처
        if (ct - lastBpmUpdateTime >= BPM_UPDATE_INTERVAL) {
            currentBpm        = beatAvg;
            lastBpmUpdateTime = ct;
        }

        // 100ms마다 전송 (temp_ble_only.ino와 동일 주기)
        if (ct - lastBleSendTime >= BLE_SEND_INTERVAL) {
            lastBleSendTime = ct;

        // BPM / Status 결정
            String bpmString    = "-";
            String statusString = "NO_FINGER";
            if (irValue > MIN_IR_VALUE && irValue < MAX_IR_VALUE) {
                if      (is_stabilizing)          statusString = "STABILIZING";
                else if (currentBpm > 0)          { bpmString = String(currentBpm); statusString = "OK"; }
                else if (threshold_sample_count < THRESHOLD_SAMPLES) statusString = "CALIBRATING";
                else                              statusString = "MEASURING";
            }

            // 체온 문자열
            String tempString = isBodyTouch ?
                String(latestCompensated, 1) :
                "NO_TOUCH";

            // 최종 BLE 포맷: "BPM:72 Status:OK Temp:36.5\r\n"
            String bleData = "BPM:" + bpmString +
                             " Status:" + statusString +
                             " Temp:" + tempString + "\r\n";

            pCharacteristic->setValue(bleData.c_str());
            pCharacteristic->notify();

            Serial.print("[BLE] "); Serial.print(bleData);
        } // end BLE_SEND_INTERVAL
    } // end deviceConnected

    delay(15);  // BPM 처리 주기 유지 (BPM_ble_only.ino 동일)
}
