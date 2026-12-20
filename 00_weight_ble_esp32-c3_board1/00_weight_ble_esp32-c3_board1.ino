// ============================================================================
//  ESP32-C3 XIAO — Board 1 (발판 체중계, Scale_Board1)
//  하드웨어: 로드셀 4개 + HX711 (DOUT=GPIO3, SCK=GPIO4)
//  기능:
//    1. OLED 디스플레이 코드 제거 (발판 단독 경량화)
//    2. Light Sleep 대기 중 주기적 저전력 웨이크업으로 하중 감지
//       (기존 HX711 DOUT LOW 인터럽트는 10Hz 변환 완료마다 오동작하므로
//        HX711 power_down + 타이머 주기 샘플링으로 실제 하중 인가 시에만 기상)
//    3. 하중 인가 즉시 BLE 광고 재시작 (Board2 기상 트리거) + 15초 유예(WAKE_GRACE_MS)
//    4. 체중 안정화 판정 후 BLE Notify 송출 ("W:65.42,S:1")
//    5. BLE Command Characteristic으로 원격 체중 보정(CAL:<kg>), 영점(TARE),
//       보정모드(CAL_ON/CAL_OFF), 즉시 절전(SLEEP) 지원 + NVS 영구 저장
//    6. 무활동 1분 경과 시 자동 Light Sleep 복귀
// ============================================================================

#include <Arduino.h>
#include "HX711.h"
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "esp_sleep.h"
#include <math.h>

// ===== HX711 핀 설정 (ESP32-C3 XIAO  왼쪽 열: DT=GPIO3, SCK=GPIO4) =====
#define LOADCELL_DOUT_PIN 3 //XIAO ESP32 C3 D1 PIN
#define LOADCELL_SCK_PIN  4 //XIAO ESP32 C3 D2 PIN

HX711 scale;
Preferences prefs;

// ===== 보정 계수 (raw_net / g_scaleFactorKg = kg) =====
// 기존 calibration_factor = -11000.0f 및 * -0.453592f 와 동일한 기본값:
// 11000.0 / 0.453592 = 24250.868f
static const float DEFAULT_SCALE_FACTOR_KG = 24250.87f;
float g_scaleFactorKg = DEFAULT_SCALE_FACTOR_KG;

// ===== BLE (Board1 → Board2) =====
#define BLE_DEVICE_NAME "Scale_Board1"
static BLEUUID WEIGHT_SERVICE_UUID("000018d0-0000-1000-8000-00805f9b34fb");
static BLEUUID WEIGHT_CHAR_UUID("beb5483e-36e1-4688-b7f5-ea07361b26a8");     // READ | NOTIFY
static BLEUUID WEIGHT_CMD_CHAR_UUID("beb5483e-36e1-4688-b7f5-ea07361b26a9"); // WRITE | WRITE_NR

BLEServer         *pServer         = nullptr;
BLEService        *pService        = nullptr;
BLECharacteristic *pWeightChar     = nullptr;
BLECharacteristic *pCmdChar        = nullptr;

volatile bool     deviceConnected    = false;
bool              oldDeviceConnected = false;
volatile uint16_t g_connId           = 0;

// ===== 원격 명령 처리 버퍼 (콜백 → loop 안전 전달) =====
volatile bool g_cmdPending = false;
char          g_cmdBuf[48] = {0};

// ===== 동작 모드 및 슬립 타이머 =====
const unsigned long INACTIVITY_MS = 1UL * 60UL * 1000UL; // 1분 무활동 시 Light Sleep
const unsigned long WAKE_GRACE_MS = 15000UL;             // 기상 후 광고/연결 보장 시간 15초

unsigned long lastActivityMs = 0;
unsigned long wakeResumeMs   = 0;

bool g_calibratingMode = false;
bool g_sleepRequested  = false;

// ===== 하중 감지 / 2단계 안정화 파라미터 =====
const float         WAKE_WEIGHT_THRESHOLD     = 0.8f;    // kg (1kg 보정 분동 및 인체 모두 감지)
const float         ACTIVITY_WEIGHT_THRESHOLD = 0.5f;    // kg (하강 판정)
const float         ACTIVITY_DELTA            = 0.10f;   // kg

// 1단계: 빠른 안정화 (보통 1.5~2.5초, 최대 4.5초 이내 무조건 1차 확정)
const int           STABLE_WINDOW_SIZE        = 4;       // 연속 4회 (~1.3초)
const float         FAST_STABLE_TOLERANCE_KG  = 0.45f;   // 인체 미세 흔들림 허용 편차 (kg)
const unsigned long MAX_FAST_STABLE_MS        = 4500UL;  // 5초 이내 확정 보장 상한 (4.5초)

// 2단계: 확정 후 백그라운드 정밀 안정화 (유의미한 변화 시에만 갱신)
const int           BG_WINDOW_SIZE            = 6;       // 백그라운드 6샘플 (~2초)
const float         BG_STABLE_TOLERANCE_KG    = 0.25f;   // 백그라운드 정밀 안정 편차 (kg)
const float         BG_SIGNIFICANT_DELTA_KG   = 0.20f;   // 유의미한 변화 기준 (kg)

float         g_lastWeight         = 0.0f;
float         g_smoothLiveWeight   = 0.0f;
float         g_lastActiveWeight   = 0.0f;
unsigned long g_loadStartMs        = 0;

float g_stableBuf[STABLE_WINDOW_SIZE] = {0};
int   g_stableCount      = 0;
bool  g_isWeightStable   = false;
float g_stableWeight     = 0.0f;

float g_bgBuf[BG_WINDOW_SIZE] = {0};
int   g_bgCount          = 0;

// ===== 함수 선언 =====
void sendWeightPacket(float kg, bool isStable);
void sendRawNotify(const String &msg);

// ===== BLE 서버 콜백 =====
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pSrv) override {
    deviceConnected = true;
    g_connId = pSrv->getConnId();
    Serial.println("[B1][BLE] Board2 connected!");
  }

  void onDisconnect(BLEServer *pSrv) override {
    deviceConnected = false;
    Serial.println("[B1][BLE] Board2 disconnected.");
  }
};

// ===== BLE 명령 수신 콜백 (Board2 → Board1) =====
class MyCmdCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    String rx = String(pChar->getValue().c_str());
    rx.trim();
    if (rx.length() == 0) return;

    // 콜백 내 무거운 작업 방지: 버퍼에 복사 후 loop()에서 처리
    strncpy(g_cmdBuf, rx.c_str(), sizeof(g_cmdBuf) - 1);
    g_cmdBuf[sizeof(g_cmdBuf) - 1] = '\0';
    g_cmdPending = true;
  }
};

// ===== NVS 보정값 로드/저장 =====
void loadCalibrationFactor() {
  prefs.begin("scale_cal", true); // read-only
  float saved = prefs.getFloat("factor_kg", DEFAULT_SCALE_FACTOR_KG);
  prefs.end();

  if (!isnan(saved) && fabs(saved) > 100.0f && fabs(saved) < 1e7f) {
    g_scaleFactorKg = saved;
    Serial.printf("[B1][CAL] Loaded factor_kg = %.2f\n", g_scaleFactorKg);
  } else {
    g_scaleFactorKg = DEFAULT_SCALE_FACTOR_KG;
    Serial.printf("[B1][CAL] Using default factor_kg = %.2f\n", g_scaleFactorKg);
  }
}

void saveCalibrationFactor(float factor) {
  prefs.begin("scale_cal", false); // read-write
  prefs.putFloat("factor_kg", factor);
  prefs.end();
  Serial.printf("[B1][CAL] Saved factor_kg = %.2f to NVS\n", factor);
}

// ===== 체중 측정 헬퍼 =====
float measureWeightOnce(uint8_t samples = 5) {
  if (!scale.wait_ready_timeout(250)) {
    return g_lastWeight;
  }
  float rawNet = scale.get_value(samples); // (raw - offset)
  if (fabs(g_scaleFactorKg) < 1.0f) return 0.0f;
  float kg = rawNet / g_scaleFactorKg;
  if (kg < 0.0f) kg = 0.0f;
  return kg;
}

void resetStabilityTracker() {
  g_stableCount      = 0;
  g_bgCount          = 0;
  g_isWeightStable   = false;
  g_stableWeight     = 0.0f;
  g_loadStartMs      = 0;
  g_smoothLiveWeight = 0.0f;
  for (int i = 0; i < STABLE_WINDOW_SIZE; i++) g_stableBuf[i] = 0.0f;
  for (int i = 0; i < BG_WINDOW_SIZE; i++) g_bgBuf[i] = 0.0f;
}

static float computeWindowTrimmedMean(const float *buf, int count, float *outMin, float *outMax) {
  float minW = buf[0];
  float maxW = buf[0];
  float sumW = 0.0f;
  for (int i = 0; i < count; i++) {
    if (buf[i] < minW) minW = buf[i];
    if (buf[i] > maxW) maxW = buf[i];
    sumW += buf[i];
  }
  if (outMin) *outMin = minW;
  if (outMax) *outMax = maxW;
  if (count >= 4) {
    return (sumW - minW - maxW) / (float)(count - 2);
  }
  return sumW / (float)count;
}

void updateStability(float weight) {
  // 발판에서 완전히 내려오면(< 0.5kg) 안정화 고정 해제 (원점 복귀)
  if (weight < ACTIVITY_WEIGHT_THRESHOLD) {
    resetStabilityTracker();
    return;
  }

  if (weight < WAKE_WEIGHT_THRESHOLD) {
    return;
  }

  unsigned long now = millis();
  if (g_loadStartMs == 0) {
    g_loadStartMs = now;
  }

  // ── 2단계: 이미 1차 확정된 상태 → 백그라운드 정밀 안정화 지속 수행 ──
  if (g_isWeightStable) {
    if (g_bgCount < BG_WINDOW_SIZE) {
      g_bgBuf[g_bgCount++] = weight;
    } else {
      for (int i = 0; i < BG_WINDOW_SIZE - 1; i++) g_bgBuf[i] = g_bgBuf[i + 1];
      g_bgBuf[BG_WINDOW_SIZE - 1] = weight;
    }

    if (g_bgCount >= BG_WINDOW_SIZE) {
      float bgMin = 0.0f, bgMax = 0.0f;
      float refined = computeWindowTrimmedMean(g_bgBuf, BG_WINDOW_SIZE, &bgMin, &bgMax);
      if ((bgMax - bgMin) <= BG_STABLE_TOLERANCE_KG) {
        if (fabs(refined - g_stableWeight) >= BG_SIGNIFICANT_DELTA_KG) {
          Serial.printf("[B1][BG-REFINE] Significant change: %.2f -> %.2f kg\n",
                        g_stableWeight, refined);
          g_stableWeight = refined;
          g_bgCount = 0; // 갱신 후 다음 백그라운드 윈도우 새로 수집
        }
      }
    }
    return;
  }

  // ── 1단계: 빠른 안정화 (보통 1.5~2.5초, 최대 4.5초 강제 확정) ──
  if (g_stableCount < STABLE_WINDOW_SIZE) {
    g_stableBuf[g_stableCount++] = weight;
  } else {
    for (int i = 0; i < STABLE_WINDOW_SIZE - 1; i++) {
      g_stableBuf[i] = g_stableBuf[i + 1];
    }
    g_stableBuf[STABLE_WINDOW_SIZE - 1] = weight;
  }

  if (g_stableCount >= STABLE_WINDOW_SIZE) {
    float minW = 0.0f, maxW = 0.0f;
    float avgW = computeWindowTrimmedMean(g_stableBuf, g_stableCount, &minW, &maxW);
    bool withinTol = ((maxW - minW) <= FAST_STABLE_TOLERANCE_KG);
    bool timedOut  = ((now - g_loadStartMs) >= MAX_FAST_STABLE_MS);

    if (withinTol || timedOut) {
      g_isWeightStable = true;
      g_stableWeight   = avgW;
      g_bgCount        = 0;
      Serial.printf("[B1][STABLE] Fast-locked (%s, %lums) = %.2f kg\n",
                    withinTol ? "stable" : "timeout",
                    now - g_loadStartMs,
                    g_stableWeight);
    }
  }
}

void sendRawNotify(const String &msg) {
  if (!pWeightChar) return;
  pWeightChar->setValue((uint8_t *)msg.c_str(), msg.length());
  if (deviceConnected) {
    pWeightChar->notify();
  }
}

void sendWeightPacket(float kg, bool isStable) {
  float outKg = (kg < 0.05f) ? 0.00f : kg;
  char pkt[24];
  snprintf(pkt, sizeof(pkt), "W:%.2f,S:%d", outKg, isStable ? 1 : 0);
  sendRawNotify(String(pkt));
}

// ===== 원격 명령 처리 (loop 문맥에서 실행) =====
void handlePendingCommand() {
  if (!g_cmdPending) return;
  g_cmdPending = false;

  String cmd = String(g_cmdBuf);
  cmd.trim();
  Serial.printf("[B1][CMD] Received: %s\n", cmd.c_str());

  lastActivityMs = millis();

  if (cmd == "CAL_ON") {
    g_calibratingMode = true;
    resetStabilityTracker();
    Serial.println("[B1][CAL] Calibration mode ON");
  } else if (cmd == "CAL_OFF") {
    g_calibratingMode = false;
    resetStabilityTracker();
    Serial.println("[B1][CAL] Calibration mode OFF");
  } else if (cmd == "TARE") {
    Serial.println("[B1][CAL] Running tare...");
    if (scale.wait_ready_timeout(300)) {
      scale.tare(10);
      g_lastWeight = 0.0f;
      resetStabilityTracker();
      sendRawNotify("TARE:OK");
      Serial.println("[B1][CAL] Tare complete.");
    } else {
      sendRawNotify("CAL:ERR");
      Serial.println("[B1][CAL] Tare failed (HX711 not ready).");
    }
  } else if (cmd.startsWith("CAL:")) {
    float knownKg = cmd.substring(4).toFloat();
    if (knownKg < 0.5f || knownKg > 250.0f) {
      Serial.printf("[B1][CAL] Invalid knownKg: %.2f\n", knownKg);
      sendRawNotify("CAL:ERR");
      return;
    }

    if (!scale.wait_ready_timeout(300)) {
      Serial.println("[B1][CAL] HX711 not ready for calibration.");
      sendRawNotify("CAL:ERR");
      return;
    }

    // 15회 평균 raw net 값으로 정확한 보정 계수 산출
    float rawNet = scale.get_value(15);
    if (fabs(rawNet) < 500.0f) {
      Serial.printf("[B1][CAL] Load too small (rawNet=%.1f). Place weight first!\n", rawNet);
      sendRawNotify("CAL:ERR");
      return;
    }

    float newFactor = rawNet / knownKg;
    if (isnan(newFactor) || isinf(newFactor) || fabs(newFactor) < 100.0f) {
      sendRawNotify("CAL:ERR");
      return;
    }

    g_scaleFactorKg = newFactor;
    saveCalibrationFactor(g_scaleFactorKg);
    resetStabilityTracker();

    // 보정 직후 검증 측정
    float verifiedKg = measureWeightOnce(5);
    g_lastWeight = verifiedKg;

    char resp[28];
    snprintf(resp, sizeof(resp), "CAL:OK,%.2f", verifiedKg);
    sendRawNotify(String(resp));
    Serial.printf("[B1][CAL] Calibrated! known=%.2f kg, newFactor=%.2f, verified=%.2f kg\n",
                  knownKg, g_scaleFactorKg, verifiedKg);
  } else if (cmd == "SLEEP") {
    Serial.println("[B1][CMD] SLEEP requested by Board2.");
    g_calibratingMode = false;
    g_sleepRequested  = true;
  }
}

// ===== BLE 광고 안전 시작 헬퍼 =====
void startBoard1Advertising() {
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  if (adv) {
    adv->addServiceUUID(WEIGHT_SERVICE_UUID);
    adv->setScanResponse(true);
    adv->setMinPreferred(0x06);
  }
  BLEDevice::startAdvertising();
}

// ===== 저전력 대기(Standby) 진입 (실제 하중 감지 시 즉시 기상 & BLE 재광고) =====
// 주의:
//  1) 기존 scale.power_down() 후 wait_ready_timeout(160)은 HX711 10Hz 기상 안정화 시간(400ms)보다
//     짧아 매번 타임아웃되어 영구 기상 불가 문제가 발생함 → HX711 안정 유지 상태로 350ms 주기 체크
//  2) ESP32-C3 Bluedroid 활성화 상태에서 esp_light_sleep_start() 호출 시 BLE 라디오/광고 스택이
//     멈추는 현상 방지 → BLE 광고 중지 + CPU 80MHz 저전력 대기 후 기상 시 160MHz 복원 및 재광고
void goToLightSleep_byWeight() {
  Serial.println("[B1][SLEEP] Stopping BLE advertising & entering Low-Power Standby...");
  Serial.flush();

  // 1. BLE 연결 해제 및 광고 중지 (Board2/웹앱 오기상 방지)
  if (pServer) {
    if (deviceConnected) {
      pServer->disconnect(g_connId);
      delay(80);
    }
  }
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  if (adv) adv->stop();

  deviceConnected    = false;
  oldDeviceConnected = false;
  g_sleepRequested   = false;
  g_calibratingMode  = false;
  resetStabilityTracker();

  // CPU 저전력 클럭으로 하향 (BLE 스택 상태는 안전하게 유지)
  setCpuFrequencyMhz(80);

  // 슬립 진입 시점의 기준 하중 저장 (발판 위 물건 방치 시 무한 재기상 방지)
  float sleepBaseline = g_lastWeight;
  if (sleepBaseline < 0.4f) sleepBaseline = 0.0f;

  // 2. 저전력 주기 하중 감시 루프 (350ms 간격, 하중 인가 시 0.4초 내 즉시 기상)
  while (true) {
    delay(350);

    float w = 0.0f;
    if (scale.wait_ready_timeout(250)) {
      float rawNet = scale.get_value(2);
      if (fabs(g_scaleFactorKg) >= 1.0f) {
        w = rawNet / g_scaleFactorKg;
        if (w < 0.0f) w = 0.0f;
      }
    }

    // 발판이 비어있으면 기준 하중을 0으로 갱신
    if (w < 0.4f) {
      sleepBaseline = 0.0f;
    }

    // 기준 하중 대비 유의미한 하중 증가(>= 0.8kg)가 발생하면 즉시 기상!
    if (w >= WAKE_WEIGHT_THRESHOLD && (w - sleepBaseline) >= WAKE_WEIGHT_THRESHOLD) {
      g_lastWeight = w;
      break;
    }
  }

  // 3. 실제 하중으로 기상 완료 → CPU 클럭 복원 및 BLE 광고 즉시 재시작
  setCpuFrequencyMhz(160);
  Serial.printf("[B1][WAKE] Woke by load (%.2f kg)! Restarting BLE advertising...\n", g_lastWeight);

  deviceConnected    = false;
  oldDeviceConnected = false;
  g_lastActiveWeight = g_lastWeight;
  lastActivityMs     = millis();
  wakeResumeMs       = lastActivityMs;
  resetStabilityTracker();

  startBoard1Advertising();
  delay(50);
}

// ===== setup() =====
void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.println("=== Board 1 (Scale_Board1, ESP32-C3) Booting ===");

  loadCalibrationFactor();

  // HX711 초기화 (OLED 및 I2C 코드 완전 제거)
  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);
  if (scale.wait_ready_timeout(1000)) {
    scale.tare(10);
    Serial.println("[B1][HX711] Ready & Tared.");
  } else {
    Serial.println("[B1][HX711] Warning: sensor not ready at boot.");
  }

  // BLE 서버 초기화
  BLEDevice::init(BLE_DEVICE_NAME);
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  pService = pServer->createService(WEIGHT_SERVICE_UUID);

  pWeightChar = pService->createCharacteristic(
      WEIGHT_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pWeightChar->addDescriptor(new BLE2902());
  pWeightChar->setValue("W:0.00,S:0");

  pCmdChar = pService->createCharacteristic(
      WEIGHT_CMD_CHAR_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pCmdChar->setCallbacks(new MyCmdCallbacks());

  pService->start();

  BLEAdvertising *pAdvertising = pServer->getAdvertising();
  pAdvertising->addServiceUUID(WEIGHT_SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);
  pAdvertising->start();

  lastActivityMs = millis();
  wakeResumeMs   = lastActivityMs;

  Serial.println("[B1][BLE] Advertising as Scale_Board1. Ready.");
}

// ===== loop() =====
void loop() {
  // 1. 보드2로부터 수신된 명령 처리 (CAL / TARE / CAL_ON / CAL_OFF / SLEEP)
  handlePendingCommand();

  // 보드2가 착좌 감지 또는 세션 종료로 SLEEP 명령을 보낸 경우 즉시 슬립 진입
  if (g_sleepRequested) {
    goToLightSleep_byWeight();
    return;
  }

  // 2. 체중 측정 (HX711 10Hz 기준 3샘플 평균 ≈ 300ms)
  float weight = measureWeightOnce(3);
  if (weight < 0.05f) weight = 0.0f;
  g_lastWeight = weight;

  // 안정화 전 실시간 화면 표시용 부드러운 스무딩
  if (weight < ACTIVITY_WEIGHT_THRESHOLD) {
    g_smoothLiveWeight = 0.0f;
  } else if (g_smoothLiveWeight < ACTIVITY_WEIGHT_THRESHOLD || fabs(weight - g_smoothLiveWeight) > 2.0f) {
    g_smoothLiveWeight = weight;
  } else {
    g_smoothLiveWeight = g_smoothLiveWeight * 0.45f + weight * 0.55f;
  }

  // 2단계 안정화 판정 (보정 모드가 아닐 때만)
  if (!g_calibratingMode) {
    updateStability(weight);
  }

  // 의미 있는 활동 감지 시 무활동 타이머 갱신
  // (발판에서 내려오면 기준 하중을 0으로 리셋해 동일 체중 재승강 시에도 정상 활동 인정)
  if (weight < ACTIVITY_WEIGHT_THRESHOLD) {
    g_lastActiveWeight = 0.0f;
  } else if (fabs(weight - g_lastActiveWeight) > ACTIVITY_DELTA) {
    g_lastActiveWeight = weight;
    lastActivityMs     = millis();
  }
  if (g_calibratingMode) {
    lastActivityMs = millis(); // 보정 모드 중에는 슬립 방지
  }

  // 3. BLE 연결 상태 전환 처리
  if (deviceConnected && !oldDeviceConnected) {
    oldDeviceConnected = true;
    float initW = (g_isWeightStable && !g_calibratingMode)
                      ? g_stableWeight
                      : (g_calibratingMode ? weight : g_smoothLiveWeight);
    sendWeightPacket(initW, g_isWeightStable && !g_calibratingMode);
  }
  if (!deviceConnected && oldDeviceConnected) {
    oldDeviceConnected = false;
    if (!g_sleepRequested) {
      delay(200);
      startBoard1Advertising();
      Serial.println("[B1][BLE] Restarting advertising...");
    }
  }

  // 4. BLE Notify 송출
  //    - 안정화 전(S:0): 부드럽게 변하는 실시간 체중 송출 (화면에 그대로 표시)
  //    - 안정화 완료 후(S:1): 확정된 g_stableWeight 송출 (백그라운드 유의미 변화 시에만 값 갱신)
  if (deviceConnected) {
    float txWeight = (g_isWeightStable && !g_calibratingMode)
                         ? g_stableWeight
                         : (g_calibratingMode ? weight : g_smoothLiveWeight);
    sendWeightPacket(txWeight, g_isWeightStable && !g_calibratingMode);
  }

  // 시리얼 디버그 출력 (1초 간격)
  static unsigned long lastLogMs = 0;
  unsigned long now = millis();
  if (now - lastLogMs >= 1000) {
    lastLogMs = now;
    Serial.printf("[B1] Weight: %.2f kg | Stable: %s (%.2f) | Board2: %s | CalMode: %s | Idle: %lus\n",
                  weight,
                  g_isWeightStable ? "YES" : "NO",
                  g_stableWeight,
                  deviceConnected ? "Connected" : "Waiting",
                  g_calibratingMode ? "ON" : "OFF",
                  (now - lastActivityMs) / 1000UL);
  }

  // 5. 무활동 1분 경과 & 기상 유예(15초) 경과 시 Light Sleep 복귀
  bool inWakeGrace = (now - wakeResumeMs) < WAKE_GRACE_MS;
  if (!g_calibratingMode && !inWakeGrace && (now - lastActivityMs > INACTIVITY_MS)) {
    goToLightSleep_byWeight();
    return;
  }

  delay(g_calibratingMode ? 60 : 30);
}
