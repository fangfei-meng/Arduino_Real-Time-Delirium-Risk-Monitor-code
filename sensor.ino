/*
  UNO R4 Minima — UART JSON Telemetry (100ms + MAX30102 raw IR/RED)
  Sensors:
    A0: Microphone (analog)
    A1: Potentiometer (3.3 V)
    A2: NTC + LM358 (3.3 V divider)
    A3: Light sensor (analog LDR)
    D4: Buzzer (digital)
    I2C: MAX30102 (IR/RED raw pulse sensor, no HR/SpO2 calculation)

  UART:
    D1 (TX) → Pico GP1 (RX)
    D0 (RX) ← Pico GP0 (TX) [optional]
  Baud: 115200
*/

#include <Arduino.h>
#include <math.h>

// ---------- Structs (放在最前面，确保所有函数都能看见) ----------
struct PotReading {
  int   raw;
  float norm01;
};

// ---------- MAX30102 开关 ----------
#define USE_MAX30102 1

#if USE_MAX30102
  #include <Wire.h>
  #include <DFRobot_MAX30102.h>

  DFRobot_MAX30102 particleSensor;
  bool    g_hasMAX30102 = false;
  int32_t g_ir          = 0;   // latest IR value
  int32_t g_red         = 0;   // latest RED value

  // MAX30102 初始化 + 重试封装
  bool initMAX30102() {
    Wire.begin();
    delay(100);              // 等芯片上电稳定
    Wire.setClock(100000);   // 先用 100kHz，稳定一点（想用 400k 可以改回去）

    const int MAX_RETRY = 5;
    for (int i = 0; i < MAX_RETRY; ++i) {
      if (particleSensor.begin()) {
        g_hasMAX30102 = true;

        particleSensor.sensorConfiguration(
          60,              // ledBrightness (0-255)
          SAMPLEAVG_8,     // sampleAverage
          MODE_MULTILED,   // 红 + IR
          SAMPLERATE_400,  // sampleRate
          PULSEWIDTH_411,  // pulseWidth
          ADCRANGE_16384   // adcRange
        );

        Serial.println(F("MAX30102 detected and configured."));
        return true;
      } else {
        Serial.print(F("MAX30102 init failed, retry "));
        Serial.println(i + 1);
        delay(200);
      }
    }

    g_hasMAX30102 = false;
    Serial.println(F("MAX30102 NOT found after retries; IR/RED will be null."));
    return false;
  }
#endif

// ---------- Pin definitions ----------
const uint8_t PIN_MIC   = A0;
const uint8_t PIN_POT   = A1;
const uint8_t PIN_TEMP  = A2;
const uint8_t PIN_LDR   = A3;   // LDR on A3 (analog)
const uint8_t PIN_BUZZ  = 4;    // Buzzer on D4 (digital)

// ---------- Constants ----------
const float  ADC_VREF   = 5.0f;   // ADC reference voltage
const float  SENSOR_VCC = 3.3f;   // sensor supply voltage
const int    ADCMAX     = 1023;

// ---------- Telemetry timing: 100ms 固定刷新 ----------
const uint32_t TELEMETRY_INTERVAL_MS = 100;  // 10 Hz
unsigned long g_lastTickMs = 0;              // 上次定时点
unsigned long g_lastTxMs   = 0;              // 上次真正发送时间（用于 dt 计算）

// ---------- Sensor functions ----------
int readMicRaw() {
  return analogRead(PIN_MIC);
}

PotReading readPot() {
  const int raw = analogRead(PIN_POT);
  const float raw_full_at_3v3 =
      ADCMAX * (SENSOR_VCC / ADC_VREF); // ≈ 1023 * 0.66
  float norm = raw / raw_full_at_3v3;
  if (norm < 0) norm = 0;
  if (norm > 1) norm = 1;
  PotReading p = { raw, norm };
  return p;
}

float readTempC_NTC() {
  // Divider: 3.3 V → 10 k(series) → (A2) → NTC → GND
  const float beta = 3975.0f, R0 = 10000.0f, T0K = 298.15f;
  int adc = analogRead(PIN_TEMP);
  float v = adc * ADC_VREF / ADCMAX;
  if (v <= 0.001f) return -273.15f;
  float Rntc = 10000.0f * (SENSOR_VCC / v - 1.0f);
  float tK = 1.0f / ((1.0f / T0K) + (1.0f / beta) * log(Rntc / R0));
  return tK - 273.15f;
}

// ---------- Light sensor (analog LDR on A3) ----------
int readLDRRaw() {
  return analogRead(PIN_LDR);
}

// ---------- Buzzer helpers (D4) ----------
void beep(uint16_t f, uint16_t d) {
  tone(PIN_BUZZ, f, d);
}
void buzzerOff() {
  noTone(PIN_BUZZ);
}

// ---------- PC command handler（保留 TEST / BEEP） ----------
void handlePCCommand(const String &line) {
  if (line.equalsIgnoreCase("TEST")) {
    Serial.println(F("[PC] Sending test JSON → Pico"));
    Serial1.println(F("{\"test\":\"Hello from UNO!\"}"));
    return;
  }
  if (line.equalsIgnoreCase("BEEP")) {
    beep(2000, 200);
    Serial.println(F("Beep!"));
    return;
  }
  Serial.println(F("Unknown command. Try: TEST | BEEP"));
}

// ---------- JSON telemetry ----------
// ts = 当前 millis，dt = 距上一次发送的间隔（ms）
void sendTelemetry(unsigned long tsMs, unsigned long dtMs) {
  const int   mr   = readMicRaw();
  const auto  pot  = readPot();
  const float temp = readTempC_NTC();
  const int   ldr  = readLDRRaw();  // numeric brightness 0..1023

#if USE_MAX30102
  if (g_hasMAX30102) {
    // 直接读取红外 / 红光原始值（不做 HR/SpO2 计算）
    g_ir  = particleSensor.getIR();
    g_red = particleSensor.getRed();
  } else {
    g_ir  = 0;
    g_red = 0;
  }
#endif

  // ---- UART to Pico: JSON ----
  Serial1.print(F("{\"ts\":"));  Serial1.print(tsMs);
  Serial1.print(F(",\"dt\":"));  Serial1.print(dtMs);
  Serial1.print(F(",\"mr\":"));  Serial1.print(mr);
  Serial1.print(F(",\"pr\":"));  Serial1.print(pot.raw);
  Serial1.print(F(",\"pn\":"));  Serial1.print(pot.norm01, 3);
  Serial1.print(F(",\"t\":"));   Serial1.print(temp, 1);
  Serial1.print(F(",\"ldr\":")); Serial1.print(ldr);

#if USE_MAX30102
  if (g_hasMAX30102) {
    Serial1.print(F(",\"ir\":"));  Serial1.print(g_ir);
    Serial1.print(F(",\"red\":")); Serial1.print(g_red);
  } else {
    Serial1.print(F(",\"ir\":null,\"red\":null"));
  }
#else
  Serial1.print(F(",\"ir\":null,\"red\":null"));
#endif

  // ⚠️ 不再发送 hr / spo2 字段
  Serial1.println(F("}"));

  // ---- PC 串口调试输出 ----
  Serial.print(F("[TX t="));
  Serial.print(tsMs);
  Serial.print(F(" ms, dt="));
  Serial.print(dtMs);
  Serial.print(F(" ms] mr=")); Serial.print(mr);
  Serial.print(F(", pr="));    Serial.print(pot.raw);
  Serial.print(F(", pn="));    Serial.print(pot.norm01, 3);
  Serial.print(F(", t="));     Serial.print(temp, 1);
  Serial.print(F(", ldr="));   Serial.print(ldr);
#if USE_MAX30102
  Serial.print(F(", ir="));    Serial.print(g_ir);
  Serial.print(F(", red="));   Serial.print(g_red);
#endif
  Serial.println();
}

// ---------- Setup ----------
void setup() {
  pinMode(PIN_BUZZ, OUTPUT);
  digitalWrite(PIN_BUZZ, LOW);

  Serial.begin(115200);   // PC monitor
  Serial1.begin(115200);  // UART to Pico
  delay(300);

#if USE_MAX30102
  // 使用封装好的初始化函数（内部自带重试）
  initMAX30102();
#endif

  Serial.println(F("=== UNO R4 UART JSON (100ms + MAX30102 raw, no HR/SpO2) ready ==="));
  Serial.println(F("Fields: ts, dt, mr, pr, pn, t, ldr, ir, red"));
  Serial.println(F("Commands: TEST | BEEP"));
}

// ---------- Main loop ----------
void loop() {
  // ---- PC 命令 ----
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (buf.length()) {
        handlePCCommand(buf);
        buf = "";
      }
    } else {
      buf += c;
    }
  }

  // ---- 可选：把 Pico→UNO 的消息 echo 出来 ----
  while (Serial1.available()) Serial.write(Serial1.read());

  // ---- 大声报警（麦克风）----
  static unsigned long lastBeepMs = 0;
  int mr_now = analogRead(PIN_MIC);
  if (mr_now >= 600 && (millis() - lastBeepMs) > 200) {
    beep(3000, 150);
    lastBeepMs = millis();
    Serial.print(F("[ALERT] Loudness="));
    Serial.println(mr_now);
  }

  // 当前时间
  unsigned long now = millis();

#if USE_MAX30102
  // 如果传感器没扫到，周期性尝试重新初始化（每 3 秒试一次）
  static unsigned long lastReinitCheckMs = 0;
  if (!g_hasMAX30102 && (now - lastReinitCheckMs) > 3000) {
    lastReinitCheckMs = now;
    initMAX30102();
  }
#endif

  // ---- 100ms 固定刷新输出 ----
  if (g_lastTickMs == 0) {
    g_lastTickMs = now;
    g_lastTxMs   = now;
  }

  if (now - g_lastTickMs >= TELEMETRY_INTERVAL_MS) {
    g_lastTickMs = now;

    unsigned long dt = now - g_lastTxMs;
    g_lastTxMs       = now;

    sendTelemetry(now, dt);
  }
}
