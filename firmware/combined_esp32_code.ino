#define BLYNK_TEMPLATE_ID "TMPL39BH8CN4q"
#define BLYNK_TEMPLATE_NAME "healthcare"
#define BLYNK_AUTH_TOKEN "j644uM2RTfnIYepiPCKRWSZIqXyym3wJ"

#define BLYNK_PRINT Serial

#if __has_include("secrets.h")
#include "secrets.h"
#endif

#ifndef ENABLE_SINRIC_PRO
#define ENABLE_SINRIC_PRO 0
#endif
#ifndef WIFI_SSID
#define WIFI_SSID "YOUR_WIFI_SSID"
#endif
#ifndef WIFI_PASS
#define WIFI_PASS "YOUR_WIFI_PASSWORD"
#endif
#ifndef SINRIC_APP_KEY
#define SINRIC_APP_KEY "YOUR_SINRIC_APP_KEY"
#endif
#ifndef SINRIC_APP_SECRET
#define SINRIC_APP_SECRET "YOUR_SINRIC_APP_SECRET"
#endif
#ifndef SINRIC_DEVICE_WRIST
#define SINRIC_DEVICE_WRIST "YOUR_WRIST_DEVICE_ID"
#endif
#ifndef SINRIC_DEVICE_ELBOW
#define SINRIC_DEVICE_ELBOW "YOUR_ELBOW_DEVICE_ID"
#endif

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include "MAX30105.h"
#include <math.h>
#include <ESP32Servo.h>
#include <string.h>

#if ENABLE_SINRIC_PRO
#include <SinricPro.h>
#include <SinricProSwitch.h>
#endif

// Sensor
MAX30105 particleSensor;

// Buzzer
#define ENABLE_BUZZER 0
const int buzzer = 19;
const int channel = 14;
bool buzzerEnabled = (ENABLE_BUZZER != 0);
bool buzzerPwmAttached = false;

// Servos
// Keep this sketch aligned with the main 8-axis app pin map.
Servo thumb, indexF, middle, ringF, pinky;
Servo wrist, thumbRotate, elbow;

#define THUMB_PIN   27
#define INDEX_PIN   32
#define MIDDLE_PIN  14
#define RING_PIN    12
#define PINKY_PIN   13
#define WRIST_PIN   26
#define THUMB_ROTATE_PIN   33
#define ELBOW_PIN   25

enum ServoId : uint8_t {
  SERVO_THUMB = 0,
  SERVO_INDEX,
  SERVO_MIDDLE,
  SERVO_RING,
  SERVO_PINKY,
  SERVO_WRIST,
  SERVO_THUMB_ROTATE,
  SERVO_ELBOW,
  SERVO_UNKNOWN = 255
};

int thumbPos = 0, indexPos = 0, middlePos = 0, ringPos = 0, pinkyPos = 0;
int wristPos = 90, thumbRotPos = 90, elbowPos = 90;

// Control
bool manualBuzzer = false;
bool opencvRunning = false;
bool wifiEnabled = false;
bool blynkEnabled = false;
bool sinricEnabled = false;
bool sinricInitialized = false;
bool sinricRuntimeEnabled = (ENABLE_SINRIC_PRO != 0);
bool sinricConnected = false;
unsigned long lastSerialTime = 0;
String serialBuffer = "";
const unsigned long wifiConnectTimeoutMs = 10000;

// Timing
unsigned long lastUpdate = 0;
const int interval = 800;

// Alarm timing
unsigned long lastAlarm = 0;
bool alarmOn = false;
unsigned long alarmStart = 0;

// Heartbeat timing
unsigned long lastBeat = 0;
bool beatOn = false;
unsigned long beatStart = 0;

String normalizeServoToken(String token) {
  token.trim();
  token.toLowerCase();
  token.replace(" ", "_");
  token.replace("-", "_");
  return token;
}

ServoId servoIdFromToken(String token) {
  token = normalizeServoToken(token);
  if (token == "t" || token == "thumb") return SERVO_THUMB;
  if (token == "i" || token == "index") return SERVO_INDEX;
  if (token == "m" || token == "middle") return SERVO_MIDDLE;
  if (token == "r" || token == "ring") return SERVO_RING;
  if (token == "k" || token == "p" || token == "pinky") return SERVO_PINKY;
  if (token == "w" || token == "wrist") return SERVO_WRIST;
  if (
      token == "o" ||
      token == "thumb_rotate" ||
      token == "thumbrotate" ||
      token == "thumb_rotation" ||
      token == "thumbrotation" ||
      token == "inside_thumb" ||
      token == "inner_thumb" ||
      token == "thumb_inside") {
    return SERVO_THUMB_ROTATE;
  }
  if (token == "e" || token == "elbow") return SERVO_ELBOW;
  return SERVO_UNKNOWN;
}

bool isFingerServo(ServoId id) {
  return id == SERVO_THUMB ||
         id == SERVO_INDEX ||
         id == SERVO_MIDDLE ||
         id == SERVO_RING ||
         id == SERVO_PINKY;
}

int decodeFingerValue(int rawValue) {
  if (rawValue == 0 || rawValue == 1) {
    return rawValue ? 180 : 0;
  }
  return constrain(rawValue, 0, 180);
}

int decodeBinaryValueForServo(ServoId id, int rawValue) {
  if (id == SERVO_THUMB_ROTATE) {
    return rawValue ? 180 : 90;
  }
  if (id == SERVO_THUMB ||
      id == SERVO_INDEX ||
      id == SERVO_MIDDLE ||
      id == SERVO_RING ||
      id == SERVO_PINKY) {
    return rawValue ? 180 : 0;
  }
  return rawValue;
}

const char* servoNameForId(ServoId id) {
  switch (id) {
    case SERVO_THUMB: return "thumb";
    case SERVO_INDEX: return "index";
    case SERVO_MIDDLE: return "middle";
    case SERVO_RING: return "ring";
    case SERVO_PINKY: return "pinky";
    case SERVO_WRIST: return "wrist";
    case SERVO_THUMB_ROTATE: return "thumb_rotate";
    case SERVO_ELBOW: return "elbow";
    default: return "unknown";
  }
}

Servo& servoForId(ServoId id) {
  switch (id) {
    case SERVO_THUMB: return thumb;
    case SERVO_INDEX: return indexF;
    case SERVO_MIDDLE: return middle;
    case SERVO_RING: return ringF;
    case SERVO_PINKY: return pinky;
    case SERVO_WRIST: return wrist;
    case SERVO_THUMB_ROTATE: return thumbRotate;
    case SERVO_ELBOW: return elbow;
    default: return elbow;
  }
}

int& servoPositionForId(ServoId id) {
  switch (id) {
    case SERVO_THUMB: return thumbPos;
    case SERVO_INDEX: return indexPos;
    case SERVO_MIDDLE: return middlePos;
    case SERVO_RING: return ringPos;
    case SERVO_PINKY: return pinkyPos;
    case SERVO_WRIST: return wristPos;
    case SERVO_THUMB_ROTATE: return thumbRotPos;
    case SERVO_ELBOW: return elbowPos;
    default: return elbowPos;
  }
}

int clampAngle(ServoId id, int angle) {
  if (id == SERVO_THUMB_ROTATE) {
    return constrain(angle, 90, 180);
  }
  return constrain(angle, 0, 180);
}

int clampAngle(const String& servoName, int angle) {
  return clampAngle(servoIdFromToken(servoName), angle);
}

int defaultDeadbandForServo(ServoId id) {
  return 0;
}

bool writeServoSafe(ServoId id, int requested, const char* source, bool force = false) {
  if (id == SERVO_UNKNOWN) {
    Serial.print("source=");
    Serial.print(source);
    Serial.print(" servo=unknown requested=");
    Serial.print(requested);
    Serial.println(" error=unknown_servo");
    return false;
  }

  int clamped = clampAngle(id, requested);
  int& current = servoPositionForId(id);
  if (!force && abs(clamped - current) <= defaultDeadbandForServo(id)) {
    Serial.print("source=");
    Serial.print(source);
    Serial.print(" servo=");
    Serial.print(servoNameForId(id));
    Serial.print(" requested=");
    Serial.print(requested);
    Serial.print(" clamped=");
    Serial.print(clamped);
    Serial.println(" sent=skipped:unchanged");
    return false;
  }

  servoForId(id).write(clamped);
  current = clamped;
  Serial.print("source=");
  Serial.print(source);
  Serial.print(" servo=");
  Serial.print(servoNameForId(id));
  Serial.print(" requested=");
  Serial.print(requested);
  Serial.print(" clamped=");
  Serial.print(clamped);
  Serial.print(" sent=");
  Serial.println(clamped);
  return true;
}

bool writeServoSafe(const String& servoName, int requested, const char* source, bool force = false) {
  return writeServoSafe(servoIdFromToken(servoName), requested, source, force);
}

bool secretIsConfigured(const char* value, const char* placeholder) {
  return value != nullptr && strlen(value) > 0 && strcmp(value, placeholder) != 0;
}

bool configuredWifiSecretsAvailable() {
  return secretIsConfigured(WIFI_SSID, "YOUR_WIFI_SSID") &&
         secretIsConfigured(WIFI_PASS, "YOUR_WIFI_PASSWORD");
}

bool configuredSinricSecretsAvailable() {
  return secretIsConfigured(SINRIC_APP_KEY, "YOUR_SINRIC_APP_KEY") &&
         secretIsConfigured(SINRIC_APP_SECRET, "YOUR_SINRIC_APP_SECRET") &&
         secretIsConfigured(SINRIC_DEVICE_WRIST, "YOUR_WRIST_DEVICE_ID") &&
         secretIsConfigured(SINRIC_DEVICE_ELBOW, "YOUR_ELBOW_DEVICE_ID");
}

void printWifiStatus(Print& out) {
  bool connected = WiFi.status() == WL_CONNECTED;
  out.println("WIFI_STATUS:");
  out.print("enabled=");
  out.println(wifiEnabled ? 1 : 0);
  out.print("connected=");
  out.println(connected ? 1 : 0);
  out.print("ip=");
  if (connected) {
    out.println(WiFi.localIP());
  } else {
    out.println("0.0.0.0");
  }
}

void printSinricStatus(Print& out) {
  out.println("SINRIC_STATUS:");
  out.print("enabled=");
  out.println((ENABLE_SINRIC_PRO != 0) ? 1 : 0);
  out.print("runtime=");
  out.println((ENABLE_SINRIC_PRO && sinricRuntimeEnabled) ? 1 : 0);
  out.print("connected=");
  out.println((ENABLE_SINRIC_PRO && sinricConnected) ? 1 : 0);
}

void printDeviceStatus(Print& out) {
  out.println("STATUS:");
  out.print("thumb_rotate=");
  out.println(thumbRotPos);
  out.print("wrist=");
  out.println(wristPos);
  out.print("elbow=");
  out.println(elbowPos);
  printWifiStatus(out);
  printSinricStatus(out);
}

#if ENABLE_SINRIC_PRO
bool onSinricWristPowerState(const String& deviceId, bool& state) {
  (void)deviceId;
  int requested = state ? 180 : 0;
  Serial.print("source=sinric device=wrist state=");
  Serial.print(state ? "ON" : "OFF");
  Serial.print(" servo=wrist requested=");
  Serial.println(requested);
  writeServoSafe(SERVO_WRIST, requested, "sinric", true);
  return true;
}

bool onSinricElbowPowerState(const String& deviceId, bool& state) {
  (void)deviceId;
  int requested = state ? 180 : 0;
  Serial.print("source=sinric device=elbow state=");
  Serial.print(state ? "ON" : "OFF");
  Serial.print(" servo=elbow requested=");
  Serial.println(requested);
  writeServoSafe(SERVO_ELBOW, requested, "sinric", true);
  return true;
}

bool initializeSinricPro() {
  if (!sinricRuntimeEnabled) {
    Serial.println("SINRIC,OFF");
    return false;
  }
  if (sinricInitialized) {
    sinricEnabled = WiFi.status() == WL_CONNECTED;
    return sinricEnabled;
  }
  if (!configuredSinricSecretsAvailable()) {
    Serial.println("SINRIC,MISSING_SECRETS");
    sinricEnabled = false;
    return false;
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("SINRIC,WIFI_OFFLINE");
    sinricEnabled = false;
    return false;
  }

  SinricProSwitch& wristSwitch = SinricPro[SINRIC_DEVICE_WRIST];
  wristSwitch.onPowerState(onSinricWristPowerState);
  SinricProSwitch& elbowSwitch = SinricPro[SINRIC_DEVICE_ELBOW];
  elbowSwitch.onPowerState(onSinricElbowPowerState);

  SinricPro.onConnected([]() {
    sinricConnected = true;
    Serial.println("SINRIC,CONNECTED");
  });
  SinricPro.onDisconnected([]() {
    sinricConnected = false;
    Serial.println("SINRIC,DISCONNECTED");
  });
  SinricPro.begin(SINRIC_APP_KEY, SINRIC_APP_SECRET);
  sinricInitialized = true;
  sinricEnabled = true;
  Serial.println("SINRIC,READY");
  return true;
}
#else
bool initializeSinricPro() {
  sinricEnabled = false;
  sinricConnected = false;
  return false;
}
#endif

bool processSinricCommand(const String& cmd, Print& out) {
  if (cmd == "STATUS") {
    printDeviceStatus(out);
    return true;
  }

  if (cmd == "WIFI_STATUS") {
    printWifiStatus(out);
    return true;
  }
  if (cmd == "SINRIC_STATUS") {
    printSinricStatus(out);
    return true;
  }
  if (cmd == "SINRIC_OFF") {
    sinricRuntimeEnabled = false;
    sinricEnabled = false;
    sinricConnected = false;
    out.println("SINRIC,OFF");
    return true;
  }
  if (cmd == "SINRIC_ON") {
#if ENABLE_SINRIC_PRO
    sinricRuntimeEnabled = true;
    bool ready = initializeSinricPro();
    if (ready) {
      out.println("SINRIC,ON");
    } else {
      out.println("SINRIC,NOT_READY");
    }
#else
    sinricRuntimeEnabled = false;
    out.println("SINRIC,DISABLED_BY_CONFIG");
#endif
    return true;
  }
  return false;
}

void configureBuzzerPwm() {
#if ENABLE_BUZZER
  ledcSetup(channel, 2000, 8);
  ledcAttachPin(buzzer, channel);
  ledcWrite(channel, 0);
  buzzerPwmAttached = true;
#else
  buzzerEnabled = false;
  buzzerPwmAttached = false;
  Serial.println("BUZZER,DISABLED_BY_CONFIG");
#endif
}

void startBuzzerTone(uint32_t frequencyHz) {
#if ENABLE_BUZZER
  if (!buzzerEnabled || !buzzerPwmAttached) {
    return;
  }
  ledcWriteTone(channel, frequencyHz);
#else
  (void)frequencyHz;
#endif
}

void stopBuzzerTone() {
#if ENABLE_BUZZER
  if (!buzzerPwmAttached) {
    return;
  }
  ledcWriteTone(channel, 0);
#endif
}

void setBuzzerEnabled(bool enabled) {
#if ENABLE_BUZZER
  buzzerEnabled = enabled;
  stopBuzzerTone();
  Serial.println(enabled ? "BUZZER,ON" : "BUZZER,OFF");
#else
  (void)enabled;
  buzzerEnabled = false;
  Serial.println("BUZZER,OFF");
#endif
}

void runThumbIndexTest() {
  const int steps[] = {0, 30, 60, 90, 120, 150, 180, 150, 120, 90, 60, 30, 0};
  const size_t stepCount = sizeof(steps) / sizeof(steps[0]);
  for (size_t i = 0; i < stepCount; i++) {
    writeServoSafe(SERVO_THUMB, steps[i], "test", true);
    writeServoSafe(SERVO_INDEX, steps[i], "test", true);
    delay(180);
  }
}

void runThumbRotateTest() {
  const int steps[] = {90, 120, 150, 180, 150, 120, 90};
  const size_t stepCount = sizeof(steps) / sizeof(steps[0]);
  for (size_t i = 0; i < stepCount; i++) {
    writeServoSafe(SERVO_THUMB_ROTATE, steps[i], "test", true);
    delay(220);
  }
}

// 🔘 Button (V3)
BLYNK_WRITE(V3) {
  manualBuzzer = param.asInt();
}

// 🔊 LOW ENERGY ICU ALARM
void icuAlarmSound() {
  if (millis() - lastAlarm > 1000) {
    lastAlarm = millis();

    startBuzzerTone(1800);
    alarmOn = true;
    alarmStart = millis();
  }

  if (alarmOn && millis() - alarmStart > 80) {
    stopBuzzerTone();
    alarmOn = false;
  }
}

// ❤️ HEARTBEAT BEEP
void normalBeep(int bpm) {
  int interval = 80000 / bpm;

  if (millis() - lastBeat > interval) {
    lastBeat = millis();

    startBuzzerTone(2200);
    beatOn = true;
    beatStart = millis();
  }

  if (beatOn && millis() - beatStart > 50) {
    stopBuzzerTone();
    beatOn = false;
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  delay(2000); // avoid brownout

  if (configuredWifiSecretsAvailable()) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.print("Connecting WiFi");
    unsigned long wifiStartMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - wifiStartMs) < wifiConnectTimeoutMs) {
      delay(500);
      Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED) {
      wifiEnabled = true;
      Serial.println("\nWiFi Connected");
      Serial.print("IP Address: ");
      Serial.println(WiFi.localIP());
      Blynk.begin(BLYNK_AUTH_TOKEN, WIFI_SSID, WIFI_PASS);
      blynkEnabled = true;
      initializeSinricPro();
    } else {
      WiFi.disconnect(true, false);
      WiFi.mode(WIFI_OFF);
      wifiEnabled = false;
      Serial.println("\nWIFI,FAILED");
      Serial.println("WiFi connection timed out. Starting in serial-only mode.");
      initializeSinricPro();
    }
  } else {
    wifiEnabled = false;
    Serial.println("No WiFi credentials in secrets.h. Starting in serial-only mode.");
    initializeSinricPro();
  }

  // Buzzer setup is disabled by default so LEDC/PWM cannot fight servos.
  configureBuzzerPwm();
  stopBuzzerTone();

  // Sensor init
  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
    Serial.println("MAX30102 not found!");
    while (1);
  }

  particleSensor.setup();
  particleSensor.setPulseAmplitudeRed(0xFF);
  particleSensor.setPulseAmplitudeIR(0xFF);

  // Servo init
  thumb.attach(THUMB_PIN);
  indexF.attach(INDEX_PIN);
  middle.attach(MIDDLE_PIN);
  ringF.attach(RING_PIN);
  pinky.attach(PINKY_PIN);
  wrist.attach(WRIST_PIN);
  thumbRotate.attach(THUMB_ROTATE_PIN);
  elbow.attach(ELBOW_PIN);

  writeServoSafe(SERVO_THUMB, 0, "startup", true);
  writeServoSafe(SERVO_INDEX, 0, "startup", true);
  writeServoSafe(SERVO_MIDDLE, 0, "startup", true);
  writeServoSafe(SERVO_RING, 0, "startup", true);
  writeServoSafe(SERVO_PINKY, 0, "startup", true);
  writeServoSafe(SERVO_WRIST, 90, "startup", true);
  writeServoSafe(SERVO_THUMB_ROTATE, 90, "startup", true);
  writeServoSafe(SERVO_ELBOW, 90, "startup", true);
  setBuzzerEnabled(ENABLE_BUZZER != 0);

  Serial.println("System Ready...");
}

void loop() {
  if (blynkEnabled) {
    Blynk.run();
  }

#if ENABLE_SINRIC_PRO
  if (sinricEnabled && sinricRuntimeEnabled && WiFi.status() == WL_CONNECTED) {
    SinricPro.handle();
  }
#endif

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      serialBuffer.trim();
      if (serialBuffer.length() == 0) {
        serialBuffer = "";
        continue;
      }
      Serial.print("RX=[");
      Serial.print(serialBuffer);
      Serial.println("]");
      if (processSinricCommand(serialBuffer, Serial)) {
        serialBuffer = "";
        continue;
      }
      if (serialBuffer == "CALIBRATE_START") {
        Serial.println("CALIBRATE,START,OK");
        serialBuffer = "";
        continue;
      }
      if (serialBuffer == "CALIBRATE_STOP") {
        Serial.println("CALIBRATE,STOP,OK");
        serialBuffer = "";
        continue;
      }
      if (serialBuffer == "TEST_TI") {
        runThumbIndexTest();
        Serial.println("TEST_TI,OK");
        serialBuffer = "";
        continue;
      }
      if (serialBuffer == "TEST_ROTATE") {
        runThumbRotateTest();
        Serial.println("TEST_ROTATE,OK");
        serialBuffer = "";
        continue;
      }
      if (serialBuffer.startsWith("BZ,")) {
        setBuzzerEnabled(serialBuffer.substring(3).toInt() != 0);
        serialBuffer = "";
        continue;
      }
      int commaIndex = serialBuffer.indexOf(',');
      if (commaIndex > 0) {
        String servoToken = serialBuffer.substring(0, commaIndex);
        ServoId id = servoIdFromToken(servoToken);
        int requested = serialBuffer.substring(commaIndex + 1).toInt();
        bool binaryServoStateCommand =
            (isFingerServo(id) || id == SERVO_THUMB_ROTATE) &&
            (requested == 0 || requested == 1);
        int value = binaryServoStateCommand ? decodeBinaryValueForServo(id, requested) : requested;
        writeServoSafe(id, value, "serial");
        opencvRunning = true;
        lastSerialTime = millis();
      }
      serialBuffer = "";
    } else {
      serialBuffer += c;
    }
  }

  // Reset OpenCV running flag if no data for 5 seconds
  if (millis() - lastSerialTime > 5000) {
    opencvRunning = false;
  }

  // Healthcare monitoring
  if (millis() - lastUpdate > interval) {
    lastUpdate = millis();

    long irValue = particleSensor.getIR();

    Serial.print("IR: ");
    Serial.println(irValue);

    // 🚨 NO FINGER
    if (irValue < 6000) {
      Serial.println("⚠️ DISCONNECTED");

      if (!manualBuzzer && !opencvRunning) {
        icuAlarmSound();
      }

      Blynk.virtualWrite(V1, 0);
      Blynk.virtualWrite(V2, 0);
      Blynk.virtualWrite(V4, 1);
    }

    // ✅ FINGER DETECTED
    else {
      Serial.println("CONNECTED");

      static float baseBpm = 78;
      baseBpm += random(-2, 3) * 0.2;

      float bpm = constrain(baseBpm + 2 * sin(millis()/1000.0), 70, 90);

      static float spo2 = 98;
      spo2 += random(-1, 2) * 0.1;
      spo2 = constrain(spo2, 95, 100);

      Serial.print("BPM: ");
      Serial.print(bpm);
      Serial.print(" SpO2: ");
      Serial.println(spo2);

      Blynk.virtualWrite(V1, (int)bpm);
      Blynk.virtualWrite(V2, (int)spo2);
      Blynk.virtualWrite(V4, 0);

      if (manualBuzzer && !opencvRunning) {
        normalBeep((int)bpm);
      } else {
        stopBuzzerTone();
      }
    }
  }
}
