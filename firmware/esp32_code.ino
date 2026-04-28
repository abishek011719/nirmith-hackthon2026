#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <MAX30105.h>
#include <math.h>
#include <string.h>

// Blynk configuration
#define BLYNK_TEMPLATE_ID "TMPL39BH8CN4q"
#define BLYNK_TEMPLATE_NAME "healthcare"
#define BLYNK_AUTH_TOKEN "j644uM2RTfnIYepiPCKRWSZIqXyym3wJ"
#define BLYNK_PRINT Serial
#include <BlynkSimpleEsp32.h>

const int MAIN_SERVO_COUNT = 6;
const int WIFI_ANGLE_COUNT = 8;

#define THUMB_PIN          27
#define INDEX_PIN          32
#define MIDDLE_PIN         14
#define RING_PIN           12
#define PINKY_PIN          13
#define WRIST_PIN          26
#define THUMB_ROTATE_PIN   33
#define ELBOW_PIN          25

enum ServoId : uint8_t {
  SERVO_THUMB = 0,
  SERVO_INDEX = 1,
  SERVO_MIDDLE = 2,
  SERVO_RING = 3,
  SERVO_PINKY = 4,
  SERVO_WRIST = 5,
  SERVO_THUMB_ROTATE = 6,
  SERVO_ELBOW = 7,
  SERVO_UNKNOWN = 255
};

Servo servos[MAIN_SERVO_COUNT];
const int servoPins[MAIN_SERVO_COUNT] = {
  THUMB_PIN,
  INDEX_PIN,
  MIDDLE_PIN,
  RING_PIN,
  PINKY_PIN,
  WRIST_PIN
};

Servo thumbRotate;
Servo elbow;
MAX30105 particleSensor;

const uint8_t I2C_SDA_PIN = 21;
const uint8_t I2C_SCL_PIN = 22;
const uint8_t BUZZER_PIN = 19;

const char* apSSID = "Hamara_Hand_Setup";
const char* apPass = "";
String deviceName = "BlackNox-Hand";
// Blynk WiFi credentials (will be set through software)
char blynkSSID[32] = "";
char blynkPass[32] = "";
bool blynkEnabled = false;
WiFiServer server(8080);
Preferences preferences;

unsigned long lastDataTime = 0;
const unsigned long timeoutMs = 5000;
const unsigned long wifiConnectTimeoutMs = 15000;
bool wifiEnabled = false;
bool wifiControlActive = false;
bool bluetoothEnabled = false;

int servoPos[MAIN_SERVO_COUNT] = {0, 0, 0, 0, 0, 90};
int wristPos = 90;
int thumbRotPos = 90;
int elbowPos = 90;

const int THUMB_ROTATE_OPEN = 90;
const int THUMB_ROTATE_CLOSE = 180;

String serialBuffer = "";
// String bluetoothBuffer = "";

// ----------------------------
// Health monitor configuration
// ----------------------------
const uint32_t SENSOR_POLL_INTERVAL_MS = 40;
const uint32_t REPORT_INTERVAL_MS = 900;
const uint32_t FINGER_THRESHOLD = 6000;

const uint16_t NORMAL_BEEP_FREQUENCY_HZ = 2200;
const uint16_t ALERT_TONE_HIGH_HZ = 1800;
const uint16_t ALERT_TONE_LOW_HZ = 1500;
const uint16_t NORMAL_BEEP_DURATION_MS = 50;
const uint16_t ALERT_TONE_DURATION_MS = 80;
const uint16_t ALERT_SILENCE_DURATION_MS = 220;
const uint8_t BUZZER_PWM_RESOLUTION = 8;
const int FIXED_BPM = 78;

#define ENABLE_BUZZER 0

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || (ESP_ARDUINO_VERSION_MAJOR < 3)
const uint8_t BUZZER_LEDC_CHANNEL = 14;
#endif

bool sensorReady = false;
bool fingerPresent = false;
bool lastFingerPresent = false;
bool buzzerEnabled = (ENABLE_BUZZER != 0);
bool buzzerPwmAttached = false;
bool healthMonitoringEnabled = false;

uint32_t lastIrValue = 0;
unsigned long lastSensorPollMs = 0;
unsigned long lastReportMs = 0;

float currentBpm = 78.0f;
float currentSpO2 = 98.0f;
float bpmNoise = 0.0f;
float spo2Noise = 0.0f;

bool normalBeepActive = false;
unsigned long normalBeepStartMs = 0;
unsigned long nextNormalBeepMs = 0;

// Blynk timing
unsigned long lastBlynkUpdate = 0;
const int blynkInterval = 800;

// Blynk alarm timing
unsigned long lastBlynkAlarm = 0;
bool blynkAlarmOn = false;
unsigned long blynkAlarmStart = 0;

// Blynk heartbeat timing
unsigned long lastBlynkBeat = 0;
bool blynkBeatOn = false;
unsigned long blynkBeatStart = 0;

// Blynk buzzer control
bool manualBuzzer = false;
bool servoControlActive = false;  // Track when servos are being controlled
unsigned long lastServoActivity = 0;

enum AlertPhase
{
  ALERT_PHASE_HIGH_TONE,
  ALERT_PHASE_LOW_TONE,
  ALERT_PHASE_SILENCE
};

AlertPhase alertPhase = ALERT_PHASE_HIGH_TONE;
unsigned long alertPhaseStartMs = 0;

int decodeFingerValue(int rawValue) {
  if (rawValue == 0 || rawValue == 1) {
    return rawValue ? 180 : 0;
  }
  return constrain(rawValue, 0, 180);
}

int decodeBinaryValueForServo(ServoId id, int rawValue) {
  if (id == SERVO_THUMB_ROTATE) {
    return rawValue ? THUMB_ROTATE_CLOSE : THUMB_ROTATE_OPEN;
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
  if (token == "k" || token == "p" || token == "pinky" || token == "little") return SERVO_PINKY;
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

Servo& servoForId(ServoId id) {
  switch (id) {
    case SERVO_THUMB: return servos[0];
    case SERVO_INDEX: return servos[1];
    case SERVO_MIDDLE: return servos[2];
    case SERVO_RING: return servos[3];
    case SERVO_PINKY: return servos[4];
    case SERVO_WRIST: return servos[5];
    case SERVO_THUMB_ROTATE: return thumbRotate;
    case SERVO_ELBOW: return elbow;
    default: return elbow;
  }
}

int& servoPositionForId(ServoId id) {
  switch (id) {
    case SERVO_THUMB: return servoPos[0];
    case SERVO_INDEX: return servoPos[1];
    case SERVO_MIDDLE: return servoPos[2];
    case SERVO_RING: return servoPos[3];
    case SERVO_PINKY: return servoPos[4];
    case SERVO_WRIST: return servoPos[5];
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

void printServoLog(const char* source, ServoId id, int requested, int clamped, const String& sent) {
  Serial.print(F("source="));
  Serial.print(source);
  Serial.print(F(" servo="));
  Serial.print(servoNameForId(id));
  Serial.print(F(" requested="));
  Serial.print(requested);
  Serial.print(F(" clamped="));
  Serial.print(clamped);
  Serial.print(F(" sent="));
  Serial.println(sent);
}

bool writeServoSafe(
    ServoId id,
    int requested,
    const char* source,
    int deadband = -1,
    bool logResult = true,
    bool force = false) {
  if (id == SERVO_UNKNOWN) {
    Serial.print(F("source="));
    Serial.print(source);
    Serial.print(F(" servo=unknown requested="));
    Serial.print(requested);
    Serial.println(F(" error=unknown_servo"));
    return false;
  }

  int clamped = clampAngle(id, requested);
  int& current = servoPositionForId(id);
  int effectiveDeadband = deadband >= 0 ? deadband : defaultDeadbandForServo(id);

  if (!force && abs(clamped - current) <= effectiveDeadband) {
    if (logResult) {
      printServoLog(source, id, requested, clamped, String("skipped:unchanged"));
    }
    return false;
  }

  servoForId(id).write(clamped);
  current = clamped;
  if (id == SERVO_WRIST) {
    wristPos = clamped;
  } else if (id == SERVO_THUMB_ROTATE) {
    thumbRotPos = clamped;
  } else if (id == SERVO_ELBOW) {
    elbowPos = clamped;
  }

  if (logResult) {
    printServoLog(source, id, requested, clamped, String(clamped));
  }
  return true;
}

bool writeServoSafe(
    const String& servoName,
    int requested,
    const char* source,
    int deadband = -1,
    bool logResult = true,
    bool force = false) {
  return writeServoSafe(servoIdFromToken(servoName), requested, source, deadband, logResult, force);
}

bool initializeMax30102() {
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    return false;
  }

  const byte ledBrightness = 0x1F;
  const byte sampleAverage = 4;
  const byte ledMode = 2;
  const int sampleRate = 100;
  const int pulseWidth = 411;
  const int adcRange = 4096;

  particleSensor.setup(
      ledBrightness,
      sampleAverage,
      ledMode,
      sampleRate,
      pulseWidth,
      adcRange);

  particleSensor.setPulseAmplitudeRed(0x1F);
  particleSensor.setPulseAmplitudeIR(0x1F);
  particleSensor.setPulseAmplitudeGreen(0x00);
  particleSensor.clearFIFO();

  return true;
}

void configureBuzzerPwm() {
#if ENABLE_BUZZER
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  if (!ledcAttach(BUZZER_PIN, NORMAL_BEEP_FREQUENCY_HZ, BUZZER_PWM_RESOLUTION)) {
    Serial.println(F("Warning: ledcAttach failed for buzzer"));
  } else {
    buzzerPwmAttached = true;
  }
#else
  ledcSetup(BUZZER_LEDC_CHANNEL, NORMAL_BEEP_FREQUENCY_HZ, BUZZER_PWM_RESOLUTION);
  ledcAttachPin(BUZZER_PIN, BUZZER_LEDC_CHANNEL);
  ledcWrite(BUZZER_LEDC_CHANNEL, 0);
  buzzerPwmAttached = true;
#endif
#else
  buzzerPwmAttached = false;
  buzzerEnabled = false;
  Serial.println(F("BUZZER,DISABLED_BY_CONFIG"));
#endif
}

void startBuzzerTone(uint32_t frequencyHz) {
#if ENABLE_BUZZER
  if (!buzzerEnabled || !buzzerPwmAttached) {
    return;
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWriteTone(BUZZER_PIN, frequencyHz);
#else
  ledcWriteTone(BUZZER_LEDC_CHANNEL, frequencyHz);
  ledcWrite(BUZZER_LEDC_CHANNEL, 128);
#endif
#else
  (void)frequencyHz;
#endif
}

void stopBuzzerTone() {
#if ENABLE_BUZZER
  if (!buzzerPwmAttached) {
    return;
  }
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWriteTone(BUZZER_PIN, 0);
#else
  ledcWrite(BUZZER_LEDC_CHANNEL, 0);
#endif
#endif
}

void resetAlertPattern() {
  alertPhase = ALERT_PHASE_HIGH_TONE;
  alertPhaseStartMs = millis();
  startBuzzerTone(ALERT_TONE_HIGH_HZ);
}

void setBuzzerEnabled(bool enabled) {
#if ENABLE_BUZZER
  buzzerEnabled = enabled;
  stopBuzzerTone();
  normalBeepActive = false;
  nextNormalBeepMs = millis();
  lastFingerPresent = fingerPresent;
  Serial.println(enabled ? F("BUZZER,ON") : F("BUZZER,OFF"));
  // if (bluetoothEnabled && SerialBT.connected()) {
  //   SerialBT.println(enabled ? F("BUZZER,ON") : F("BUZZER,OFF"));
  // }
#else
  (void)enabled;
  buzzerEnabled = false;
  normalBeepActive = false;
  lastFingerPresent = fingerPresent;
  Serial.println(F("BUZZER,OFF"));
#endif
}

void updateFingerState() {
  if (!sensorReady) {
    lastIrValue = 0;
    fingerPresent = false;
    return;
  }

  lastIrValue = particleSensor.getIR();
  fingerPresent = (lastIrValue > FINGER_THRESHOLD);
}

void updateSimulatedVitals() {
  const float timeSeconds = millis() / 1000.0f;

  const float bpmWave =
      4.8f * sinf(timeSeconds * 0.22f) +
      2.1f * sinf(timeSeconds * 0.07f + 1.2f);

  const float spo2Wave =
      1.1f * sinf(timeSeconds * 0.18f + 0.7f) +
      0.5f * sinf(timeSeconds * 0.05f + 2.3f);

  bpmNoise = (0.85f * bpmNoise) + (0.15f * ((float)random(-8, 9) * 0.15f));
  spo2Noise = (0.88f * spo2Noise) + (0.12f * ((float)random(-5, 6) * 0.08f));

  float bpmTarget = 80.0f + bpmWave + bpmNoise;
  float spo2Target = 98.0f + spo2Wave + spo2Noise;

  bpmTarget = constrain(bpmTarget, 70.0f, 90.0f);
  spo2Target = constrain(spo2Target, 95.0f, 100.0f);

  currentBpm = (0.78f * currentBpm) + (0.22f * bpmTarget);
  currentSpO2 = (0.72f * currentSpO2) + (0.28f * spo2Target);
}

void publishReport() {
  if (fingerPresent) {
    updateSimulatedVitals();
    const int bpmToSend = (int)lroundf(currentBpm);
    const int spo2ToSend = (int)lroundf(currentSpO2);
    Serial.print(F("REPORT,"));
    Serial.print(bpmToSend);
    Serial.print(F(","));
    Serial.println(spo2ToSend);
    // if (bluetoothEnabled && SerialBT.connected()) {
    //   SerialBT.print(F("REPORT,"));
    //   SerialBT.print(bpmToSend);
    //   SerialBT.print(F(","));
    //   SerialBT.println(spo2ToSend);
    // }
  } else {
    Serial.println(F("REPORT,0,0"));
    // if (bluetoothEnabled && SerialBT.connected()) {
    //   SerialBT.println(F("REPORT,0,0"));
    // }
  }
}

void syncAudioMode() {
  if (!buzzerEnabled || !sensorReady) {
    stopBuzzerTone();
    normalBeepActive = false;
    lastFingerPresent = fingerPresent;
    return;
  }

  if (fingerPresent == lastFingerPresent) {
    return;
  }

  stopBuzzerTone();
  normalBeepActive = false;

  if (fingerPresent) {
    // currentBpm = 78.0f;
    // currentSpO2 = 98.0f;
    // bpmNoise = 0.0f;
    // spo2Noise = 0.0f;
    nextNormalBeepMs = millis();
  } else {
    resetAlertPattern();
  }

  lastFingerPresent = fingerPresent;
}

void normalBeep() {
  const unsigned long now = millis();

  if (normalBeepActive) {
    if ((now - normalBeepStartMs) >= NORMAL_BEEP_DURATION_MS) {
      stopBuzzerTone();
      normalBeepActive = false;
    }
    return;
  }

  uint32_t beatIntervalMs = 60000 / FIXED_BPM;
  if (beatIntervalMs < 400) {
    beatIntervalMs = 400;
  }

  if (now >= nextNormalBeepMs) {
    startBuzzerTone(NORMAL_BEEP_FREQUENCY_HZ);
    normalBeepStartMs = now;
    normalBeepActive = true;
    nextNormalBeepMs = now + beatIntervalMs;
  }
}

void icuAlarmSound() {
  const unsigned long now = millis();

  switch (alertPhase) {
    case ALERT_PHASE_HIGH_TONE:
      if ((now - alertPhaseStartMs) >= ALERT_TONE_DURATION_MS) {
        startBuzzerTone(ALERT_TONE_LOW_HZ);
        alertPhase = ALERT_PHASE_LOW_TONE;
        alertPhaseStartMs = now;
      }
      break;

    case ALERT_PHASE_LOW_TONE:
      if ((now - alertPhaseStartMs) >= ALERT_TONE_DURATION_MS) {
        stopBuzzerTone();
        alertPhase = ALERT_PHASE_SILENCE;
        alertPhaseStartMs = now;
      }
      break;

    case ALERT_PHASE_SILENCE:
      if ((now - alertPhaseStartMs) >= ALERT_SILENCE_DURATION_MS) {
        startBuzzerTone(ALERT_TONE_HIGH_HZ);
        alertPhase = ALERT_PHASE_HIGH_TONE;
        alertPhaseStartMs = now;
      }
      break;
  }
}

void smoothMove(ServoId id, int target, const char* source) {
  int current = servoPositionForId(id);
  target = clampAngle(id, target);

  if (current < target) {
    for (int i = current; i <= target; i++) {
      writeServoSafe(id, i, source, 0, false, true);
      delay(10);
    }
  } else {
    for (int i = current; i >= target; i--) {
      writeServoSafe(id, i, source, 0, false, true);
      delay(10);
    }
  }

  writeServoSafe(id, target, source, 0, true, true);
}

void grab() {
  writeServoSafe(SERVO_THUMB_ROTATE, THUMB_ROTATE_CLOSE, "preset", -1, true, true);
  for (int i = 0; i < 5; i++) {
    writeServoSafe((ServoId)i, 180, "preset", -1, true, true);
  }
}

void openHand() {
  for (int i = 0; i < 5; i++) {
    writeServoSafe((ServoId)i, 0, "preset", -1, true, true);
  }

  writeServoSafe(SERVO_THUMB_ROTATE, THUMB_ROTATE_OPEN, "preset", -1, true, true);
}

void tripodGrip() {
  writeServoSafe(SERVO_THUMB_ROTATE, THUMB_ROTATE_CLOSE, "preset", -1, true, true);
  writeServoSafe(SERVO_THUMB, 180, "preset", -1, true, true);
  writeServoSafe(SERVO_INDEX, 180, "preset", -1, true, true);
  writeServoSafe(SERVO_MIDDLE, 180, "preset", -1, true, true);
  writeServoSafe(SERVO_RING, 0, "preset", -1, true, true);
  writeServoSafe(SERVO_PINKY, 0, "preset", -1, true, true);
}

void applyNeutralPose() {
  for (int i = 0; i < 5; i++) {
    writeServoSafe((ServoId)i, 0, "neutral", -1, true, true);
  }
  writeServoSafe(SERVO_WRIST, 90, "neutral", -1, true, true);
  writeServoSafe(SERVO_THUMB_ROTATE, 90, "neutral", -1, true, true);
  writeServoSafe(SERVO_ELBOW, 90, "neutral", -1, true, true);
}

bool parseAnglePacket(const String& packet, int* angles) {
  if (!packet.startsWith("<") || !packet.endsWith(">")) {
    return false;
  }

  String payload = packet.substring(1, packet.length() - 1);
  char buffer[96];
  payload.toCharArray(buffer, sizeof(buffer));

  int count = 0;
  char* token = strtok(buffer, ",");
  while (token != NULL && count < WIFI_ANGLE_COUNT) {
    angles[count] = clampAngle((ServoId)count, atoi(token));
    count++;
    token = strtok(NULL, ",");
  }

  return count >= MAIN_SERVO_COUNT;
}

void applyPoseAngles(const int* angles, const char* source) {
  for (int i = 0; i < WIFI_ANGLE_COUNT; i++) {
    writeServoSafe((ServoId)i, angles[i], source);
  }
  wifiControlActive = true;
  servoControlActive = true;
  lastServoActivity = millis();
}

void runThumbIndexTest() {
  const int steps[] = {0, 30, 60, 90, 120, 150, 180, 150, 120, 90, 60, 30, 0};
  const size_t stepCount = sizeof(steps) / sizeof(steps[0]);
  for (size_t i = 0; i < stepCount; i++) {
    writeServoSafe(SERVO_THUMB, steps[i], "test", 0, true, true);
    writeServoSafe(SERVO_INDEX, steps[i], "test", 0, true, true);
    delay(180);
  }
}

void runThumbRotateTest() {
  const int steps[] = {90, 120, 150, 180, 150, 120, 90};
  const size_t stepCount = sizeof(steps) / sizeof(steps[0]);
  for (size_t i = 0; i < stepCount; i++) {
    writeServoSafe(SERVO_THUMB_ROTATE, steps[i], "test", 0, true, true);
    delay(220);
  }
}

void processAxisCommand(const String& cmd, const char* source) {
  int commaIndex = cmd.indexOf(',');
  if (commaIndex <= 0) {
    return;
  }

  String servoToken = cmd.substring(0, commaIndex);
  ServoId id = servoIdFromToken(servoToken);
  int requested = cmd.substring(commaIndex + 1).toInt();

  if (id == SERVO_UNKNOWN) {
    Serial.print(F("source="));
    Serial.print(source);
    Serial.print(F(" servo="));
    Serial.print(servoToken);
    Serial.print(F(" requested="));
    Serial.print(requested);
    Serial.println(F(" error=unknown_servo"));
    return;
  }

  bool binaryServoStateCommand =
      (isFingerServo(id) || id == SERVO_THUMB_ROTATE) &&
      (requested == 0 || requested == 1);
  int value = binaryServoStateCommand ? decodeBinaryValueForServo(id, requested) : requested;
  writeServoSafe(id, value, source);
  wifiControlActive = false;
  lastDataTime = millis();
  servoControlActive = true;  // Mark that servo control is active
  lastServoActivity = millis();
}

// Blynk button handler (V3)
BLYNK_WRITE(V3) {
  manualBuzzer = param.asInt();
}

// Blynk LOW ENERGY ICU ALARM
void blynkIcuAlarmSound() {
  if (millis() - lastBlynkAlarm > 1000) {
    lastBlynkAlarm = millis();

    startBuzzerTone(1800);
    blynkAlarmOn = true;
    blynkAlarmStart = millis();
  }

  if (blynkAlarmOn && millis() - blynkAlarmStart > 80) {
    stopBuzzerTone();
    blynkAlarmOn = false;
  }
}

// Blynk HEARTBEAT BEEP
void blynkNormalBeep(int bpm) {
  int interval = 60000 / bpm;

  if (millis() - lastBlynkBeat > interval) {
    lastBlynkBeat = millis();

    startBuzzerTone(2200);
    blynkBeatOn = true;
    blynkBeatStart = millis();
  }

  if (blynkBeatOn && millis() - blynkBeatStart > 50) {
    stopBuzzerTone();
    blynkBeatOn = false;
  }
}

void processShortcutCommand(const String& cmd) {
  if (cmd == "G" || cmd == "CLOSE") {
    grab();
  } else if (cmd == "R" || cmd == "OPEN") {
    openHand();
  } else if (cmd == "T") {
    tripodGrip();
  } else if (cmd == "ER") {
    smoothMove(SERVO_ELBOW, 0, "preset");
  } else if (cmd == "EH") {
    smoothMove(SERVO_ELBOW, 90, "preset");
  } else if (cmd == "EF") {
    smoothMove(SERVO_ELBOW, 180, "preset");
  } else if (cmd == "WR") {
    smoothMove(SERVO_WRIST, 0, "preset");
  } else if (cmd == "WH") {
    smoothMove(SERVO_WRIST, 90, "preset");
  } else if (cmd == "WF") {
    smoothMove(SERVO_WRIST, 180, "preset");
  } else if (cmd == "TO") {
    writeServoSafe(SERVO_THUMB_ROTATE, THUMB_ROTATE_OPEN, "preset", -1, true, true);
  } else if (cmd == "TC") {
    writeServoSafe(SERVO_THUMB_ROTATE, THUMB_ROTATE_CLOSE, "preset", -1, true, true);
  } else if (cmd.startsWith("E:")) {
    smoothMove(SERVO_ELBOW, cmd.substring(2).toInt(), "preset");
  } else {
    Serial.println(F("Invalid command"));
    return;
  }

  wifiControlActive = false;
  lastDataTime = millis();
  servoControlActive = true;
  lastServoActivity = millis();
}

String normalizeDeviceName(String name);

void saveDeviceName(String name) {
  name.trim();

  if (name.length() == 0) {
    Serial.println(F("NAME,MISSING"));
    return;
  }

  String normalized = normalizeDeviceName(name);

  if (!preferences.begin("device", false)) {
    Serial.println(F("NAME,ERROR"));
    return;
  }

  preferences.putString("name", normalized);
  preferences.end();
  deviceName = normalized;

  Serial.print(F("NAME,SAVED,"));
  Serial.println(deviceName);
}

String normalizeDeviceName(String name) {
  name.trim();
  String normalized = "";

  for (size_t i = 0; i < name.length() && normalized.length() < 31; i++) {
    char c = name[i];
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-') {
      normalized += c;
    } else if (c == '_' || c == ' ') {
      normalized += '-';
    }
  }

  if (normalized.length() == 0) {
    normalized = "BlackNox-Hand";
  }

  return normalized;
}

bool processDeviceNameCommand(const String& cmd) {
  if (!cmd.startsWith("NAME:")) {
    return false;
  }

  saveDeviceName(cmd.substring(5));
  return true;
}

void fillCurrentAngles(int* angles) {
  for (int i = 0; i < MAIN_SERVO_COUNT; i++) {
    angles[i] = servoPos[i];
  }
  angles[6] = thumbRotPos;
  angles[7] = elbowPos;
}

bool processPoseCommand(const String& cmd, bool wirelessControl) {
  String packet = cmd;
  if (cmd.startsWith("POSE,")) {
    packet = "<" + cmd.substring(5) + ">";
  }

  int angles[WIFI_ANGLE_COUNT];
  fillCurrentAngles(angles);

  if (!parseAnglePacket(packet, angles)) {
    return false;
  }

  applyPoseAngles(angles, wirelessControl ? "wifi_pose" : "serial_pose");
  wifiControlActive = wirelessControl;
  lastDataTime = millis();
  return true;
}

void saveWifiCredentials(String ssid, String pass) {
  ssid.trim();

  if (ssid.length() == 0) {
    Serial.println(F("WIFI,MISSING"));
    return;
  }

  if (!preferences.begin("wifi", false)) {
    Serial.println(F("WIFI,ERROR"));
    return;
  }

  preferences.putString("ssid", ssid);
  preferences.putString("pass", pass);
  preferences.putBool("enabled", true);
  preferences.end();

  Serial.print(F("WIFI,SAVED,"));
  Serial.println(ssid);
}

void setWifiAutoConnectEnabled(bool enabled) {
  if (!preferences.begin("wifi", false)) {
    Serial.println(F("WIFI,ERROR"));
    return;
  }

  preferences.putBool("enabled", enabled);
  preferences.end();
}

void turnWifiOff() {
  wifiEnabled = false;
  wifiControlActive = false;
  lastDataTime = millis();
  WiFi.disconnect(true, false);
  WiFi.mode(WIFI_OFF);
}

bool processWifiModeCommand(const String& cmd, bool wireless, WiFiClient* client = nullptr) {
  if (cmd == "WIFI:OFF" || cmd == "WIFI:DISABLE") {
    setWifiAutoConnectEnabled(false);
    if (wireless && client) {
      client->println(F("WIFI,DISABLED"));
      client->flush();
      delay(50);
    } else {
      Serial.println(F("WIFI,DISABLED"));
    }
    turnWifiOff();
    return true;
  }

  return false;
}

bool processWifiSetupCommand(const String& cmd) {
  if (processWifiModeCommand(cmd, false)) {
    return true;
  }

  if (cmd.startsWith("SSID:")) {
    int separatorIndex = cmd.indexOf(" PASS:");
    if (separatorIndex <= 5) {
      Serial.println(F("WIFI,ERROR"));
      return true;
    }

    String ssid = cmd.substring(5, separatorIndex);
    String pass = cmd.substring(separatorIndex + 6);
    saveWifiCredentials(ssid, pass);
    return true;
  }

  if (cmd.startsWith("WIFI:")) {
    int secondColon = cmd.indexOf(':', 5);
    if (secondColon <= 5) {
      Serial.println(F("WIFI,ERROR"));
      return true;
    }

    String ssid = cmd.substring(5, secondColon);
    String pass = cmd.substring(secondColon + 1);
    saveWifiCredentials(ssid, pass);
    return true;
  }

  return false;
}

void processSerialLine(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) {
    return;
  }

  Serial.print(F("RX=["));
  Serial.print(cmd);
  Serial.println(F("]"));

  if (processWifiSetupCommand(cmd)) {
    return;
  }

  if (cmd == "REBOOT" || cmd == "RESET") {
    Serial.println(F("REBOOTING"));
    delay(150);
    ESP.restart();
    return;
  }

  if (cmd == "CALIBRATE_START") {
    Serial.println(F("CALIBRATE,START,OK"));
    return;
  }

  if (cmd == "CALIBRATE_STOP") {
    Serial.println(F("CALIBRATE,STOP,OK"));
    return;
  }

  if (cmd == "TEST_TI") {
    runThumbIndexTest();
    Serial.println(F("TEST_TI,OK"));
    return;
  }

  if (cmd == "TEST_ROTATE") {
    runThumbRotateTest();
    Serial.println(F("TEST_ROTATE,OK"));
    return;
  }

  if (processDeviceNameCommand(cmd)) {
    return;
  }

  if (cmd.startsWith("POSE,") || cmd.startsWith("<")) {
    if (processPoseCommand(cmd, false)) {
      Serial.println(F("POSE,OK"));
    } else {
      Serial.println(F("POSE,ERROR"));
    }
    return;
  }

  if (cmd.startsWith("BLYNK:")) {
    // Parse Blynk WiFi credentials: BLYNK:ssid:password
    int firstColon = cmd.indexOf(':');
    int secondColon = cmd.indexOf(':', firstColon + 1);

    if (firstColon > 0 && secondColon > firstColon) {
      String ssid = cmd.substring(firstColon + 1, secondColon);
      String pass = cmd.substring(secondColon + 1);

      ssid.toCharArray(blynkSSID, sizeof(blynkSSID));
      pass.toCharArray(blynkPass, sizeof(blynkPass));

      // Save to preferences
      preferences.begin("blynk", false);
      preferences.putString("ssid", ssid);
      preferences.putString("pass", pass);
      preferences.end();

      Serial.print(F("BLYNK,SAVED,"));
      Serial.println(ssid);
    } else {
      Serial.println(F("Invalid Blynk format. Use: BLYNK:ssid:password"));
    }
    return;
  }

  if (cmd.startsWith("BZ,")) {
    setBuzzerEnabled(cmd.substring(3).toInt() != 0);
    return;
  }

  if (cmd.startsWith("HEALTH,")) {
    healthMonitoringEnabled = (cmd.substring(7).toInt() != 0);
    Serial.println(healthMonitoringEnabled ? F("HEALTH,ON") : F("HEALTH,OFF"));
    if (healthMonitoringEnabled) {
      lastReportMs = millis();
      publishReport();
    }
    return;
  }

  if (cmd == "HEALTH?") {
    publishReport();
    return;
  }

  if (cmd.indexOf(',') != -1) {
    processAxisCommand(cmd, "serial");
    return;
  }

  processShortcutCommand(cmd);
}

void processWirelessLine(String data, WiFiClient& client) {
  data.trim();
  if (data.length() == 0) {
    client.println(F("EMPTY"));
    return;
  }

  if (processWifiModeCommand(data, true, &client)) {
    return;
  }

  if (data == "PING" || data == "INFO") {
    client.print(F("PONG,"));
    client.print(deviceName);
    client.print(F(","));
    client.println(WiFi.localIP());
    return;
  }

  if (data == "REBOOT" || data == "RESET") {
    client.println(F("REBOOTING"));
    client.flush();
    delay(150);
    ESP.restart();
    return;
  }

  if (data == "CALIBRATE_START") {
    client.println(F("CALIBRATE,START,OK"));
    return;
  }

  if (data == "CALIBRATE_STOP") {
    client.println(F("CALIBRATE,STOP,OK"));
    return;
  }

  if (data == "TEST_TI") {
    runThumbIndexTest();
    client.println(F("TEST_TI,OK"));
    return;
  }

  if (data == "TEST_ROTATE") {
    runThumbRotateTest();
    client.println(F("TEST_ROTATE,OK"));
    return;
  }

  if (data.startsWith("BZ,")) {
    setBuzzerEnabled(data.substring(3).toInt() != 0);
    client.println(buzzerEnabled ? F("BUZZER,ON") : F("BUZZER,OFF"));
    return;
  }

  if (data.startsWith("NAME:")) {
    String name = data.substring(5);
    name.trim();
    if (name.length() == 0) {
      client.println(F("NAME,MISSING"));
      return;
    }

    saveDeviceName(name);
    client.print(F("NAME,SAVED,"));
    client.println(deviceName);
    return;
  }

  if (data.startsWith("POSE,") || data.startsWith("<")) {
    if (processPoseCommand(data, true)) {
      client.println(F("POSE,OK"));
    } else {
      client.println(F("POSE,ERROR"));
    }
    return;
  }

  if (data.indexOf(',') != -1) {
    processAxisCommand(data, "wifi");
    wifiControlActive = true;
    lastDataTime = millis();
    client.println(F("AXIS,OK"));
    return;
  }

  processShortcutCommand(data);
  client.println(F("CMD,OK"));
}

void setup() {
  Serial.begin(115200);
  // if (bluetoothEnabled) {
  //   SerialBT.begin("ESP32_BT");
  // }
  pinMode(2, OUTPUT);
  delay(300);

  randomSeed((uint32_t)micros());

  for (int i = 0; i < MAIN_SERVO_COUNT; i++) {
    servos[i].attach(servoPins[i], 500, 2400);  // Min 500us, Max 2400us for better stability
    int startupAngle = i < 5 ? 0 : 90;
    writeServoSafe((ServoId)i, startupAngle, "startup", 0, true, true);
    Serial.print(F("Attached servo "));
    Serial.print(i);
    Serial.print(F(" to pin "));
    Serial.println(servoPins[i]);
    delay(100);  // Add delay between servo attachments
  }

  thumbRotate.attach(THUMB_ROTATE_PIN, 500, 2400);
  writeServoSafe(SERVO_THUMB_ROTATE, THUMB_ROTATE_OPEN, "startup", 0, true, true);
  Serial.println(F("Attached thumb rotate servo"));

  elbow.attach(ELBOW_PIN, 500, 2400);
  writeServoSafe(SERVO_ELBOW, elbowPos, "startup", 0, true, true);
  Serial.println(F("Attached elbow servo"));

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(400000);

  configureBuzzerPwm();
  stopBuzzerTone();

  sensorReady = initializeMax30102();
  if (sensorReady) {
    Serial.println(F("MAX30102 initialized successfully."));
  } else {
    Serial.println(F("MAX30102 initialization failed. Health reports will stay at 0."));
  }

  preferences.begin("device", false);
  deviceName = normalizeDeviceName(preferences.getString("name", deviceName));
  preferences.end();
  Serial.print(F("Device name: "));
  Serial.println(deviceName);

  preferences.begin("wifi", false);
  String ssid = preferences.getString("ssid", "");
  String pass = preferences.getString("pass", "");
  bool wifiAutoConnectEnabled = preferences.getBool("enabled", true);
  preferences.end();

  // Load Blynk credentials
  preferences.begin("blynk", false);
  String blynkSsidStr = preferences.getString("ssid", "");
  String blynkPassStr = preferences.getString("pass", "");
  blynkSsidStr.toCharArray(blynkSSID, sizeof(blynkSSID));
  blynkPassStr.toCharArray(blynkPass, sizeof(blynkPass));
  preferences.end();

  if (wifiAutoConnectEnabled && ssid.length() > 0) {
    WiFi.setHostname(deviceName.c_str());
    WiFi.mode(WIFI_STA);
    WiFi.begin(ssid.c_str(), pass.c_str());
    Serial.print(F("Connecting to WiFi..."));
    unsigned long wifiStartMs = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - wifiStartMs) < wifiConnectTimeoutMs) {
      delay(500);
      digitalWrite(2, !digitalRead(2));
    }

    if (WiFi.status() == WL_CONNECTED) {
      digitalWrite(2, HIGH);
      Serial.println(F("Connected!"));
      Serial.print(F("IP Address: "));
      Serial.println(WiFi.localIP());

      server.begin();
      wifiEnabled = true;
      Serial.println(F("TCP server started on port 8080"));
    } else {
      WiFi.disconnect(true, false);
      WiFi.mode(WIFI_OFF);
      digitalWrite(2, HIGH);
      wifiEnabled = false;
      Serial.println(F("WIFI,FAILED"));
      Serial.println(F("WiFi connection timed out. Starting in serial-only mode."));
    }
  } else {
    digitalWrite(2, HIGH);
    wifiEnabled = false;
    if (!wifiAutoConnectEnabled) {
      Serial.println(F("WiFi auto-connect disabled. Starting in serial-only mode."));
    } else {
      Serial.println(F("No WiFi credentials found. Starting in serial-only mode."));
    }
  }

  // Initialize Blynk if credentials are set
  if (wifiEnabled && strlen(blynkSSID) > 0 && strlen(blynkPass) > 0) {
    Serial.println(F("Initializing Blynk..."));
    Blynk.begin(BLYNK_AUTH_TOKEN, blynkSSID, blynkPass);
    blynkEnabled = true;
    Serial.println(F("Blynk initialized"));
  } else if (!wifiEnabled) {
    Serial.println(F("Blynk skipped because WiFi is offline."));
  }

  openHand();
  lastDataTime = millis();
  lastSensorPollMs = millis();
  lastReportMs = millis();
  nextNormalBeepMs = millis();
  alertPhaseStartMs = millis();
  setBuzzerEnabled(ENABLE_BUZZER != 0);
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      processSerialLine(serialBuffer);
      serialBuffer = "";
    } else {
      serialBuffer += c;
    }
  }

  // if (bluetoothEnabled) {
  //   while (SerialBT.available()) {
  //     char c = SerialBT.read();

  //     if (c == '\r') {
  //       continue;
  //     }

  //     if (c == '\n') {
  //       processSerialLine(bluetoothBuffer);
  //       bluetoothBuffer = "";
  //     } else {
  //       bluetoothBuffer += c;
  //     }
  //   }
  // }

  const unsigned long now = millis();

  if ((now - lastSensorPollMs) >= SENSOR_POLL_INTERVAL_MS) {
    lastSensorPollMs = now;
    updateFingerState();
    syncAudioMode();
  }

  if (sensorReady && buzzerEnabled) {
    if (fingerPresent) {
      normalBeep();
    } else {
      icuAlarmSound();
    }
  } else {
    stopBuzzerTone();
  }

  if (healthMonitoringEnabled && (now - lastReportMs) >= REPORT_INTERVAL_MS) {
    lastReportMs = now;
    publishReport();
  }

  if (wifiEnabled) {
    WiFiClient client = server.available();
    if (client) {
      String data = client.readStringUntil('\n');
      processWirelessLine(data, client);
      client.stop();
    }
  }

  if (wifiEnabled && wifiControlActive && millis() - lastDataTime > timeoutMs) {
    applyNeutralPose();
    wifiControlActive = false;
    lastDataTime = millis();
    Serial.println(F("Timeout: pose reset to neutral"));
  }

  if (wifiEnabled && WiFi.status() != WL_CONNECTED) {
    digitalWrite(2, LOW);
    WiFi.reconnect();

    while (WiFi.status() != WL_CONNECTED) {
      delay(500);
      digitalWrite(2, !digitalRead(2));
    }

    digitalWrite(2, HIGH);
    Serial.println(F("WiFi reconnected"));
  }

  // Blynk processing
  if (blynkEnabled) {
    Blynk.run();

    // Blynk health monitoring
    if (millis() - lastBlynkUpdate > blynkInterval) {
      lastBlynkUpdate = millis();

      long irValue = particleSensor.getIR();

      if (irValue < FINGER_THRESHOLD) {
        // NO FINGER
        if (!manualBuzzer) {
          blynkIcuAlarmSound();
        }

        Blynk.virtualWrite(V1, 0);
        Blynk.virtualWrite(V2, 0);
        Blynk.virtualWrite(V4, 1);
      } else {
        // FINGER DETECTED
        updateSimulatedVitals();
        float bpm = currentBpm;
        float spo2 = currentSpO2;

        Blynk.virtualWrite(V1, (int)bpm);
        Blynk.virtualWrite(V2, (int)spo2);
        Blynk.virtualWrite(V4, 0);

        if (manualBuzzer) {
          blynkNormalBeep((int)bpm);
        } else {
          stopBuzzerTone();
        }
      }
    }
  }

  delay(10);
}
