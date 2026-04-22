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
const int WIFI_ANGLE_COUNT = 7;

Servo servos[MAIN_SERVO_COUNT];
const int servoPins[MAIN_SERVO_COUNT] = {
26,  // Thumb
  15,    // Index (changed from 4 to 15)
  14,  // Middle
  12,  // Ring
  13,  // Pinky
  25   // Wrist
};

Servo thumbRotate;
Servo elbow;
MAX30105 particleSensor;

const int THUMB_ROTATE_PIN = 32;
const int ELBOW_PIN = 33;
const uint8_t I2C_SDA_PIN = 21;
const uint8_t I2C_SCL_PIN = 22;
const uint8_t BUZZER_PIN = 19;

const char* apSSID = "Hamara_Hand_Setup";
const char* apPass = "";
// Blynk WiFi credentials (will be set through software)
char blynkSSID[32] = "";
char blynkPass[32] = "";
bool blynkEnabled = false;
WiFiServer server(8080);
Preferences preferences;

unsigned long lastDataTime = 0;
const unsigned long timeoutMs = 5000;
bool wifiEnabled = false;
bool wifiControlActive = false;
bool bluetoothEnabled = false;

int servoPos[MAIN_SERVO_COUNT] = {90, 90, 90, 90, 90, 90};
int wristPos = 90;
int thumbRotPos = 90;
int elbowPos = 0;

const int THUMB_OPEN = 90;
const int THUMB_CLOSE = 170;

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

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || (ESP_ARDUINO_VERSION_MAJOR < 3)
const uint8_t BUZZER_LEDC_CHANNEL = 0;
#endif

bool sensorReady = false;
bool fingerPresent = false;
bool lastFingerPresent = false;
bool buzzerEnabled = true;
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
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  if (!ledcAttach(BUZZER_PIN, NORMAL_BEEP_FREQUENCY_HZ, BUZZER_PWM_RESOLUTION)) {
    Serial.println(F("Warning: ledcAttach failed for buzzer"));
  }
#else
  ledcSetup(BUZZER_LEDC_CHANNEL, NORMAL_BEEP_FREQUENCY_HZ, BUZZER_PWM_RESOLUTION);
  ledcAttachPin(BUZZER_PIN, BUZZER_LEDC_CHANNEL);
  ledcWrite(BUZZER_LEDC_CHANNEL, 0);
#endif
}

void startBuzzerTone(uint32_t frequencyHz) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWriteTone(BUZZER_PIN, frequencyHz);
#else
  ledcWriteTone(BUZZER_LEDC_CHANNEL, frequencyHz);
  ledcWrite(BUZZER_LEDC_CHANNEL, 128);
#endif
}

void stopBuzzerTone() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWriteTone(BUZZER_PIN, 0);
#else
  ledcWrite(BUZZER_LEDC_CHANNEL, 0);
#endif
}

void resetAlertPattern() {
  alertPhase = ALERT_PHASE_HIGH_TONE;
  alertPhaseStartMs = millis();
  startBuzzerTone(ALERT_TONE_HIGH_HZ);
}

void setBuzzerEnabled(bool enabled) {
  buzzerEnabled = enabled;
  stopBuzzerTone();
  normalBeepActive = false;
  nextNormalBeepMs = millis();
  lastFingerPresent = fingerPresent;
  Serial.println(enabled ? F("BUZZER,ON") : F("BUZZER,OFF"));
  // if (bluetoothEnabled && SerialBT.connected()) {
  //   SerialBT.println(enabled ? F("BUZZER,ON") : F("BUZZER,OFF"));
  // }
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

void smoothMove(Servo& servo, int& current, int target) {
  target = constrain(target, 0, 180);

  if (current < target) {
    for (int i = current; i <= target; i++) {
      servo.write(i);
      delay(10);
    }
  } else {
    for (int i = current; i >= target; i--) {
      servo.write(i);
      delay(10);
    }
  }

  current = target;
}

void grab() {
  if (thumbRotPos != THUMB_CLOSE) {
    thumbRotate.write(THUMB_CLOSE);
    thumbRotPos = THUMB_CLOSE;
  }

  for (int i = 0; i < 5; i++) {
    servos[i].write(180);
    servoPos[i] = 180;
  }
}

void openHand() {
  for (int i = 0; i < 5; i++) {
    servos[i].write(0);
    servoPos[i] = 0;
  }

  if (thumbRotPos != THUMB_OPEN) {
    thumbRotate.write(THUMB_OPEN);
    thumbRotPos = THUMB_OPEN;
  }
}

void tripodGrip() {
  if (thumbRotPos != THUMB_CLOSE) {
    thumbRotate.write(THUMB_CLOSE);
    thumbRotPos = THUMB_CLOSE;
  }

  servos[0].write(180);
  servos[1].write(180);
  servos[2].write(180);
  servos[3].write(0);
  servos[4].write(0);

  servoPos[0] = 180;
  servoPos[1] = 180;
  servoPos[2] = 180;
  servoPos[3] = 0;
  servoPos[4] = 0;
}

void applyNeutralPose() {
  // Fingers 0-4 to 0
  for (int i = 0; i < 5; i++) {
    servos[i].write(0);
    servoPos[i] = 0;
  }

  // Wrist to 90
  servos[5].write(90);
  servoPos[5] = 90;
  wristPos = 90;

  // Thumb rotate to 90
  thumbRotate.write(90);
  thumbRotPos = 90;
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
    angles[count++] = constrain(atoi(token), 0, 180);
    token = strtok(NULL, ",");
  }

  return count >= MAIN_SERVO_COUNT;
}

void applyWifiAngles(const int* angles) {
  for (int i = 0; i < MAIN_SERVO_COUNT; i++) {
    servos[i].write(angles[i]);
    servoPos[i] = angles[i];
  }

  wristPos = servoPos[5];
  thumbRotate.write(angles[6]);
  thumbRotPos = angles[6];
  wifiControlActive = true;
}

void processAxisCommand(const String& cmd) {
  int commaIndex = cmd.indexOf(',');
  if (commaIndex <= 0) {
    return;
  }

  char axis = cmd[0];
  int value = constrain(cmd.substring(commaIndex + 1).toInt(), 0, 180);
  int fingerAngle = decodeFingerValue(value);

  // Debug: Print all received commands
  Serial.print(F("Received cmd: "));
  Serial.print(cmd);
  Serial.print(F(" -> axis: "));
  Serial.print(axis);
  Serial.print(F(" value: "));
  Serial.println(value);

  // Add small delay to prevent servo jittering from rapid commands
  static unsigned long lastServoCommand = 0;
  if (millis() - lastServoCommand < 50) {  // Minimum 50ms between commands
    return;
  }
  lastServoCommand = millis();

  switch (axis) {
    case 'T':
      if (abs(fingerAngle - servoPos[0]) > 2) {  // Only move if change > 2 degrees
        servos[0].write(fingerAngle);
        servoPos[0] = fingerAngle;
      }
      break;

    case 'I':
      // Special debug for index finger
      Serial.print(F("Processing index: angle="));
      Serial.print(fingerAngle);
      Serial.print(F(", current="));
      Serial.println(servoPos[1]);
      
      if (abs(fingerAngle - servoPos[1]) > 1) {  // Reduced threshold for testing
        Serial.print(F("Moving index to: "));
        Serial.println(fingerAngle);
        servos[1].write(fingerAngle);
        servoPos[1] = fingerAngle;
      } else {
        Serial.println(F("Index change too small, skipping"));
      }
      break;

    case 'M':
      if (abs(fingerAngle - servoPos[2]) > 2) {  // Only move if change > 2 degrees
        servos[2].write(fingerAngle);
        servoPos[2] = fingerAngle;
      }
      break;

    case 'R':
      if (abs(fingerAngle - servoPos[3]) > 2) {  // Only move if change > 2 degrees
        servos[3].write(fingerAngle);
        servoPos[3] = fingerAngle;
      }
      break;

    case 'K':
    case 'P':
      if (abs(fingerAngle - servoPos[4]) > 2) {  // Only move if change > 2 degrees
        servos[4].write(fingerAngle);
        servoPos[4] = fingerAngle;
      }
      break;

    case 'W':
      if (abs(value - servoPos[5]) > 2) {  // Only move if change > 2 degrees
        servos[5].write(value);
        servoPos[5] = value;
        wristPos = value;
      }
      break;

    case 'O':
      value = constrain(value, 90, 180);
      if (abs(value - thumbRotPos) > 2) {  // Only move if change > 2 degrees
        thumbRotate.write(value);
        thumbRotPos = value;
      }
      break;

    case 'E':
      if (abs(value - elbowPos) > 2) {  // Only move if change > 2 degrees
        elbow.write(value);
        elbowPos = value;
      }
      break;

    default:
      Serial.println(F("Invalid axis command"));
      return;
  }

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

    ledcWriteTone(BUZZER_LEDC_CHANNEL, 1800);
    blynkAlarmOn = true;
    blynkAlarmStart = millis();
  }

  if (blynkAlarmOn && millis() - blynkAlarmStart > 80) {
    ledcWriteTone(BUZZER_LEDC_CHANNEL, 0);
    blynkAlarmOn = false;
  }
}

// Blynk HEARTBEAT BEEP
void blynkNormalBeep(int bpm) {
  int interval = 60000 / bpm;

  if (millis() - lastBlynkBeat > interval) {
    lastBlynkBeat = millis();

    ledcWriteTone(BUZZER_LEDC_CHANNEL, 2200);
    blynkBeatOn = true;
    blynkBeatStart = millis();
  }

  if (blynkBeatOn && millis() - blynkBeatStart > 50) {
    ledcWriteTone(BUZZER_LEDC_CHANNEL, 0);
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
    smoothMove(elbow, elbowPos, 0);
  } else if (cmd == "EH") {
    smoothMove(elbow, elbowPos, 90);
  } else if (cmd == "EF") {
    smoothMove(elbow, elbowPos, 180);
  } else if (cmd == "WR") {
    smoothMove(servos[5], wristPos, 0);
    servoPos[5] = wristPos;
  } else if (cmd == "WH") {
    smoothMove(servos[5], wristPos, 90);
    servoPos[5] = wristPos;
  } else if (cmd == "WF") {
    smoothMove(servos[5], wristPos, 180);
    servoPos[5] = wristPos;
  } else if (cmd == "TO") {
    thumbRotate.write(THUMB_OPEN);
    thumbRotPos = THUMB_OPEN;
  } else if (cmd == "TC") {
    thumbRotate.write(THUMB_CLOSE);
    thumbRotPos = THUMB_CLOSE;
  } else if (cmd.startsWith("E:")) {
    smoothMove(elbow, elbowPos, cmd.substring(2).toInt());
  } else {
    Serial.println(F("Invalid command"));
    return;
  }

  wifiControlActive = false;
  lastDataTime = millis();
}

void processSerialLine(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) {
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

      Serial.print(F("Blynk WiFi set to: "));
      Serial.print(ssid);
      Serial.print(F(" / "));
      Serial.println(pass);

      // Save to preferences
      preferences.begin("blynk", false);
      preferences.putString("ssid", ssid);
      preferences.putString("pass", pass);
      preferences.end();

      Serial.println(F("Blynk credentials saved. Reboot to connect."));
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
    processAxisCommand(cmd);
    return;
  }

  processShortcutCommand(cmd);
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
    servos[i].write(90);
    Serial.print(F("Attached servo "));
    Serial.print(i);
    Serial.print(F(" to pin "));
    Serial.println(servoPins[i]);
    delay(100);  // Add delay between servo attachments
  }

  thumbRotate.attach(THUMB_ROTATE_PIN, 500, 2400);
  thumbRotate.write(THUMB_OPEN);
  thumbRotPos = THUMB_OPEN;
  Serial.println(F("Attached thumb rotate servo"));

  elbow.attach(ELBOW_PIN, 500, 2400);
  elbow.write(elbowPos);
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

  preferences.begin("wifi", false);
  String ssid = preferences.getString("ssid", "");
  String pass = preferences.getString("pass", "");

  // Load Blynk credentials
  preferences.begin("blynk", false);
  String blynkSsidStr = preferences.getString("ssid", "");
  String blynkPassStr = preferences.getString("pass", "");
  blynkSsidStr.toCharArray(blynkSSID, sizeof(blynkSSID));
  blynkPassStr.toCharArray(blynkPass, sizeof(blynkPass));
  preferences.end();

  if (ssid.length() > 0) {
    WiFi.begin(ssid.c_str(), pass.c_str());
    Serial.print(F("Connecting to WiFi..."));
    while (WiFi.status() != WL_CONNECTED) {
      delay(500);
      digitalWrite(2, !digitalRead(2));
    }

    digitalWrite(2, HIGH);
    Serial.println(F("Connected!"));
    Serial.print(F("IP Address: "));
    Serial.println(WiFi.localIP());

    server.begin();
    wifiEnabled = true;
    Serial.println(F("TCP server started on port 8080"));
  } else {
    digitalWrite(2, HIGH);
    Serial.println(F("No WiFi credentials found. Starting in serial-only mode."));
  }

  // Initialize Blynk if credentials are set
  if (strlen(blynkSSID) > 0 && strlen(blynkPass) > 0) {
    Serial.println(F("Initializing Blynk..."));
    Blynk.begin(BLYNK_AUTH_TOKEN, blynkSSID, blynkPass);
    blynkEnabled = true;
    Serial.println(F("Blynk initialized"));
  }

  openHand();
  lastDataTime = millis();
  lastSensorPollMs = millis();
  lastReportMs = millis();
  nextNormalBeepMs = millis();
  alertPhaseStartMs = millis();
  setBuzzerEnabled(true);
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
      data.trim();

      if (data.length() > 0) {
        int angles[WIFI_ANGLE_COUNT] = {
          servoPos[0],
          servoPos[1],
          servoPos[2],
          servoPos[3],
          servoPos[4],
          servoPos[5],
          thumbRotPos
        };

        if (parseAnglePacket(data, angles)) {
          applyWifiAngles(angles);
          lastDataTime = millis();
          Serial.print(F("Angles updated: "));
          Serial.println(data);
        } else {
          Serial.println(F("Invalid WiFi packet"));
        }
      }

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
          ledcWriteTone(BUZZER_LEDC_CHANNEL, 0);
        }
      }
    }
  }

  delay(10);
}
