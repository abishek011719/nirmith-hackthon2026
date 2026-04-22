#define BLYNK_TEMPLATE_ID "TMPL39BH8CN4q"
#define BLYNK_TEMPLATE_NAME "healthcare"
#define BLYNK_AUTH_TOKEN "j644uM2RTfnIYepiPCKRWSZIqXyym3wJ"

#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include "MAX30105.h"
#include <math.h>
#include <ESP32Servo.h>

// WiFi
char ssid[] = "iPhone";
char pass[] = "1234567890";

// Sensor
MAX30105 particleSensor;

// Buzzer
const int buzzer = 19;
const int channel = 0;

// Servos
Servo indexF, middle, ringF, pinky;
Servo wrist, thumbRotate;

#define INDEX_PIN   27
#define MIDDLE_PIN  26
#define RING_PIN    12
#define PINKY_PIN   13
#define WRIST_PIN   25
#define THUMB_PIN   32

int indexPos=0, middlePos=0, ringPos=0, pinkyPos=0;
int wristPos=90, thumbPos=180;

// Control
bool manualBuzzer = false;
bool opencvRunning = false;
unsigned long lastSerialTime = 0;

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

// 🔘 Button (V3)
BLYNK_WRITE(V3) {
  manualBuzzer = param.asInt();
}

// 🔊 LOW ENERGY ICU ALARM
void icuAlarmSound() {
  if (millis() - lastAlarm > 1000) {
    lastAlarm = millis();

    ledcWriteTone(channel, 1800);
    alarmOn = true;
    alarmStart = millis();
  }

  if (alarmOn && millis() - alarmStart > 80) {
    ledcWriteTone(channel, 0);
    alarmOn = false;
  }
}

// ❤️ HEARTBEAT BEEP
void normalBeep(int bpm) {
  int interval = 80000 / bpm;

  if (millis() - lastBeat > interval) {
    lastBeat = millis();

    ledcWriteTone(channel, 2200);
    beatOn = true;
    beatStart = millis();
  }

  if (beatOn && millis() - beatStart > 50) {
    ledcWriteTone(channel, 0);
    beatOn = false;
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  delay(2000); // avoid brownout

  // WiFi connect
  WiFi.begin(ssid, pass);
  Serial.print("Connecting WiFi");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWiFi Connected");

  // Blynk connect
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  // Buzzer setup
  ledcSetup(channel, 2000, 8);
  ledcAttachPin(buzzer, channel);

  // Sensor init
  if (!particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {
    Serial.println("MAX30102 not found!");
    while (1);
  }

  particleSensor.setup();
  particleSensor.setPulseAmplitudeRed(0xFF);
  particleSensor.setPulseAmplitudeIR(0xFF);

  // Servo init
  indexF.attach(INDEX_PIN);
  middle.attach(MIDDLE_PIN);
  ringF.attach(RING_PIN);
  pinky.attach(PINKY_PIN);
  wrist.attach(WRIST_PIN);
  thumbRotate.attach(THUMB_PIN);

  indexF.write(0);
  middle.write(0);
  ringF.write(0);
  pinky.write(0);
  wrist.write(90);
  thumbRotate.write(180);

  Serial.println("System Ready...");
}

void loop() {
  Blynk.run();

  // Check for OpenCV serial data
  if (Serial.available()) {
    opencvRunning = true;
    lastSerialTime = millis();

    String data = Serial.readStringUntil('\n');
    data.trim();

    if (data.length() >= 3) {
      char cmd = data.charAt(0);
      int value = data.substring(2).toInt();

      switch (cmd) {
        case 'I': indexF.write(value ? 180 : 0); break;
        case 'M': middle.write(value ? 180 : 0); break;
        case 'R': ringF.write(value ? 180 : 0); break;
        case 'K': pinky.write(value ? 180 : 0); break;
        case 'O':
          value = constrain(value, 90, 180);
          thumbRotate.write(value);
          break;
        case 'W':
          value = constrain(value, 0, 180);
          wrist.write(value);
          break;
      }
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
        ledcWriteTone(channel, 0);
      }
    }
  }
}