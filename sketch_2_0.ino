#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>

// ===== User Config =====
constexpr uint8_t PIR_PIN   = 19;
constexpr uint8_t TRIG_PIN  = 5;
constexpr uint8_t ECHO_PIN  = 18;
constexpr uint8_t IR_PIN    = 4;
constexpr uint8_t SERVO_PIN = 21;

constexpr int LOCK_ANGLE    = 90;
constexpr int UNLOCK_ANGLE  = 0;
constexpr float THRESHOLD_CM = 30.0f;
constexpr uint32_t UNLOCK_MS = 5000UL;

constexpr uint32_t ECHO_TIMEOUT_US = 30000UL;
constexpr uint8_t  SAMPLES = 5;
constexpr uint16_t MEASUREMENT_INTERVAL_MS = 150;
constexpr uint16_t LOOP_INTERVAL_MS = 100;

// ===== Wi-Fi Config =====
const char* ssid = "TP-LINK_E0C6";         // Replace with your Wi-Fi name
const char* password = "77529695"; // Replace with your Wi-Fi password
WebServer server(80);

// ===== Globals =====
Servo lockServo;

enum class LockState : uint8_t { Locked, Unlocked };
LockState lockState = LockState::Locked;

uint32_t unlockUntil = 0;
uint32_t lastMeasureAt = 0;
float lastDistanceCM = 9999.0f;

// ===== Setup =====
void setup() {
  Serial.begin(115200);
  delay(50);
  pinMode(PIR_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(IR_PIN, INPUT);

  lockServo.attach(SERVO_PIN);
  setLocked(true);

  // Wi-Fi setup
  Serial.begin(115200);
  WiFi.begin("TP-LINK_E0C6", "77529695");
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected!");
  delay(1000);
  Serial.println(WiFi.localIP());
  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.localIP());

  // Web server routes
  server.on("/", []() {
    server.send(200, "text/html",
      "<h1>Smart Lock</h1><button onclick=\"fetch('/unlock')\">Unlock</button>");
  });

  server.on("/unlock", []() {
    setLocked(false);
    unlockUntil = millis() + UNLOCK_MS;
    Serial.println(F("Lock disengaged (web command)."));
    server.send(200, "text/html", "<h1>Unlocked!</h1>");
  });

  server.begin();
  Serial.println("Web server started");

  Serial.println(F("Smart Lock System Initialized"));
}

// ===== Main Loop =====
void loop() {
  const uint32_t now = millis();
  server.handleClient();

  // Serial command input
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "UNLOCK") {
      setLocked(false);
      unlockUntil = now + UNLOCK_MS;
      Serial.println(F("Lock disengaged (serial command)."));
    }
  }

  // Ultrasonic measurement
  if (now - lastMeasureAt >= MEASUREMENT_INTERVAL_MS) {
    lastMeasureAt = now;
    lastDistanceCM = readDistanceCM_Median();
    Serial.printf("Distance: %.1f cm\n", lastDistanceCM);
  }

  // Sensor readings
  const bool motion = (digitalRead(PIR_PIN) == HIGH);
  const bool irDetected = (digitalRead(IR_PIN) == LOW);

  if (motion) Serial.println(F("Motion detected (PIR)"));
  if (irDetected) Serial.println(F("IR sensor: Object detected"));

  // Unlock logic
  maybeHandleUnlock(lastDistanceCM, motion, irDetected);

  delay(LOOP_INTERVAL_MS);
}

// ===== Unlock Logic =====
void maybeHandleUnlock(float distance, bool motion, bool irDetected) {
  const uint32_t now = millis();

  if (lockState == LockState::Locked) {
    if (motion && (distance < THRESHOLD_CM) && irDetected) {
      setLocked(false);
      unlockUntil = now + UNLOCK_MS;
      Serial.println(F("Lock disengaged (all conditions met)."));
    }
  } else {
    if ((int32_t)(now - unlockUntil) >= 0) {
      setLocked(true);
      Serial.println(F("Lock engaged (timer expired)."));
    }
  }
}

void setLocked(bool locked) {
  lockServo.write(locked ? LOCK_ANGLE : UNLOCK_ANGLE);
  lockState = locked ? LockState::Locked : LockState::Unlocked;
}

// ===== Ultrasonic Median Filter =====
float readDistanceCM_Median() {
  float vals[SAMPLES];
  for (uint8_t i = 0; i < SAMPLES; i++) {
    vals[i] = readDistanceOnceCM();
    delayMicroseconds(2000);
  }

  for (uint8_t i = 1; i < SAMPLES; i++) {
    float key = vals[i];
    int j = i - 1;
    while (j >= 0 && vals[j] > key) {
      vals[j + 1] = vals[j];
      j--;
    }
    vals[j + 1] = key;
  }
  return vals[SAMPLES / 2];
}

float readDistanceOnceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return 10000.0f;

  return (duration * 0.034f) * 0.5f;
}

