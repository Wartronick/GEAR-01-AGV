#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <ArduinoOTA.h>

// ============================================================
// 1. NETWORK & MQTT CONFIGURATION
// ============================================================
// Replace with your local Wi-Fi credentials and MQTT broker IP
const char* ssid        = "YOUR_WIFI_SSID";
const char* password    = "YOUR_WIFI_PASSWORD";
const char* mqtt_server = "YOUR_MQTT_BROKER_IP";

// --- PINOUT (ESP8266 NodeMCU) ---
#define MOTOR_R1    D0
#define MOTOR_R2    D1
#define MOTOR_L1    D2
#define MOTOR_L2    D3
#define TRIG_PIN    D4
#define SENSOR_L    D5
#define SENSOR_R    D6
#define ECHO_PIN    D7
#define LED_PIN     D8
#define BATTERY_PIN A0

WiFiClient espClient;
PubSubClient client(espClient);

// ============================================================
// 2. SYSTEM VARIABLES & STATE MACHINE (CALIBRATED DEFAULTS)
// ============================================================
int globalSpeed    = 140;  // Default PWM speed limit
float motorBalance = 0.8;  // Left/Right motor trim ratio
int manualTurnTime = 450;  // Manual discrete turn duration (ms)

unsigned long lastMsg = 0;
int safetyDistance    = 999;

enum OperationMode { IDLE, WAITING, STROBE, FOLLOWING };
OperationMode currentState = IDLE;
unsigned long stateStartTime = 0;
int strobeSteps = 0;

// --- Mission Variables (FSLR & FREE) ---
String currentMission = "";
int currentStep = 0;

// --- Status LED Variables (3W Star LED via BD140 stage) ---
int ledBrightness    = 0;
int ledDirection     = 15;
unsigned long lastLedMillis = 0;
int ledMaxBrightness = 200;
bool ledPaused       = false;
unsigned long pauseStartTime = 0;
const int PAUSE_TIME = 1000;

unsigned long lastFollowerLedMillis = 0;
int followerBlinkCount = 0;
bool followerLedPaused = false;
bool followerLedState  = false;

// --- PID Controller Variables ---
float Kp         = 1.8;
float Ki         = 0.0;
float Kd         = 0.5;
float error      = 0;
float lastError  = 0;
float integral   = 0;
float derivative = 0;

// --- Requested Motor PWM ---
int req_L = 0;
int req_R = 0;

// ============================================================
// 3. MOTOR CONTROL & ULTRASONIC SAFETY LAYER
// ============================================================
void applyMotors() {
  int out_L = req_L;
  int out_R = req_R;

  if (motorBalance < 1.0) out_L = (int)(out_L * motorBalance);
  else if (motorBalance > 1.0) out_R = (int)(out_R * (2.0 - motorBalance));

  // Collision prevention: block forward motion when obstacle < 15 cm
  if (currentState == IDLE && safetyDistance > 0 && safetyDistance < 15) {
    if (out_L > 0) out_L = 0;
    if (out_R > 0) out_R = 0;
  }

  if (out_L >= 0) { analogWrite(MOTOR_L1, out_L); analogWrite(MOTOR_L2, 0); }
  else { analogWrite(MOTOR_L1, 0); analogWrite(MOTOR_L2, abs(out_L)); }

  if (out_R >= 0) { analogWrite(MOTOR_R1, 0); analogWrite(MOTOR_R2, out_R); }
  else { analogWrite(MOTOR_R1, abs(out_R)); analogWrite(MOTOR_R2, 0); }
}

void requestMotors(int L, int R) {
  req_L = L;
  req_R = R;
  applyMotors();
}

void moveAGV(String direction) {
  if (direction == "stop") { requestMotors(0, 0); }
  else if (direction == "forward") { requestMotors(globalSpeed, globalSpeed); }
  else if (direction == "backward") { requestMotors(-globalSpeed, -globalSpeed); }
  else if (direction == "left") {
    requestMotors(-globalSpeed, globalSpeed);
    delay(manualTurnTime);
    requestMotors(0, 0);
  }
  else if (direction == "right") {
    requestMotors(globalSpeed, -globalSpeed);
    delay(manualTurnTime);
    requestMotors(0, 0);
  }
}

// ============================================================
// 4. MISSION ROUTING (FSLR) & PID LINE FOLLOWER
// ============================================================
void executeManeuver(char command) {
  if (command == 'F') {
    requestMotors(globalSpeed, globalSpeed);
    delay(200);
  }
  else if (command == 'S') {
    requestMotors(0, 0);
    currentMission = "";
    currentState = IDLE;
  }
  else if (command == 'R') {
    requestMotors(globalSpeed, -globalSpeed);
    delay(350);
    while (digitalRead(SENSOR_L) == 1 && digitalRead(SENSOR_R) == 1) {
      client.loop();
      delay(5);
    }
    requestMotors(0, 0);
  }
  else if (command == 'L') {
    requestMotors(-globalSpeed, globalSpeed);
    delay(350);
    while (digitalRead(SENSOR_L) == 1 && digitalRead(SENSOR_R) == 1) {
      client.loop();
      delay(5);
    }
    requestMotors(0, 0);
  }
}

void executeLineFollower() {
  if (safetyDistance > 0 && safetyDistance < 15) {
    requestMotors(0, 0);
    return;
  }

  int L = digitalRead(SENSOR_L);
  int R = digitalRead(SENSOR_R);

  // Intersection behavior (both sensors detect dark line)
  if (L == 0 && R == 0) {
    if (currentMission == "FREE") {
      // Free line follower mode: ignore intersection missions and recover line
      if (lastError > 0) error = 1.5;
      else if (lastError < 0) error = -1.5;
    } else {
      // Autonomous mission mode: execute next F/S/L/R maneuver
      requestMotors(0, 0);
      if (currentStep < (int)currentMission.length()) {
        executeManeuver(currentMission[currentStep]);
        currentStep++;
      } else {
        currentState = IDLE;  // Mission completed
      }
      return;
    }
  }
  else if (L == 1 && R == 1) error = 0;
  else if (L == 0 && R == 1) error = -1;
  else if (L == 1 && R == 0) error = 1;

  integral += error;
  integral = constrain(integral, -50, 50);
  derivative = error - lastError;

  float adjustment = (Kp * error) + (Ki * integral) + (Kd * derivative);

  if (L != 0 || R != 0) {
    lastError = error;
  }

  int turnPower = (int)(adjustment * 100);
  int speedL = constrain(globalSpeed - turnPower, -1023, 1023);
  int speedR = constrain(globalSpeed + turnPower, -1023, 1023);

  requestMotors(speedL, speedR);
}

// ============================================================
// 5. EMBEDDED VISUAL HMI (STATUS LED ANIMATIONS)
// ============================================================
void updateBreathingLed(unsigned long now) {
  if (ledPaused) {
    if (now - pauseStartTime > PAUSE_TIME) {
      ledPaused = false;
      ledDirection = abs(ledDirection);
    }
  } else {
    if (now - lastLedMillis > 30) {
      lastLedMillis = now;
      ledBrightness += ledDirection;
      if (ledBrightness >= ledMaxBrightness) {
        ledBrightness = ledMaxBrightness;
        ledDirection = -abs(ledDirection);
      } else if (ledBrightness <= 0) {
        ledBrightness = 0;
        if (ledMaxBrightness > 0) {
          ledPaused = true;
          pauseStartTime = now;
        } else {
          ledDirection = abs(ledDirection);
        }
      }
      analogWrite(LED_PIN, ledBrightness);
    }
  }
}

void updateFollowerLed(unsigned long now) {
  if (followerLedPaused) {
    if (now - lastFollowerLedMillis > 2000) {
      followerLedPaused = false;
      followerBlinkCount = 0;
      lastFollowerLedMillis = now;
    }
  } else {
    if (now - lastFollowerLedMillis > 100) {
      lastFollowerLedMillis = now;
      followerLedState = !followerLedState;
      if (followerLedState) {
        analogWrite(LED_PIN, ledMaxBrightness);
      } else {
        analogWrite(LED_PIN, 0);
        followerBlinkCount++;
        if (followerBlinkCount >= 3) {
          followerLedPaused = true;
        }
      }
    }
  }
}

// ============================================================
// 6. MQTT CALLBACK HANDLER
// ============================================================
void callback(char* topic, byte* payload, unsigned int length) {
  String message = "";
  for (unsigned int i = 0; i < length; i++) { message += (char)payload[i]; }
  String strTopic = String(topic);
  message.replace(",", ".");
  float floatVal = message.toFloat();
  int intVal = message.toInt();

  if (strTopic == "agv/pid/kp") { Kp = floatVal; client.publish("agv/debug/node", String("KP Updated: " + String(Kp)).c_str()); }
  else if (strTopic == "agv/pid/ki") { Ki = floatVal; client.publish("agv/debug/node", String("KI Updated: " + String(Ki)).c_str()); }
  else if (strTopic == "agv/pid/kd") { Kd = floatVal; client.publish("agv/debug/node", String("KD Updated: " + String(Kd)).c_str()); }
  else if (strTopic == "agv/pid/balance") { motorBalance = floatVal; client.publish("agv/debug/node", String("Trim Updated: " + String(motorBalance)).c_str()); }
  else if (strTopic == "agv/control/speed") {
    globalSpeed = constrain(intVal, 0, 1023);
  }

  // MODE 1: Free Line Follower vs. Manual/OpenCV
  else if (strTopic == "agv/control/mode") {
    if (message == "line") {
      currentMission = "FREE";
      currentState = WAITING;
      stateStartTime = millis();
      moveAGV("stop");
      client.publish("agv/debug/node", "Mode: Free Follower");
    } else {
      currentState = IDLE;
      currentMission = "";
      moveAGV("stop");
      client.publish("agv/debug/node", "Mode: Manual");
    }
  }

  // MODE 2: Autonomous Mission (FSLR String)
  else if (strTopic == "agv/control/mission") {
    currentMission = message;
    currentStep = 0;
    currentState = WAITING;
    stateStartTime = millis();
    moveAGV("stop");
    client.publish("agv/debug/node", String("Mission Started: " + currentMission).c_str());
  }

  // MODE 3: Manual, OpenCV & Gamepad Wheel Control
  if (currentState == IDLE) {
    if (strTopic == "agv/control/move") moveAGV(message);
    if (strTopic == "agv/wheels/left") requestMotors(intVal, req_R);
    if (strTopic == "agv/wheels/right") requestMotors(req_L, intVal);
  }

  if (strTopic == "agv/control/led") ledMaxBrightness = constrain(intVal, 0, 1023);
}

// ============================================================
// 7. SETUP & MQTT RECONNECT
// ============================================================
void setup() {
  pinMode(MOTOR_R1, OUTPUT); pinMode(MOTOR_R2, OUTPUT);
  pinMode(MOTOR_L1, OUTPUT); pinMode(MOTOR_L2, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  pinMode(SENSOR_L, INPUT_PULLUP); pinMode(SENSOR_R, INPUT_PULLUP);
  pinMode(BATTERY_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(100);
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
  }

  ArduinoOTA.begin();
  client.setServer(mqtt_server, 1883);
  client.setCallback(callback);
}

void reconnect() {
  while (!client.connected()) {
    if (client.connect("AGV_Robot_LARA")) {
      client.subscribe("agv/control/move");
      client.subscribe("agv/control/mode");
      client.subscribe("agv/control/led");
      client.subscribe("agv/control/speed");
      client.subscribe("agv/control/mission");
      client.subscribe("agv/wheels/left");
      client.subscribe("agv/wheels/right");
      client.subscribe("agv/pid/kp");
      client.subscribe("agv/pid/ki");
      client.subscribe("agv/pid/kd");
      client.subscribe("agv/pid/balance");
    } else {
      delay(2000);
    }
  }
}

// ============================================================
// 8. MAIN LOOP & 200 MS TELEMETRY
// ============================================================
void loop() {
  ArduinoOTA.handle();
  if (!client.connected()) reconnect();
  client.loop();
  unsigned long now = millis();

  switch (currentState) {
    case WAITING:
      updateBreathingLed(now);
      if (now - stateStartTime > 5000) {
        currentState = STROBE;
        stateStartTime = now;
        strobeSteps = 0;
      }
      break;

    case STROBE:
      if (now - stateStartTime > 100) {
        stateStartTime = now;
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
        strobeSteps++;
        if (strobeSteps >= 6) {
          currentState = FOLLOWING;
          analogWrite(LED_PIN, 0);
          lastFollowerLedMillis = now;
        }
      }
      break;

    case FOLLOWING:
      executeLineFollower();
      updateFollowerLed(now);
      break;

    case IDLE:
      updateBreathingLed(now);
      break;
  }

  if (now - lastMsg > 200) {
    lastMsg = now;
    digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    long duration = pulseIn(ECHO_PIN, HIGH, 20000);
    safetyDistance = (duration == 0) ? 999 : (int)(duration * 0.034 / 2);

    if (currentState == IDLE) applyMotors();

    int raw_bat = analogRead(BATTERY_PIN);
    float voltage = (raw_bat / 1023.0) * 3.3 * 2.52;

    client.publish("agv/sensor/ultrasonic", String(safetyDistance).c_str());
    client.publish("agv/sensor/ir_left", String(digitalRead(SENSOR_L)).c_str());
    client.publish("agv/sensor/ir_right", String(digitalRead(SENSOR_R)).c_str());
    client.publish("agv/status/battery", String(voltage).c_str());
  }
}
