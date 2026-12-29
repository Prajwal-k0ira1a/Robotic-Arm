/*
  GLOVE FOR THE ARM HOTSPOT  (ESP32 number 1)
  Board: "ESP32 Dev Module" (ESP32 DevKit, WROOM-32). Library: PicoMQTT.

  This board joins the Wi-Fi hotspot of ArmHotspot.ino by itself and sends the
  hand angles to the MQTT broker on it. One MPU6050 (A) is enough for the shoulder
  and the elbow.

  LED: off   = not connected to the arm
       on    = connected to the arm
       blink = the glove is on in the page and the arm receives its readings

  WIRING
    MPU6050 A and B : VCC -> 3V3   GND -> GND   SDA -> GPIO21   SCL -> GPIO22
    MPU6050 A       : AD0 -> GND   (address 0x68)
    MPU6050 B       : AD0 -> 3V3   (address 0x69)
    ON/OFF switch   : GPIO27 -> switch -> GND   (see docs/glove_wiring.png)
    Flex sensor     : 3V3 -> flex -> GPIO34 -> 47k resistor -> GND

  WHICH SENSOR MOVES WHICH JOINT  (set ONE_MPU in ArmHotspot/Glove.h)
    ONE_MPU = true: the ON/OFF switch selects the mode
      Switch open    up/down -> shoulder       left/right -> elbow
      Switch closed  up/down -> wrist pitch    left/right -> base
    ONE_MPU = false
    Sensor A : left/right -> base       up/down -> shoulder
    Sensor B : left/right -> wrist roll up/down -> elbow
    Flex     : gripper

  HOW TO USE
    1. Put the two sensors on a table. Supply power. Do not move them for 3 seconds.
    2. Put the sensors on your hands. Hold your hands flat.
    3. Switch the glove on from the page. The LED blinks.
       Push the BOOT button. The arm follows your hands.
    4. Push BOOT again to stop the arm. The arm holds its position.
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PicoMQTT.h>
#include <math.h>
#if !__has_include("wifi_config.h")
#error "Copy wifi_config.example.h to wifi_config.h and set your own password"
#endif
#include "wifi_config.h"

// ---------- SETTINGS THAT YOU CAN CHANGE ----------
const bool USE_FLEX        = false;  // Set to true after you connect the flex sensor.
const int  FLEX_OPEN_RAW   = 2600;   // Serial Monitor value when the finger is straight.
const int  FLEX_CLOSED_RAW = 1500;   // Serial Monitor value when the finger is bent.

// These values must be the same in ArmHotspot.ino.
const char     TOPIC_HAND[]    = "glove/hand";   // Glove to arm: HandPacket
const char     TOPIC_LIVE[]    = "arm/live";     // Arm to glove, twice each second
const uint32_t PAIR_ID         = 0x41524D31;

// ---------- PINS ----------
const int PIN_SDA    = 21;
const int PIN_SCL    = 22;
const int PIN_FLEX   = 34;  // Use an ADC1 pin (32 to 39). ADC2 does not operate with Wi-Fi.
const int PIN_BUTTON = 0;   // The BOOT button on the board.
const int PIN_LED    = 2;
const int PIN_SWITCH = 27;

// ---------- RADIO PACKET (the same in the two sketches) ----------
const uint8_t FLAG_ACTIVE = 1;
const uint8_t FLAG_A_OK   = 2;
const uint8_t FLAG_B_OK   = 4;
const uint8_t FLAG_FLEX   = 8;   // The flex sensor is connected.

struct __attribute__((packed)) HandPacket {
  uint32_t pairId;
  float    aRoll, aPitch;   // Degrees from the start position.
  float    bRoll, bPitch;
  uint8_t  grip;            // 0 = open, 100 = closed.
  uint8_t  flags;
  uint8_t  mode;            // 0 = switch open, 1 = switch closed.
};

const uint32_t ARM_SILENT_MS = 3000;   // Connect again after this time without a message.

WiFiClient net;
// Reconnect after 1 s, keep-alive 2 s, socket timeout 2 s.
PicoMQTT::Client mqtt(net, "192.168.4.1", 1883, "glove", nullptr, nullptr, 1000, 2000, 2000);
QueueHandle_t handQueue;               // Holds only the newest packet.
volatile bool     mqttConnected = false;
volatile bool     armLive = false;     // The arm uses the readings.
volatile uint32_t lastArmMessage = 0;

// ---------- MPU6050 ----------
float wrap180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

struct Mpu {
  uint8_t addr;
  bool    ok;
  uint8_t failures;               // Failed reads in a row.
  float   gyroOffX, gyroOffY;     // Degrees per second.
  float   roll, pitch;            // Degrees.
  float   rollZero, pitchZero;    // Start position.
  float   ax, ay, az, gx, gy;

  bool writeReg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }

  bool readRaw() {
    Wire.beginTransmission(addr);
    Wire.write((uint8_t)0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)addr, 14) != 14) return false;
    int16_t v[7];
    for (int i = 0; i < 7; i++) {
      uint8_t hi = Wire.read();
      uint8_t lo = Wire.read();
      v[i] = (int16_t)((hi << 8) | lo);
    }
    // All zeros: the sensor had a reset and is in sleep mode.
    if (v[0] == 0 && v[1] == 0 && v[2] == 0) return false;
    ax = v[0] / 16384.0f;
    ay = v[1] / 16384.0f;
    az = v[2] / 16384.0f;
    gx = v[4] / 65.5f;            // v[3] is the temperature.
    gy = v[5] / 65.5f;
    return true;
  }

  float accRoll()  { return atan2f(ay, az) * RAD_TO_DEG; }
  float accPitch() { return atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG; }

  bool begin() {
    ok = writeReg(0x6B, 0x01)     // Wake up.
      && writeReg(0x1A, 0x03)     // Low-pass filter, 44 Hz.
      && writeReg(0x1B, 0x08)     // Gyro, 500 degrees per second.
      && writeReg(0x1C, 0x00);    // Accelerometer, 2 g.
    if (!ok) return false;
    delay(20);
    ok = readRaw();
    if (ok) {
      failures = 0;
      roll  = accRoll();
      pitch = accPitch();
    }
    return ok;
  }

  void calibrateGyro() {
    float sx = 0, sy = 0;
    int n = 0;
    for (int i = 0; i < 400; i++) {
      if (readRaw()) { sx += gx; sy += gy; n++; }
      delay(4);
    }
    if (n > 200) { gyroOffX = sx / n; gyroOffY = sy / n; }
  }

  void update(float dt) {
    if (!readRaw()) {
      // One bad read is normal with long wires. Many in a row: the sensor is lost.
      if (++failures >= 10) ok = false;
      return;
    }
    failures = 0;
    // Complementary filter: the gyro is fast, the accelerometer stops the drift.
    roll  = wrap180(roll + (gx - gyroOffX) * dt);
    pitch = pitch + (gy - gyroOffY) * dt;
    roll  = wrap180(roll + 0.03f * wrap180(accRoll() - roll));
    pitch = pitch + 0.03f * (accPitch() - pitch);
  }

  void setZero()    { rollZero = roll; pitchZero = pitch; }
  float relRoll()   { return wrap180(roll - rollZero); }
  float relPitch()  { return pitch - pitchZero; }
};

Mpu mpuA = {0x68, false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
Mpu mpuB = {0x69, false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

bool active = false;
int  flexRaw = 0;
uint8_t mode = 0;

// Runs in its own task, so that a slow network does not delay the sensors.
void mqttTask(void *) {
  uint32_t lastSend = 0;
  while (true) {
    bool wifi = WiFi.status() == WL_CONNECTED;
    bool silent = mqttConnected && millis() - lastArmMessage > ARM_SILENT_MS;
    if (net.connected() && (!wifi || silent)) {
      Serial.println("MQTT: no answer from the arm");
      net.stop();
    }
    if (wifi) mqtt.loop();

    bool connected = wifi && net.connected();
    if (connected != mqttConnected) {
      mqttConnected = connected;
      Serial.println(connected ? "MQTT: connected to the arm" : "MQTT: connection lost");
    }
    if (!connected) armLive = false;

    HandPacket p;
    if (connected && millis() - lastSend >= 30 && xQueueReceive(handQueue, &p, 0) == pdTRUE) {
      lastSend = millis();
      mqtt.publish(TOPIC_HAND, (const void *)&p, sizeof(p));
    }
    delay(2);
  }
}

void startMqtt() {
  handQueue = xQueueCreate(1, sizeof(HandPacket));
  mqtt.connected_callback = [] {
    net.setNoDelay(true);
    lastArmMessage = millis();
  };
  mqtt.subscribe(TOPIC_LIVE, [](char *payload) {
    lastArmMessage = millis();
    armLive = payload[0] == '1';
  });
  xTaskCreatePinnedToCore(mqttTask, "mqtt", 8192, nullptr, 1, nullptr, 0);
}

void startRadio() {
  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t info) {
    Serial.printf("WIFI: disconnected, reason %d\n", (int)info.wifi_sta_disconnected.reason);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
}

void checkRadio() {
  static bool wasConnected = false;
  static uint32_t lastTry = millis();
  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected != wasConnected) {
    wasConnected = connected;
    lastTry = millis();
    Serial.println(connected ? "WIFI: connected to the arm" : "WIFI: connection lost");
  }
  if (!connected && millis() - lastTry > 10000) {
    lastTry = millis();
    Serial.printf("WIFI: looking for %s (status %d)\n", WIFI_NAME, (int)WiFi.status());
    WiFi.disconnect();
    WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  }
}

void toggleActive() {
  if (!active) {
    mpuA.setZero();     // The position of your hands now is the start position.
    mpuB.setZero();
  }
  active = !active;
  Serial.println(active ? "ACTIVE: the arm follows your hands." : "STOP: the arm holds its position.");
}

void readSwitch() {
  static bool     lastState = HIGH;
  static uint32_t lastChange = 0;
  bool state = digitalRead(PIN_SWITCH);
  if (state != lastState) {
    lastState  = state;
    lastChange = millis();
  }
  uint8_t now = state == LOW ? 1 : 0;
  if (now == mode || millis() - lastChange < 50) return;
  mode = now;
  Serial.println(mode ? "MODE: wrist pitch + base" : "MODE: shoulder + elbow");
}

void readButton() {
  static bool     lastState = HIGH;
  static uint32_t lastChange = 0;
  bool state = digitalRead(PIN_BUTTON);
  if (state == lastState || millis() - lastChange < 50) return;
  lastState  = state;
  lastChange = millis();
  if (state == LOW) toggleActive();
}

uint8_t readGrip() {
  if (!USE_FLEX) return 0;
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(PIN_FLEX);
  static float smooth = -1;
  float now = sum / 8.0f;
  smooth  = (smooth < 0) ? now : smooth + 0.3f * (now - smooth);
  flexRaw = (int)smooth;
  float percent = 100.0f * (smooth - FLEX_OPEN_RAW) / (float)(FLEX_CLOSED_RAW - FLEX_OPEN_RAW);
  return (uint8_t)constrain(percent, 0.0f, 100.0f);
}

void retrySensors() {
  static uint32_t last = 0;
  if ((mpuA.ok && mpuB.ok) || millis() - last < 1000) return;
  last = millis();
  bool back = false;
  if (!mpuA.ok && mpuA.begin()) back = true;
  if (!mpuB.ok && mpuB.begin()) back = true;
  if (back) {
    active = false;     // For safety, you must push BOOT again.
    Serial.println("A sensor came back. Push BOOT to start again.");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_SWITCH, INPUT_PULLUP);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);     // Slow speed is better for long wires.
  Wire.setTimeOut(20);
  delay(200);
  if (esp_reset_reason() == ESP_RST_BROWNOUT) Serial.println("\nWARNING: restarted because the supply voltage was too low");

  mpuA.begin();
  mpuB.begin();
  Serial.printf("\nMPU A (0x68): %s\n", mpuA.ok ? "OK" : "NOT FOUND");
  Serial.printf("MPU B (0x69): %s\n", mpuB.ok ? "OK" : "NOT FOUND");
  Serial.println("Do not move the sensors...");
  if (mpuA.ok) mpuA.calibrateGyro();
  if (mpuB.ok) mpuB.calibrateGyro();

  startRadio();
  startMqtt();
  Serial.println("Ready. Hold your hands flat and push BOOT.");
}

void loop() {
  static uint32_t lastRead = micros();
  static uint32_t lastSend = 0, lastPrint = 0;

  uint32_t now = micros();
  if (now - lastRead >= 10000) {          // 100 times each second.
    float dt = (now - lastRead) * 1e-6f;
    lastRead = now;
    if (dt > 0.1f) dt = 0.1f;
    if (mpuA.ok) mpuA.update(dt);
    if (mpuB.ok) mpuB.update(dt);
  }

  retrySensors();
  readButton();
  readSwitch();
  checkRadio();
  bool connected = mqttConnected;
  digitalWrite(PIN_LED, connected && (!armLive || (millis() / 400) % 2) ? HIGH : LOW);

  if (millis() - lastSend >= 30) {        // 33 times each second.
    lastSend = millis();
    HandPacket p;
    p.pairId = PAIR_ID;
    p.aRoll  = mpuA.relRoll();
    p.aPitch = mpuA.relPitch();
    p.bRoll  = mpuB.relRoll();
    p.bPitch = mpuB.relPitch();
    p.grip   = readGrip();
    p.mode   = mode;
    p.flags  = (active ? FLAG_ACTIVE : 0) | (mpuA.ok ? FLAG_A_OK : 0) | (mpuB.ok ? FLAG_B_OK : 0) | (USE_FLEX ? FLAG_FLEX : 0);
    xQueueOverwrite(handQueue, &p);

    if (millis() - lastPrint >= 200) {
      lastPrint = millis();
      Serial.printf("%s  %s  A:%s roll %6.1f pitch %6.1f   B:%s roll %6.1f pitch %6.1f   flex %4d grip %3d%%\n",
                    active ? "ACTIVE" : "STOP  ", connected ? "arm ok" : "NO ARM",
                    mpuA.ok ? "ok" : "--", p.aRoll, p.aPitch,
                    mpuB.ok ? "ok" : "--", p.bRoll, p.bPitch, flexRaw, p.grip);
    }
  }
}
