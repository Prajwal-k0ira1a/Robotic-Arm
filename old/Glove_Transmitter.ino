/*
  GLOVE TRANSMITTER  (ESP32 number 1)
  Board: "ESP32 Dev Module" (ESP32 DevKit, WROOM-32). No external library is necessary.

  This board reads two MPU6050 sensors and one flex sensor.
  It sends the hand angles to the arm by ESP-NOW. A Wi-Fi router is not necessary.

  WIRING
    MPU6050 A and B : VCC -> 3V3   GND -> GND   SDA -> GPIO21   SCL -> GPIO22
    MPU6050 A       : AD0 -> GND   (address 0x68)
    MPU6050 B       : AD0 -> 3V3   (address 0x69)
    Flex sensor     : 3V3 -> flex -> GPIO34 -> 47k resistor -> GND

  WHICH SENSOR MOVES WHICH JOINT
    Sensor A : left/right -> base       up/down -> shoulder
    Sensor B : left/right -> wrist roll up/down -> elbow
    Flex     : gripper

  HOW TO USE
    1. Put the two sensors on a table. Supply power. Do not move them for 3 seconds.
    2. Put the sensors on your hands. Hold your hands flat.
    3. Push the BOOT button. The LED comes on. The arm follows your hands.
    4. Push BOOT again to stop the arm. The arm holds its position.
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

// ---------- SETTINGS THAT YOU CAN CHANGE ----------
const bool USE_FLEX        = false;  // Set to true after you connect the flex sensor.
const int  FLEX_OPEN_RAW   = 2600;   // Serial Monitor value when the finger is straight.
const int  FLEX_CLOSED_RAW = 1500;   // Serial Monitor value when the finger is bent.

// These two values must be the same in the two sketches.
const uint8_t  RADIO_CHANNEL = 1;
const uint32_t PAIR_ID       = 0x41524D31;

// ---------- PINS ----------
const int PIN_SDA    = 21;
const int PIN_SCL    = 22;
const int PIN_FLEX   = 34;  // Use an ADC1 pin (32 to 39). ADC2 does not operate with Wi-Fi.
const int PIN_BUTTON = 0;   // The BOOT button on the board.
const int PIN_LED    = 2;

// ---------- RADIO PACKET (the same in the two sketches) ----------
const uint8_t FLAG_ACTIVE = 1;
const uint8_t FLAG_A_OK   = 2;
const uint8_t FLAG_B_OK   = 4;

struct __attribute__((packed)) HandPacket {
  uint32_t pairId;
  float    aRoll, aPitch;   // Degrees from the start position.
  float    bRoll, bPitch;
  uint8_t  grip;            // 0 = open, 100 = closed.
  uint8_t  flags;
};

uint8_t BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ---------- MPU6050 ----------
float wrap180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

struct Mpu {
  uint8_t addr;
  bool    ok;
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
    if (!readRaw()) { ok = false; return; }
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

Mpu mpuA = {0x68, false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
Mpu mpuB = {0x69, false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

bool active = false;
int  flexRaw = 0;

void stopWithError(const char *text) {
  while (true) {
    Serial.println(text);
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));
    delay(300);
  }
}

void startRadio() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(RADIO_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) stopWithError("ERROR: ESP-NOW did not start.");
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST, 6);
  peer.channel = RADIO_CHANNEL;
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) stopWithError("ERROR: ESP-NOW peer was not added.");
}

void readButton() {
  static bool     lastState = HIGH;
  static uint32_t lastChange = 0;
  bool state = digitalRead(PIN_BUTTON);
  if (state == lastState || millis() - lastChange < 50) return;
  lastState  = state;
  lastChange = millis();
  if (state != LOW) return;
  if (!active) {
    mpuA.setZero();     // The position of your hands now is the start position.
    mpuB.setZero();
  }
  active = !active;
  Serial.println(active ? "ACTIVE: the arm follows your hands." : "STOP: the arm holds its position.");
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
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);     // Slow speed is better for long wires.
  Wire.setTimeOut(20);
  delay(200);

  mpuA.begin();
  mpuB.begin();
  Serial.printf("\nMPU A (0x68): %s\n", mpuA.ok ? "OK" : "NOT FOUND");
  Serial.printf("MPU B (0x69): %s\n", mpuB.ok ? "OK" : "NOT FOUND");
  Serial.println("Do not move the sensors...");
  if (mpuA.ok) mpuA.calibrateGyro();
  if (mpuB.ok) mpuB.calibrateGyro();

  startRadio();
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
  digitalWrite(PIN_LED, active ? HIGH : LOW);

  if (millis() - lastSend >= 20) {        // 50 times each second.
    lastSend = millis();
    HandPacket p;
    p.pairId = PAIR_ID;
    p.aRoll  = mpuA.relRoll();
    p.aPitch = mpuA.relPitch();
    p.bRoll  = mpuB.relRoll();
    p.bPitch = mpuB.relPitch();
    p.grip   = readGrip();
    p.flags  = (active ? FLAG_ACTIVE : 0) | (mpuA.ok ? FLAG_A_OK : 0) | (mpuB.ok ? FLAG_B_OK : 0);
    esp_now_send(BROADCAST, (const uint8_t *)&p, sizeof(p));

    if (millis() - lastPrint >= 200) {
      lastPrint = millis();
      Serial.printf("%s  A:%s roll %6.1f pitch %6.1f   B:%s roll %6.1f pitch %6.1f   flex %4d grip %3d%%\n",
                    active ? "ACTIVE" : "STOP  ",
                    mpuA.ok ? "ok" : "--", p.aRoll, p.aPitch,
                    mpuB.ok ? "ok" : "--", p.bRoll, p.bPitch, flexRaw, p.grip);
    }
  }
}
