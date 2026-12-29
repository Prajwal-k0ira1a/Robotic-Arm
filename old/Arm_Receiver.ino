/*
  ARM RECEIVER  (ESP32 number 2)
  Board: "ESP32 Dev Module" (ESP32 DevKit, WROOM-32). No external library is necessary.

  Glove ESP32 --ESP-NOW--> this ESP32 --serial wire--> Arduino --> six servos

  This board receives the hand angles and sends servo commands to the Arduino.
  The Arduino must run ArmArduino.ino. That sketch needs no change.

  WIRING
    Arduino 5V        -> ESP32 VIN (5V) pin. Do NOT use the 3V3 pin.
    Arduino GND       -> ESP32 GND
    ESP32 GPIO17      -> Arduino D0 (RX)
    Servo signals     -> Arduino: base D6, shoulder D7, elbow D8,
                         wrist roll D9, wrist pitch D10, gripper D13
    Servo red wires   -> + of the EXTERNAL 5 V supply. Do NOT use the Arduino 5V pin.
    Servo brown wires -> - of the external supply.
    Arduino GND       -> - of the external supply. This wire is mandatory.

  Do not connect Arduino TX (D1) to the ESP32: it is 5 V and the ESP32 accepts 3.3 V only.
  Disconnect D0 when you upload to the Arduino or use the web page (usb-panel).
  Disconnect the Arduino 5V wire when you connect USB to this ESP32.

  SAFETY
    - The servos stay off until the glove is active for the first time. Then they go
      to the home position one at a time. Keep your hands away.
    - If the radio signal stops for 0.3 second, the arm holds its position.
    - Each servo has a speed limit and an angle limit.
    - The base is a 360 degree servo and cannot report its angle. Put it at its home
      position by hand before you supply power.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ---------- SETTINGS THAT YOU CAN CHANGE ----------
struct Joint {
  const char *name;
  const char *startCmd;  // Arduino command that switches the joint on.
  const char *moveCmd;   // Arduino command that moves the joint.
  float home;       // Start position, degrees. The same as "home" in usb-panel/calibration.json.
  float minDeg;     // Lower limit. Set it so that the arm does not touch itself.
  float maxDeg;     // Upper limit.
  float gain;       // Servo degrees for each hand degree. Use a minus sign to change direction.
  float maxSpeed;   // Degrees per second. The Arduino moves joints at 50 maximum.
  float current;
  float target;
};

enum { BASE, SHOULDER, ELBOW, WRIST_PITCH, WRIST_ROLL, GRIPPER, JOINTS };

Joint joints[JOINTS] = {
  // name         start  move  home  min  max  gain   speed
  {"base",        "STB", "BT", 105,  90, 180,  1.5f,  110, 0, 0},
  {"shoulder",    "STS", "S",  102,  30, 150,  1.0f,   45, 0, 0},
  {"elbow",       "STE", "E",  178,  30, 180,  1.0f,   45, 0, 0},
  {"wrist pitch", "STP", "WP", 175,  10, 175,  1.0f,   45, 0, 0},
  {"wrist roll",  "STR", "WR", 174,  10, 180,  1.0f,   45, 0, 0},
  {"gripper",     "",    "G",   40,  40, 150, -1.0f,  200, 0, 0},   // 150 = open, 40 = closed.
};

// Time for the base to turn 90 degrees: plusMs and minusMs in usb-panel/calibration.json.
const float BASE_PLUS_MS  = 750;
const float BASE_MINUS_MS = 750;

// true : the wrist moves automatically and keeps the gripper level.
// false: the wrist pitch servo stays at its home position.
const bool AUTO_LEVEL = true;

const float DEAD_BAND  = 1.0f;       // Degrees. A larger value decreases vibration.
const uint32_t SIGNAL_TIMEOUT = 300; // Milliseconds.

// These two values must be the same in the two sketches.
const uint8_t  RADIO_CHANNEL = 1;
const uint32_t PAIR_ID       = 0x41524D31;

const int PIN_LED        = 2;
const int PIN_ARDUINO_TX = 17;       // To Arduino D0 (RX).
const uint32_t ARDUINO_BAUD = 38400; // The same as in ArmArduino.ino.

// ---------- RADIO PACKET (the same in the two sketches) ----------
const uint8_t FLAG_ACTIVE = 1;
const uint8_t FLAG_A_OK   = 2;
const uint8_t FLAG_B_OK   = 4;

struct __attribute__((packed)) HandPacket {
  uint32_t pairId;
  float    aRoll, aPitch;
  float    bRoll, bPitch;
  uint8_t  grip;
  uint8_t  flags;
};

portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
HandPacket   newest = {};
uint32_t     newestTime = 0;
bool         gotPacket = false;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
#else
void onReceive(const uint8_t *mac, const uint8_t *data, int len) {
#endif
  HandPacket p;
  if (len != (int)sizeof(p)) return;
  memcpy(&p, data, sizeof(p));
  if (p.pairId != PAIR_ID) return;
  if (!isfinite(p.aRoll) || !isfinite(p.aPitch) || !isfinite(p.bRoll) || !isfinite(p.bPitch)) return;
  portENTER_CRITICAL(&lock);
  newest     = p;
  newestTime = millis();
  gotPacket  = true;
  portEXIT_CRITICAL(&lock);
}

// ---------- COMMANDS TO THE ARDUINO ----------
int      startedJoints = 0;          // Joints that are switched on, in the table order.
int      lastSent[JOINTS];
float    baseSent;                   // Base angle after all the BT commands sent.

void sendStart(int index) {
  Joint &j = joints[index];
  int deg = (int)lroundf(j.current);
  // The Arduino uses the angle only at the first start after its power on.
  if (index == BASE)         Serial2.printf("%s\n", j.startCmd);
  else if (index == GRIPPER) Serial2.printf("%s%d\n", j.moveCmd, deg);
  else                       Serial2.printf("%s%d\n%s%d\n", j.startCmd, deg, j.moveCmd, deg);
  lastSent[index] = deg;
}

// The base accepts only a run time, so send the difference as milliseconds.
void sendBase() {
  float diff = joints[BASE].current - baseSent;
  if (fabsf(diff) < 3.0f) return;    // Very short runs are not accurate.
  int ms = (int)lroundf(diff * (diff > 0 ? BASE_PLUS_MS : BASE_MINUS_MS) / 90.0f);
  Serial2.printf("%s%d\n", joints[BASE].moveCmd, ms);
  baseSent = joints[BASE].current;
}

// Switch the joints on one at a time. This decreases the start current.
void startNextJoint(uint32_t now) {
  static uint32_t lastStart = 0;
  if (startedJoints > 0 && now - lastStart < 400) return;
  lastStart = now;
  sendStart(startedJoints++);
}

void sendJoints(uint32_t now) {
  static uint32_t lastBase = 0, lastRepeat = 0;
  static int repeat = 0;
  for (int i = 0; i < JOINTS; i++) {
    int deg = (int)lroundf(joints[i].current);
    if (i == BASE || deg == lastSent[i]) continue;
    Serial2.printf("%s%d\n", joints[i].moveCmd, deg);
    lastSent[i] = deg;
  }
  if (now - lastBase >= 100) {
    lastBase = now;
    sendBase();
  }
  // Repeat one joint at a time. This corrects a lost byte or an Arduino reset.
  if (now - lastRepeat >= 100) {
    lastRepeat = now;
    sendStart(repeat);
    repeat = (repeat + 1) % JOINTS;
  }
}

void setTarget(int index, float deg) {
  Joint &j = joints[index];
  deg = constrain(deg, j.minDeg, j.maxDeg);
  if (fabsf(deg - j.target) >= DEAD_BAND) j.target = deg;
}

void moveJoints(float dt) {
  for (int i = 0; i < JOINTS; i++) {
    Joint &j = joints[i];
    float step = j.maxSpeed * dt;
    j.current += constrain(j.target - j.current, -step, step);
  }
}

// Angle of the joint from its center. Plus = up, because the gain sign gives the direction.
float linkAngle(int index) {
  Joint &j = joints[index];
  float d = j.current - j.home;
  return j.gain < 0 ? -d : d;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);

  Serial2.begin(ARDUINO_BAUD, SERIAL_8N1, -1, PIN_ARDUINO_TX);   // Send only.

  for (int i = 0; i < JOINTS; i++) joints[i].current = joints[i].target = joints[i].home;
  baseSent = joints[BASE].home;

  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);
  esp_wifi_set_channel(RADIO_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK || esp_now_register_recv_cb(onReceive) != ESP_OK) {
    while (true) {
      Serial.println("ERROR: ESP-NOW did not start.");
      delay(1000);
    }
  }
  Serial.println("\nArm ready. Wait for the glove signal.");
}

void loop() {
  static uint32_t lastMove = millis(), lastPrint = 0;
  uint32_t now = millis();
  if (now - lastMove < 20) return;
  float dt = min((now - lastMove) * 0.001f, 0.1f);
  lastMove = now;

  portENTER_CRITICAL(&lock);
  HandPacket p = newest;
  bool signal = gotPacket && (millis() - newestTime < SIGNAL_TIMEOUT);
  portEXIT_CRITICAL(&lock);

  bool follow = signal && (p.flags & FLAG_ACTIVE);

  if (follow) {
    if (p.flags & FLAG_A_OK) {
      setTarget(BASE,     joints[BASE].home     + joints[BASE].gain     * p.aRoll);
      setTarget(SHOULDER, joints[SHOULDER].home + joints[SHOULDER].gain * p.aPitch);
    } else {
      joints[BASE].target     = joints[BASE].current;
      joints[SHOULDER].target = joints[SHOULDER].current;
    }
    if (p.flags & FLAG_B_OK) {
      setTarget(ELBOW,      joints[ELBOW].home      + joints[ELBOW].gain      * p.bPitch);
      setTarget(WRIST_ROLL, joints[WRIST_ROLL].home + joints[WRIST_ROLL].gain * p.bRoll);
    } else {
      joints[ELBOW].target      = joints[ELBOW].current;
      joints[WRIST_ROLL].target = joints[WRIST_ROLL].current;
    }
    if (AUTO_LEVEL) {
      setTarget(WRIST_PITCH, joints[WRIST_PITCH].home
                - joints[WRIST_PITCH].gain * (linkAngle(SHOULDER) + linkAngle(ELBOW)));
    }
    Joint &g = joints[GRIPPER];
    float closeAmount = constrain((int)p.grip, 0, 100) / 100.0f;
    setTarget(GRIPPER, g.gain > 0 ? g.minDeg + closeAmount * (g.maxDeg - g.minDeg)
                                  : g.maxDeg - closeAmount * (g.maxDeg - g.minDeg));
  } else {
    for (int i = 0; i < JOINTS; i++) joints[i].target = joints[i].current;   // Hold.
  }

  if (startedJoints == JOINTS) {
    moveJoints(dt);
    sendJoints(now);
  } else if (follow) {
    startNextJoint(now);
  }
  digitalWrite(PIN_LED, follow ? HIGH : LOW);

  if (now - lastPrint >= 300) {
    lastPrint = now;
    Serial.printf("%s", !signal ? "NO SIGNAL " : follow ? "FOLLOW    " : "STOP      ");
    for (int i = 0; i < JOINTS; i++) Serial.printf(" %s %.0f", joints[i].name, joints[i].current);
    Serial.println();
  }
}
