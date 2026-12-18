/*
  ============================================================
   Robotic Arm firmware  v3.0
   Board: Arduino Uno / Nano (ATmega328P)
  ============================================================

  PROTOCOL (text lines, 38400 baud, each line ends with '\n')

   Request :  [#<id> ]<COMMAND>          id = 0..65535 (optional)
   Reply   :  [#<id> ]OK[ <data>]        exactly ONE reply per request
              [#<id> ]ERR <CODE>[ <detail>]
   Event   :  EVT <NAME> ...             sent when the state changes (no id)

   Allowed characters: A-Z a-z 0-9 space '#'. A line with any other
   character, or a line longer than 63 characters, is REJECTED
   (ERR BAD_FRAME) and nothing moves. A line without '\n' is never run.

  COMMANDS
   VER                     firmware version             -> OK VER 3.0
   POS                     state                        -> EVT POS ... then OK
   STOP                    stop sequence / test, hold position (always allowed)
   STB SPB STS SPS STE SPE STP SPP STR SPR STG SPG    motor on / off
   STA SPA                 all motors on / off
   B<a> S<a> E<a> WP<a> WR<a> G<a>     move to angle a (0-180)  -> OK B90
   BL BR SU SD EU ED PL PR PS RL RR RS   step moves
   M1 M2 M3 M4             gripper open 150 / close 40 / 90 / 0
   HOME                    all enabled motors to 90
   SPD <1-10>              speed
   SEQCLR                  clear sequence in RAM
   SEQADD b s e p r g w    add step (angle 0-180, 255 = joint not used, w = wait ms 0-60000)
   REC [w]                 add current position as a step
   SEQPLAY [n]             play n times (0 = forever, default 1)
   SEQSAVE / SEQLOAD       write / read EEPROM
   SEQLIST                 EVT STEP lines, then OK
   SEQAUTO <0|1|2>         at power-up: 0 nothing, 1 play once, 2 loop forever
   TEST [B|S|E|WP|WR|G]    motor test (all motors, or one)
   HELP

  EVENTS
   EVT READY 3.0
   EVT POS <b>,<s>,<e>,<p>,<r>,<g> EN <0/1 x6> SPD <n> MODE <IDLE|PLAYING|TESTING> SEQ <n> AUTO <n>
   EVT PLAY START <n> | EVT PLAY STEP <i> <n> | EVT PLAY LOOP <k> | EVT PLAY DONE | EVT PLAY STOPPED
   EVT TEST START <NAME> | EVT TEST DONE <NAME> | EVT TEST FINISHED | EVT TEST STOPPED
   EVT STEP <i> <b> <s> <e> <p> <r> <g> <w>
   EVT WARN <text>

  WIRING
   Base D6  Shoulder D7  Elbow D8  Wrist roll D9  Wrist pitch D10  Gripper D13
   Bluetooth module (optional): module TX -> D4, module RX -> D3 (voltage divider for HC-05)
   Servos need their OWN 5-6 V supply. Connect its GND to Arduino GND.
*/

#include <Servo.h>
#include <EEPROM.h>

/* ============================================================
   Configuration
   ============================================================ */
#define FW_VERSION "3.0"

// Set to 1 ONLY when a Bluetooth module is connected to D4/D3.
// An open D4 pin or a wrong baud rate gives random bytes.
#define USE_BLUETOOTH 0

// Phone apps that do not send '\n': set to e.g. 100 to run a Bluetooth line
// after 100 ms of silence. 0 = off (safe). USB never uses this.
#define BT_NO_NEWLINE_MS 0

const long USB_BAUD = 38400;   // must match server.js
const long BT_BAUD = 38400;    // must match the Bluetooth module (HC-05 factory default: 9600)

#if USE_BLUETOOTH
#include <SoftwareSerial.h>
SoftwareSerial BT(4, 3);       // RX, TX
#endif

/* ============================================================
   Types and data (all before the first function, for the Arduino IDE)
   ============================================================ */
enum { J_BASE, J_SHOULDER, J_ELBOW, J_PITCH, J_ROLL, J_GRIP, J_COUNT };

struct JointCfg {
  const char *name;
  const char *code;     // angle command prefix
  char key;             // letter in STx / SPx
  uint8_t pin;
  int minUs, maxUs;     // pulse range, 0 = library default
  uint8_t minA, maxA;   // safe angle range
  uint8_t home;
};

const JointCfg CFG[J_COUNT] = {
  {"BASE",     "B",  'B', 6,  0,   0,    0, 180, 90},
  {"SHOULDER", "S",  'S', 7,  500, 2500, 0, 180, 90},
  {"ELBOW",    "E",  'E', 8,  0,   0,    0, 180, 90},
  {"PITCH",    "WP", 'P', 10, 500, 2500, 5, 175, 90},
  {"ROLL",     "WR", 'R', 9,  0,   0,    0, 180, 90},
  {"GRIP",     "G",  'G', 13, 0,   0,    0, 180, 90},
};

Servo servo[J_COUNT];
bool enabled[J_COUNT];
float current[J_COUNT];
int target[J_COUNT];

const unsigned long TICK_MS = 20;
const float GRIP_SPEED = 12.0;
uint8_t speedLevel = 1;          // 1..10 degrees per tick
unsigned long lastTick = 0;

/* ---------- Sequence ---------- */
const uint8_t MAX_STEPS = 30;
const uint8_t NO_MOVE = 255;
const uint16_t MAX_WAIT_MS = 60000;

struct Step {
  uint8_t a[J_COUNT];
  uint16_t waitMs;
};

Step seq[MAX_STEPS];
uint8_t seqLen = 0;
uint8_t autoMode = 0;

// EEPROM layout
const int EE_MAGIC0 = 0, EE_MAGIC1 = 1, EE_LEN = 2, EE_AUTO = 3, EE_CRC = 4, EE_STEPS = 8;
const uint8_t MAGIC0 = 0xA7, MAGIC1 = 0x03;

/* ---------- Player ---------- */
enum Mode { IDLE, PLAYING, TESTING };
enum Phase { MOVING, WAITING };
Mode mode = IDLE;
Phase phase = MOVING;
unsigned long phaseStart = 0;
uint16_t curWait = 0;
uint8_t playIdx = 0;
uint16_t playTimes = 1;
uint16_t loopsDone = 0;
uint8_t testMask = 0;
uint8_t testJoint = 0;
uint8_t testPhase = 0;
const int8_t TEST_OFFSET[] = {0, -30, 30, 0};
const uint8_t TEST_PHASES = sizeof(TEST_OFFSET);

/* ---------- Output routing ---------- */
const uint8_t TO_USB = 1, TO_BT = 2, TO_ALL = 3;
uint8_t outMask = TO_ALL;   // where replies go (the source of the request)
uint8_t savedMask = TO_ALL;
long curId = -1;            // id of the request being handled, -1 = none
bool replied = false;       // one reply per request

/* ---------- Line input ---------- */
const uint8_t LINE_MAX = 63;
struct LineReader {
  char buf[LINE_MAX + 1];
  uint8_t len;
  bool bad;                 // bad character or too long
  unsigned long lastChar;
  uint8_t source;
};

LineReader usbIn = {{0}, 0, false, 0, TO_USB};
#if USE_BLUETOOTH
LineReader btIn = {{0}, 0, false, 0, TO_BT};
#endif

/* ============================================================
   Output
   ============================================================ */
void out(const char *s) {
  if (outMask & TO_USB) Serial.print(s);
#if USE_BLUETOOTH
  if (outMask & TO_BT) BT.print(s);
#endif
}
void out(const __FlashStringHelper *s) {
  if (outMask & TO_USB) Serial.print(s);
#if USE_BLUETOOTH
  if (outMask & TO_BT) BT.print(s);
#endif
}
void outInt(long v) {
  if (outMask & TO_USB) Serial.print(v);
#if USE_BLUETOOTH
  if (outMask & TO_BT) BT.print(v);
#endif
}
void outEnd() { out(F("\r\n")); }

// ----- replies (exactly one per request) -----
void replyHead(bool ok) {
  replied = true;
  if (curId >= 0) { out(F("#")); outInt(curId); out(F(" ")); }
  out(ok ? F("OK") : F("ERR"));
}
void ok() { replyHead(true); outEnd(); }
void ok(const __FlashStringHelper *m) { replyHead(true); out(F(" ")); out(m); outEnd(); }
void okNum(const __FlashStringHelper *m, long v) { replyHead(true); out(F(" ")); out(m); outInt(v); outEnd(); }
void okName(const __FlashStringHelper *m, const char *name) { replyHead(true); out(F(" ")); out(m); out(name); outEnd(); }
void err(const __FlashStringHelper *code) { replyHead(false); out(F(" ")); out(code); outEnd(); }
void errName(const __FlashStringHelper *code, const char *name) { replyHead(false); out(F(" ")); out(code); out(F(" ")); out(name); outEnd(); }

// ----- events (to every port) -----
void evtBegin(const __FlashStringHelper *name) {
  savedMask = outMask;
  outMask = TO_ALL;
  out(F("EVT "));
  out(name);
}
void evtEnd() {
  outEnd();
  outMask = savedMask;
}

/* ============================================================
   Joints
   ============================================================ */
int clampAngle(uint8_t j, long a) {
  return constrain(a, CFG[j].minA, CFG[j].maxA);
}

void enableJoint(uint8_t j) {
  if (enabled[j]) return;
  if (CFG[j].minUs) servo[j].attach(CFG[j].pin, CFG[j].minUs, CFG[j].maxUs);
  else servo[j].attach(CFG[j].pin);
  servo[j].write((int)current[j]);
  target[j] = (int)current[j];
  enabled[j] = true;
}

void disableJoint(uint8_t j) {
  if (!enabled[j]) return;
  servo[j].detach();
  enabled[j] = false;
  target[j] = (int)current[j];
}

bool allArrived() {
  for (uint8_t j = 0; j < J_COUNT; j++)
    if (enabled[j] && current[j] != target[j]) return false;
  return true;
}

void updateServos() {
  for (uint8_t j = 0; j < J_COUNT; j++) {
    if (!enabled[j] || current[j] == target[j]) continue;
    float step = (j == J_GRIP) ? max(GRIP_SPEED, (float)speedLevel) : (float)speedLevel;
    float diff = target[j] - current[j];
    if (abs(diff) <= step) current[j] = target[j];
    else current[j] += (diff > 0) ? step : -step;
    servo[j].write((int)current[j]);
  }
}

const __FlashStringHelper *modeName() {
  if (mode == PLAYING) return F("PLAYING");
  if (mode == TESTING) return F("TESTING");
  return F("IDLE");
}

void evtPos() {
  evtBegin(F("POS "));
  for (uint8_t j = 0; j < J_COUNT; j++) { outInt(target[j]); if (j < J_COUNT - 1) out(F(",")); }
  out(F(" EN "));
  for (uint8_t j = 0; j < J_COUNT; j++) { outInt(enabled[j] ? 1 : 0); if (j < J_COUNT - 1) out(F(",")); }
  out(F(" SPD ")); outInt(speedLevel);
  out(F(" MODE ")); out(modeName());
  out(F(" SEQ ")); outInt(seqLen);
  out(F(" AUTO ")); outInt(autoMode);
  evtEnd();
}

/* ============================================================
   EEPROM (with CRC check)
   ============================================================ */
uint8_t crc8(uint8_t crc, uint8_t data) {
  crc ^= data;
  for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : (crc << 1);
  return crc;
}

uint8_t eepromCrc() {
  uint8_t len = EEPROM.read(EE_LEN);
  if (len > MAX_STEPS) return 0xFF ^ EEPROM.read(EE_CRC);   // force mismatch
  uint8_t c = crc8(0, len);
  c = crc8(c, EEPROM.read(EE_AUTO));
  for (int i = 0; i < len * (int)sizeof(Step); i++) c = crc8(c, EEPROM.read(EE_STEPS + i));
  return c;
}

bool eepromValid() {
  return EEPROM.read(EE_MAGIC0) == MAGIC0 && EEPROM.read(EE_MAGIC1) == MAGIC1 &&
         EEPROM.read(EE_CRC) == eepromCrc();
}

void eepromWriteHeader(uint8_t len, uint8_t aut) {
  EEPROM.update(EE_MAGIC0, MAGIC0);
  EEPROM.update(EE_MAGIC1, MAGIC1);
  EEPROM.update(EE_LEN, len);
  EEPROM.update(EE_AUTO, aut);
  EEPROM.update(EE_CRC, eepromCrc());
}

void saveSeq() {
  for (uint8_t i = 0; i < seqLen; i++) EEPROM.put(EE_STEPS + i * sizeof(Step), seq[i]);
  eepromWriteHeader(seqLen, autoMode);
}

void saveAutoMode() {
  if (!eepromValid()) eepromWriteHeader(0, autoMode);   // no valid sequence yet
  else eepromWriteHeader(EEPROM.read(EE_LEN), autoMode);
}

bool loadSeq() {
  if (!eepromValid()) { seqLen = 0; autoMode = 0; return false; }
  seqLen = EEPROM.read(EE_LEN);
  autoMode = EEPROM.read(EE_AUTO);
  if (autoMode > 2) autoMode = 0;
  for (uint8_t i = 0; i < seqLen; i++) EEPROM.get(EE_STEPS + i * sizeof(Step), seq[i]);
  return true;
}

/* ============================================================
   Player (sequence and motor test)
   ============================================================ */
void loadPlayStep() {
  const Step &s = seq[playIdx];
  for (uint8_t j = 0; j < J_COUNT; j++) {
    if (s.a[j] == NO_MOVE) continue;
    enableJoint(j);
    target[j] = clampAngle(j, s.a[j]);
  }
  curWait = s.waitMs;
  phase = MOVING;
  evtBegin(F("PLAY STEP ")); outInt(playIdx + 1); out(F(" ")); outInt(seqLen); evtEnd();
  evtPos();   // the page follows the arm during the sequence
}

void startPlay(uint16_t times) {
  mode = PLAYING;
  playTimes = times;
  loopsDone = 0;
  playIdx = 0;
  evtBegin(F("PLAY START ")); outInt(times); evtEnd();
  loadPlayStep();
}

void loadTestPhase() {
  uint8_t j = testJoint;
  if (testPhase == 0) {
    evtBegin(F("TEST START ")); out(CFG[j].name); evtEnd();
    enableJoint(j);
  }
  target[j] = clampAngle(j, (int)CFG[j].home + TEST_OFFSET[testPhase]);
  curWait = 300;
  phase = MOVING;
  evtPos();
}

bool nextTestJoint() {
  for (uint8_t j = 0; j < J_COUNT; j++) {
    if (testMask & (1 << j)) {
      testMask &= ~(1 << j);
      testJoint = j;
      testPhase = 0;
      return true;
    }
  }
  return false;
}

void startTest(uint8_t mask) {
  testMask = mask;
  if (!nextTestJoint()) return;
  mode = TESTING;
  loadTestPhase();
}

void finishPlayer(const __FlashStringHelper *evt) {
  mode = IDLE;
  testMask = 0;
  evtBegin(evt); evtEnd();
  evtPos();
}

void stopPlayer() {
  if (mode == IDLE) return;
  for (uint8_t j = 0; j < J_COUNT; j++) target[j] = (int)current[j];   // hold here
  finishPlayer(mode == PLAYING ? F("PLAY STOPPED") : F("TEST STOPPED"));
}

void advancePlayer() {
  if (mode == PLAYING) {
    playIdx++;
    if (playIdx >= seqLen) {
      loopsDone++;
      if (playTimes != 0 && loopsDone >= playTimes) { finishPlayer(F("PLAY DONE")); return; }
      playIdx = 0;
      evtBegin(F("PLAY LOOP ")); outInt(loopsDone + 1); evtEnd();
    }
    loadPlayStep();
  } else if (mode == TESTING) {
    testPhase++;
    if (testPhase >= TEST_PHASES) {
      evtBegin(F("TEST DONE ")); out(CFG[testJoint].name); evtEnd();
      if (!nextTestJoint()) { finishPlayer(F("TEST FINISHED")); return; }
    }
    loadTestPhase();
  }
}

void updatePlayer() {
  if (mode == IDLE) return;
  if (phase == MOVING) {
    if (allArrived()) { phase = WAITING; phaseStart = millis(); }
  } else if (millis() - phaseStart >= curWait) {
    advancePlayer();
  }
}

/* ============================================================
   Strict parsing helpers
   ============================================================ */
// Whole string must be 1..5 digits and <= maxV.
bool parseNum(const char *s, long maxV, long &v) {
  if (!s || !*s) return false;
  uint8_t n = 0;
  long r = 0;
  for (; *s; s++, n++) {
    if (!isDigit(*s) || n >= 5) return false;
    r = r * 10 + (*s - '0');
  }
  if (r > maxV) return false;
  v = r;
  return true;
}

// If c starts with prefix, return the rest (one optional space skipped), else NULL.
const char *after(const char *c, const char *prefix) {
  size_t n = strlen(prefix);
  if (strncmp(c, prefix, n) != 0) return NULL;
  c += n;
  if (*c == ' ') c++;
  return c;
}

int jointByCode(const char *code) {
  for (uint8_t j = 0; j < J_COUNT; j++) if (!strcmp(code, CFG[j].code)) return j;
  return -1;
}

int jointByKey(char k) {
  for (uint8_t j = 0; j < J_COUNT; j++) if (CFG[j].key == k) return j;
  return -1;
}

/* ============================================================
   Command handlers
   ============================================================ */
bool rejectIfBusy() {
  if (mode == IDLE) return false;
  err(F("BUSY"));
  return true;
}

void cmdAngle(uint8_t j, long a) {
  if (!enabled[j]) { errName(F("NOT_ENABLED"), CFG[j].name); return; }
  target[j] = clampAngle(j, a);
  replyHead(true); out(F(" ")); out(CFG[j].code); outInt(target[j]); outEnd();   // OK B90 (value after limits)
}

void cmdStep(uint8_t j, int delta) {
  if (!enabled[j]) { errName(F("NOT_ENABLED"), CFG[j].name); return; }
  target[j] = clampAngle(j, target[j] + delta);
  replyHead(true); out(F(" ")); out(CFG[j].code); outInt(target[j]); outEnd();
}

void cmdSet(uint8_t j, int a) {   // step-move presets (PS, RS)
  cmdStep(j, a - target[j]);
}

void cmdGripper(int a) {
  enableJoint(J_GRIP);
  cmdAngle(J_GRIP, a);
}

bool cmdSeqAdd(char *args) {
  long v[7];
  uint8_t n = 0;
  char *save = NULL;
  for (char *tok = strtok_r(args, " ", &save); tok; tok = strtok_r(NULL, " ", &save)) {
    if (n >= 7) return false;
    long maxV = (n < 6) ? 255 : MAX_WAIT_MS;
    if (!parseNum(tok, maxV, v[n])) return false;
    if (n < 6 && v[n] > 180 && v[n] != NO_MOVE) return false;
    n++;
  }
  if (n != 7) return false;
  Step &s = seq[seqLen];
  bool any = false;
  for (uint8_t j = 0; j < J_COUNT; j++) {
    s.a[j] = (v[j] == NO_MOVE) ? NO_MOVE : clampAngle(j, v[j]);
    if (s.a[j] != NO_MOVE) any = true;
  }
  if (!any) return false;
  s.waitMs = v[6];
  seqLen++;
  return true;
}

void printHelp() {
  evtBegin(F("HELP VER POS STOP HOME SPD<1-10> STx/SPx(B S E P R G A) B S E WP WR G<0-180>")); evtEnd();
  evtBegin(F("HELP M1-M4 BL BR SU SD EU ED PL PR PS RL RR RS TEST[ B|S|E|WP|WR|G]")); evtEnd();
  evtBegin(F("HELP SEQCLR SEQADD REC SEQPLAY[ n] SEQSAVE SEQLOAD SEQLIST SEQAUTO 0|1|2")); evtEnd();
}

void dispatch(char *c) {
  const char *a;
  long v;

  /* ----- always allowed ----- */
  if (!strcmp(c, "STOP")) { stopPlayer(); ok(F("STOP")); return; }
  if (!strcmp(c, "POS"))  { evtPos(); ok(); return; }
  if (!strcmp(c, "VER"))  { ok(F("VER " FW_VERSION)); return; }
  if (!strcmp(c, "HELP")) { printHelp(); ok(); return; }
  if (!strcmp(c, "SEQLIST")) {
    for (uint8_t i = 0; i < seqLen; i++) {
      evtBegin(F("STEP ")); outInt(i + 1);
      for (uint8_t j = 0; j < J_COUNT; j++) { out(F(" ")); outInt(seq[i].a[j]); }
      out(F(" ")); outInt(seq[i].waitMs);
      evtEnd();
    }
    okNum(F("SEQLIST "), seqLen);
    return;
  }
  if ((a = after(c, "SPD")) && *a) {
    if (!parseNum(a, 10, v) || v < 1) { err(F("BAD_VALUE")); return; }
    speedLevel = v;
    okNum(F("SPD "), speedLevel);
    evtPos();
    return;
  }

  /* ----- not allowed while a sequence or test runs ----- */
  if (rejectIfBusy()) return;

  /* ----- sequence ----- */
  if (!strcmp(c, "SEQCLR")) { seqLen = 0; ok(F("SEQCLR")); return; }
  if ((a = after(c, "SEQADD"))) {
    if (seqLen >= MAX_STEPS) { err(F("SEQ_FULL")); return; }
    if (!cmdSeqAdd((char *)a)) { err(F("BAD_VALUE")); return; }
    okNum(F("SEQADD "), seqLen);
    return;
  }
  if ((a = after(c, "REC"))) {
    if (seqLen >= MAX_STEPS) { err(F("SEQ_FULL")); return; }
    long w = 500;
    if (*a && !parseNum(a, MAX_WAIT_MS, w)) { err(F("BAD_VALUE")); return; }
    bool any = false;
    Step &s = seq[seqLen];
    for (uint8_t j = 0; j < J_COUNT; j++) { s.a[j] = enabled[j] ? target[j] : NO_MOVE; any |= enabled[j]; }
    if (!any) { err(F("NO_MOTOR_ON")); return; }
    s.waitMs = w;
    seqLen++;
    okNum(F("REC "), seqLen);
    return;
  }
  if ((a = after(c, "SEQPLAY"))) {
    long n = 1;
    if (*a && !parseNum(a, 60000, n)) { err(F("BAD_VALUE")); return; }
    if (seqLen == 0) { err(F("SEQ_EMPTY")); return; }
    ok(F("SEQPLAY"));
    startPlay(n);
    return;
  }
  if (!strcmp(c, "SEQSAVE")) { saveSeq(); okNum(F("SEQSAVE "), seqLen); evtPos(); return; }
  if (!strcmp(c, "SEQLOAD")) {
    if (!loadSeq()) { err(F("EEPROM_EMPTY")); return; }
    okNum(F("SEQLOAD "), seqLen);
    evtPos();
    return;
  }
  if ((a = after(c, "SEQAUTO")) && *a) {
    if (!parseNum(a, 2, v)) { err(F("BAD_VALUE")); return; }
    autoMode = v;
    saveAutoMode();
    okNum(F("SEQAUTO "), autoMode);
    evtPos();
    return;
  }

  /* ----- motor test ----- */
  if ((a = after(c, "TEST"))) {
    if (!*a) { ok(F("TEST ALL")); startTest((1 << J_COUNT) - 1); return; }
    int j = jointByCode(a);
    if (j < 0) { err(F("BAD_VALUE")); return; }
    okName(F("TEST "), CFG[j].name);
    startTest(1 << j);
    return;
  }

  /* ----- manual control ----- */
  if (!strcmp(c, "HOME")) {
    for (uint8_t j = 0; j < J_COUNT; j++) if (enabled[j]) target[j] = CFG[j].home;
    ok(F("HOME"));
    evtPos();
    return;
  }

  if (c[0] == 'S' && (c[1] == 'T' || c[1] == 'P') && c[2] && !c[3]) {
    bool on = (c[1] == 'T');
    if (c[2] == 'A') {
      for (uint8_t j = 0; j < J_COUNT; j++) on ? enableJoint(j) : disableJoint(j);
      ok(on ? F("ALL ON") : F("ALL OFF"));
      evtPos();
      return;
    }
    int j = jointByKey(c[2]);
    if (j >= 0) {
      on ? enableJoint(j) : disableJoint(j);
      okName(on ? F("ON ") : F("OFF "), CFG[j].name);
      evtPos();
      return;
    }
  }

  // angle commands: code followed directly by digits (B90, WP120)
  for (uint8_t j = 0; j < J_COUNT; j++) {
    size_t n = strlen(CFG[j].code);
    if (!strncmp(c, CFG[j].code, n) && isDigit(c[n])) {
      if (!parseNum(c + n, 180, v)) { err(F("BAD_VALUE")); return; }
      cmdAngle(j, v);
      return;
    }
  }

  if (!strcmp(c, "M1")) { cmdGripper(150); return; }
  if (!strcmp(c, "M2")) { cmdGripper(40); return; }
  if (!strcmp(c, "M3")) { cmdGripper(90); return; }
  if (!strcmp(c, "M4")) { cmdGripper(0); return; }

  if (!strcmp(c, "BL")) { cmdStep(J_BASE, -10); return; }
  if (!strcmp(c, "BR")) { cmdStep(J_BASE, 10); return; }
  if (!strcmp(c, "SU")) { cmdStep(J_SHOULDER, 10); return; }
  if (!strcmp(c, "SD")) { cmdStep(J_SHOULDER, -10); return; }
  if (!strcmp(c, "EU")) { cmdStep(J_ELBOW, 10); return; }
  if (!strcmp(c, "ED")) { cmdStep(J_ELBOW, -10); return; }
  if (!strcmp(c, "PL")) { cmdStep(J_PITCH, -10); return; }
  if (!strcmp(c, "PR")) { cmdStep(J_PITCH, 10); return; }
  if (!strcmp(c, "PS")) { cmdSet(J_PITCH, 90); return; }
  if (!strcmp(c, "RL")) { cmdStep(J_ROLL, -20); return; }
  if (!strcmp(c, "RR")) { cmdStep(J_ROLL, 20); return; }
  if (!strcmp(c, "RS")) { cmdSet(J_ROLL, 90); return; }

  err(F("UNKNOWN"));
}

// Split off the optional "#id " prefix, run the command, make sure there is one reply.
void handleLine(char *line, uint8_t source) {
  outMask = source;
  curId = -1;
  replied = false;

  char *c = line;
  while (*c == ' ') c++;
  if (*c == '#') {
    c++;
    char *idStart = c;
    while (isDigit(*c)) c++;
    long id;
    char saved = *c;
    *c = 0;
    bool good = parseNum(idStart, 65535, id) && saved == ' ';
    *c = saved;
    if (!good) { err(F("BAD_FRAME")); outMask = TO_ALL; return; }
    curId = id;
    while (*c == ' ') c++;
  }
  // remove trailing spaces
  char *end = c + strlen(c);
  while (end > c && end[-1] == ' ') *--end = 0;

  if (!*c) err(F("EMPTY"));
  else dispatch(c);

  if (!replied) err(F("INTERNAL"));   // safety net: never leave a request without a reply
  curId = -1;
  outMask = TO_ALL;
}

/* ============================================================
   Line reader: only complete, clean lines are run
   ============================================================ */
void finishLine(LineReader &r) {
  r.buf[r.len] = 0;
  if (r.bad) {
    outMask = r.source;
    curId = -1;
    err(F("BAD_FRAME"));
    outMask = TO_ALL;
  } else if (r.len) {
    handleLine(r.buf, r.source);
  }
  r.len = 0;
  r.bad = false;
}

void poll(Stream &s, LineReader &r, unsigned long silenceMs) {
  while (s.available()) {
    char ch = s.read();
    r.lastChar = millis();
    if (ch == '\n') { finishLine(r); continue; }
    if (ch == '\r') continue;
    if (ch >= 'a' && ch <= 'z') ch -= 32;
    bool allowed = (ch >= 'A' && ch <= 'Z') || isDigit(ch) || ch == ' ' || ch == '#';
    if (!allowed || r.len >= LINE_MAX) { r.bad = true; continue; }
    r.buf[r.len++] = ch;
  }
  if (silenceMs && (r.len || r.bad) && millis() - r.lastChar > silenceMs) finishLine(r);
}

/* ============================================================
   Setup / loop
   ============================================================ */
void setup() {
  Serial.begin(USB_BAUD);
#if USE_BLUETOOTH
  BT.begin(BT_BAUD);
#endif

  for (uint8_t j = 0; j < J_COUNT; j++) {
    current[j] = CFG[j].home;
    target[j] = CFG[j].home;
    enabled[j] = false;
  }
  enableJoint(J_GRIP);   // gripper is on from the start

  bool haveSeq = loadSeq();
  evtBegin(F("READY " FW_VERSION)); evtEnd();
  if (!haveSeq && EEPROM.read(EE_MAGIC0) == MAGIC0) { evtBegin(F("WARN EEPROM DATA NOT VALID, SEQUENCE CLEARED")); evtEnd(); }
  evtPos();

  if (autoMode && seqLen) {
    delay(1000);   // let the servo power settle
    startPlay(autoMode == 2 ? 0 : 1);
  }
}

void loop() {
  poll(Serial, usbIn, 0);
#if USE_BLUETOOTH
  poll(BT, btIn, BT_NO_NEWLINE_MS);
#endif

  if (millis() - lastTick >= TICK_MS) {
    lastTick = millis();
    updateServos();
    updatePlayer();
  }
}
