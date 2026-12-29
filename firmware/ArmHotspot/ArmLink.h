// Drives the arm by sending ArmArduino.ino commands over a serial wire.
#pragma once
#include <Arduino.h>

enum { BASE, SHOULDER, ELBOW, PITCH, ROLL, GRIPPER, JOINTS };

const int DISABLED_JOINT = ROLL;   // This motor stays off. Use -1 to enable all of them.

struct JointConfig {
  const char *label, *on, *off, *move;
  int min, home, max;
};

class ArmLink {
 public:
  ArmLink(Print &out, const JointConfig *config, int plusMs, int minusMs)
      : out(out), config(config), plusMs(plusMs), minusMs(minusMs) {
    for (int i = 0; i < JOINTS; i++) target[i] = sent[i] = config[i].home;
    baseAngle = config[BASE].home;
  }

  bool isOn(int i) const { return on[i]; }
  int angle(int i) const { return target[i]; }
  bool isHoming() const { return homeStep >= 0; }

  void setOn(int i, bool value) {
    homeStep = -1;
    if (value) switchOn(i);
    else switchOff(i);
  }

  // The gripper has no switch: its first move turns it on
  void move(int i, int degrees) {
    homeStep = -1;
    if (i == GRIPPER) switchOn(i);
    if (on[i]) setTarget(i, degrees);
  }

  // One joint each second, to limit the current drawn
  void goHome(uint32_t now) {
    homeStep = 0;
    homeTime = now - HOME_STEP_MS;
  }

  void allOff() {
    homeStep = -1;
    for (int i = 0; i < JOINTS; i++) switchOff(i);
  }

  // The base has drifted and was moved back to its home by eye
  void baseIsAtHome() {
    baseAngle = target[BASE] = config[BASE].home;
  }

  // Call often. Only this function writes to the Arduino.
  void update(uint32_t now) {
    updateBaseClock(now);
    if (homeStep >= 0 && now - homeTime >= HOME_STEP_MS) nextHomeStep(now);

    for (int i = 0; i < JOINTS; i++) {
      if (needOn[i]) {
        needOn[i] = false;
        sendOn(i);
      }
    }
    if (now - lastSend >= 20) {
      lastSend = now;
      for (int i = 0; i < JOINTS; i++) {
        if (i != BASE && on[i] && target[i] != sent[i]) sendMove(i);
      }
    }
    if (now - lastBase >= 100) {
      lastBase = now;
      sendBase();
    }
    // Repeat, one joint at a time: corrects a lost byte or an Arduino restart
    if (now - lastRepeat >= 100) {
      lastRepeat = now;
      int i = repeat;
      repeat = (repeat + 1) % JOINTS;
      if (on[i]) {
        sendOn(i);
      } else if (offRepeats[i] > 0) {
        offRepeats[i]--;
        send(config[i].off);
      }
    }
  }

 private:
  static const uint32_t HOME_STEP_MS = 1000;
  Print &out;
  const JointConfig *config;
  int plusMs, minusMs;
  bool on[JOINTS] = {}, needOn[JOINTS] = {};
  int offRepeats[JOINTS] = {};
  int target[JOINTS], sent[JOINTS];
  float baseAngle;             // Where the base is after all the runs sent
  long baseRemaining = 0;      // Same countdown as the Arduino, in ms
  uint32_t baseTick = 0, lastSend = 0, lastBase = 0, lastRepeat = 0, homeTime = 0;
  int repeat = 0;
  int homeStep = -1;

  void send(const char *cmd) {
    out.print(cmd);
    out.print('\n');
  }

  void send(const char *cmd, int value) {
    out.print(cmd);
    out.print(value);
    out.print('\n');
  }

  void setTarget(int i, int degrees) {
    target[i] = constrain(degrees, config[i].min, config[i].max);
  }

  void switchOn(int i) {
    if (on[i] || i == DISABLED_JOINT) return;
    on[i] = needOn[i] = true;
    if (i == BASE) target[BASE] = lroundf(baseAngle);   // Don't turn when switched on
  }

  void switchOff(int i) {
    if (i == GRIPPER || !on[i]) return;   // The Arduino can't switch the gripper off
    on[i] = needOn[i] = false;
    offRepeats[i] = 2;
    send(config[i].off);
    if (i == BASE) {
      // The Arduino drops the rest of the run
      baseAngle -= baseRemaining * 90.0f / (baseRemaining > 0 ? plusMs : minusMs);
      baseRemaining = 0;
      target[BASE] = lroundf(baseAngle);
    }
  }

  // The Arduino uses the angle after "on" only the first time since its power up
  void sendOn(int i) {
    if (i == BASE) {
      send(config[i].on);
      return;
    }
    if (i != GRIPPER) send(config[i].on, target[i]);
    sendMove(i);
  }

  void sendMove(int i) {
    send(config[i].move, target[i]);
    sent[i] = target[i];
  }

  // The base is a 360 degree servo: it can only run for a time
  void sendBase() {
    float diff = target[BASE] - baseAngle;
    if (!on[BASE] || fabsf(diff) < 3) return;   // Shorter runs are lost
    long ms = lroundf(diff * (diff > 0 ? plusMs : minusMs) / 90.0f);
    send(config[BASE].move, ms);
    baseAngle = target[BASE];
    baseRemaining += ms;
  }

  void updateBaseClock(uint32_t now) {
    long elapsed = now - baseTick;
    baseTick = now;
    if (baseRemaining > 0) baseRemaining = max(0L, baseRemaining - elapsed);
    else baseRemaining = min(0L, baseRemaining + elapsed);
  }

  void nextHomeStep(uint32_t now) {
    static const int ORDER[JOINTS] = {SHOULDER, ELBOW, PITCH, ROLL, GRIPPER, BASE};
    homeTime = now;
    int i = ORDER[homeStep];
    switchOn(i);
    setTarget(i, config[i].home);
    homeStep = homeStep + 1 < JOINTS ? homeStep + 1 : -1;
  }
};
