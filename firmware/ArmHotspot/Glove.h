// Moves the arm with the hand angles from GloveHotspot.ino (MQTT).
#pragma once
#include "ArmLink.h"
#include "calibration_data.h"

// true:  only sensor A. The switch on the glove selects the two joints (mode)
// false: sensor A and B. A moves base and shoulder, B moves elbow and wrist roll
const bool ONE_MPU = true;

// ---------- RADIO PACKET (the same as in GloveHotspot.ino) ----------
const uint32_t PAIR_ID = 0x41524D31;
const uint8_t FLAG_ACTIVE = 1, FLAG_A_OK = 2, FLAG_B_OK = 4, FLAG_FLEX = 8;

struct __attribute__((packed)) HandPacket {
  uint32_t pairId;
  float aRoll, aPitch;
  float bRoll, bPitch;
  uint8_t grip;
  uint8_t flags;
  uint8_t mode;
};

class Glove {
 public:
  enum State { NO_SIGNAL, STOPPED, ACTIVE, NO_SENSOR };

  bool enabled = false;   // Switched on from the page

  void receive(const HandPacket &p, uint32_t now) {
    packet = p;
    packetTime = now;
    received = true;
  }

  State state(uint32_t now) const {
    if (!received || now - packetTime > 1000) return NO_SIGNAL;
    if (!(packet.flags & (FLAG_A_OK | FLAG_B_OK))) return NO_SENSOR;
    return packet.flags & FLAG_ACTIVE ? ACTIVE : STOPPED;
  }

  int mode() const { return packet.mode; }

  // Switched on from the page, and sensor readings arrive
  bool isLive(uint32_t now) const {
    State s = state(now);
    return enabled && (s == STOPPED || s == ACTIVE);
  }

  // Only joints that are on move. Without a signal the arm holds its position.
  void update(ArmLink &arm, uint32_t now) {
    bool a = enabled && state(now) == ACTIVE;
    bool okA = a && (packet.flags & FLAG_A_OK), okB = a && (packet.flags & FLAG_B_OK);
    // Use a minus sign to change the direction
    if (ONE_MPU) {
      int m = packet.mode;
      follow(arm, SHOULDER, okA && m == 0, packet.aPitch);
      follow(arm, ELBOW, okA && m == 0, packet.aRoll);
      follow(arm, PITCH, okA && m == 1, packet.aPitch);
      follow(arm, BASE, okA && m == 1, packet.aRoll * 1.5f);
    } else {
      follow(arm, SHOULDER, okA, packet.aPitch);
      follow(arm, BASE, okA, packet.aRoll * 1.5f);
      follow(arm, ELBOW, okB, packet.bPitch);
      follow(arm, ROLL, okB, packet.bRoll);
    }
    // The gripper follows the finger: 0 = straight = open, 100 = bent = closed
    if (a && (packet.flags & FLAG_FLEX)) {
      int goal = GRIPPER_OPEN + (GRIPPER_CLOSE - GRIPPER_OPEN) * min((int)packet.grip, 100) / 100;
      if (!arm.isOn(GRIPPER) || abs(goal - arm.angle(GRIPPER)) >= 4) arm.move(GRIPPER, goal);
    }
  }

 private:
  HandPacket packet = {};
  uint32_t packetTime = 0;
  bool received = false;
  bool following[JOINTS] = {};
  float offset[JOINTS] = {};

  // The joint starts from where it is, so it does not jump
  void follow(ArmLink &arm, int i, bool ok, float hand) {
    ok = ok && arm.isOn(i);
    if (ok && !following[i]) offset[i] = arm.angle(i) - hand;
    following[i] = ok;
    if (!ok) return;
    float goal = offset[i] + hand;
    if (fabsf(goal - arm.angle(i)) >= 1.0f) arm.move(i, lroundf(goal));
  }
};
