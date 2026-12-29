// Made by make_calibration.js from calibration.json. Do not edit.
#pragma once
#include "ArmLink.h"

// label, on, off, move, min, home, max
const JointConfig JOINT_CONFIG[JOINTS] = {
  {"Base", "STB", "SPB", "BT", 0, 102, 180},
  {"Shoulder", "STS", "SPS", "S", 4, 88, 148},
  {"Elbow", "STE", "SPE", "E", 0, 158, 180},
  {"Wrist pitch", "STP", "SPP", "WP", 5, 35, 175},
  {"Wrist roll", "STR", "SPR", "WR", 0, 31, 180},
  {"Gripper", "", "", "G", 13, 150, 180},
};
const int GRIPPER_OPEN = 180;
const int GRIPPER_CLOSE = 13;
const int BASE_PLUS_MS = 750;    // Time to turn 90 degrees
const int BASE_MINUS_MS = 750;
