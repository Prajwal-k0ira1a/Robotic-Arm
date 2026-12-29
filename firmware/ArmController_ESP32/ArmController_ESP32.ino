// Robotic arm on an ESP32 DevKit, controlled over USB by the web GUI (usb-panel).
// Same commands as ArmArduino.ino.
#include "ArmServo.h"

/* ---------- Signal Pins ---------- */
const int BASE_PIN = 25;
const int SHOULDER_PIN = 26;
const int ELBOW_PIN = 27;
const int PITCH_PIN = 33;
const int ROLL_PIN = 32;
const int GRIPPER_PIN = 13;

const char BANNER[] = "USB Robotic Arm - HOME360";

/* ---------- Servos ---------- */
ArmServo gripperServo(0);
ArmServo wristPitch(1);   // MG90S
ArmServo wristRoll(2);
ArmServo baseServo(3);
ArmServo shoulderServo(4);
ArmServo elbowServo(5);

/* ---------- Smoothing Settings ---------- */
const int UPDATE_INTERVAL = 20;
const float SMOOTH_STEP = 1.0;
unsigned long lastUpdate = 0;

/* ---------- Wrist Pitch (MG90S) ---------- */
bool pitchEnabled = false;
bool pitchStarted = false;
float currentPitch = 90.0;
int targetPitch = 90;
const int PITCH_MIN = 5;
const int PITCH_MAX = 175;

/* ---------- Wrist Roll ---------- */
bool rollEnabled = false;
bool rollStarted = false;
float currentRoll = 90.0;
int targetRoll = 90;
const int ROLL_MIN = 0;
const int ROLL_MAX = 180;

/* ---------- Base ---------- */
// 360 degree (continuous rotation) servo: write() sets speed, not angle, so the
// base is moved by running it for a set time.
const int BASE_STOP = 90;
const int BASE_SPEED = 15;            // offset from BASE_STOP
const long BASE_MAX_MS = 10000;
const unsigned long BASE_BRAKE_MS = 100;
bool baseEnabled = false;
long baseRemaining = 0;               // ms left to run, sign is the direction
unsigned long baseLastTick = 0;
unsigned long baseBrakeStart = 0;

/* ---------- Shoulder ---------- */
bool shoulderEnabled = false;
bool shoulderStarted = false;
float currentShoulder = 90.0;
int targetShoulder = 90;
const int SHOULDER_MIN = 0;
const int SHOULDER_MAX = 180;

/* ---------- Elbow ---------- */
bool elbowEnabled = false;
bool elbowStarted = false;
float currentElbow = 90.0;
int targetElbow = 90;
const int ELBOW_MIN = 0;
const int ELBOW_MAX = 180;

/* ---------- Gripper ---------- */
float currentGripper = 90.0;
int targetGripper = 90;
const float GRIPPER_STEP = 12.0;

/* ---------- General ---------- */
const int JOINT_STEP = 10;

void setup() {
  Serial.begin(38400);
  Serial.setTimeout(10);

  // No servo is driven until a command gives it an angle, so nothing jumps to 90
  // The boot messages use another baud rate; keep them off the banner's line
  delay(100);
  Serial.println();
  Serial.println(BANNER);
}

void loop() {

  /* ---------- SERIAL COMMANDS ---------- */
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    // Opening the USB port doesn't always restart an ESP32, so the server sends
    // a blank line to ask who is there
    if (cmd.length() == 0) {
      Serial.print(BANNER);
      Serial.println(" (already running)");
    } else {
      // ST<joint><angle> starts a joint at that angle the first time after power up

      /* ---------- GRIPPER ---------- */
      if (cmd.startsWith("G"))
        targetGripper = constrain(cmd.substring(1).toInt(), 0, 180);
      else if (cmd == "M1") targetGripper = 150;
      else if (cmd == "M2") targetGripper = 40;
      else if (cmd == "M3") targetGripper = 90;
      else if (cmd == "M4") targetGripper = 0;

      if (!gripperServo.attached() && (cmd.startsWith("G") || cmd.startsWith("M"))) {
        currentGripper = targetGripper;
        gripperServo.attach(GRIPPER_PIN);
        gripperServo.write(targetGripper);
      }

      /* ---------- WRIST PITCH ---------- */
      if (cmd.startsWith("STP")) {
        startAngle(cmd, pitchStarted, currentPitch, targetPitch, PITCH_MIN, PITCH_MAX);
        wristPitch.attach(PITCH_PIN, 500, 2500);
        wristPitch.write((int)currentPitch);
        pitchEnabled = true;
      }
      else if (cmd == "SPP") {
        wristPitch.detach();
        pitchEnabled = false;
      }
      else if (cmd.startsWith("WP") && pitchEnabled)
        targetPitch = constrain(cmd.substring(2).toInt(), PITCH_MIN, PITCH_MAX);
      else if (pitchEnabled && cmd == "PL")
        targetPitch = max(PITCH_MIN, targetPitch - JOINT_STEP);
      else if (pitchEnabled && cmd == "PR")
        targetPitch = min(PITCH_MAX, targetPitch + JOINT_STEP);
      else if (pitchEnabled && cmd == "PS")
        targetPitch = 90;

      /* ---------- WRIST ROLL ---------- */
      else if (cmd.startsWith("STR")) {
        startAngle(cmd, rollStarted, currentRoll, targetRoll, ROLL_MIN, ROLL_MAX);
        wristRoll.attach(ROLL_PIN);
        wristRoll.write((int)currentRoll);
        rollEnabled = true;
      }
      else if (cmd == "SPR") {
        wristRoll.detach();
        rollEnabled = false;
      }
      else if (cmd.startsWith("WR") && rollEnabled)
        targetRoll = constrain(cmd.substring(2).toInt(), ROLL_MIN, ROLL_MAX);
      else if (rollEnabled && cmd == "RL")
        targetRoll = max(ROLL_MIN, targetRoll - 20);
      else if (rollEnabled && cmd == "RR")
        targetRoll = min(ROLL_MAX, targetRoll + 20);
      else if (rollEnabled && cmd == "RS")
        targetRoll = 90;

      /* ---------- BASE ---------- */
      else if (cmd == "STB") {
        baseEnabled = true;
      }
      else if (cmd == "SPB") {
        // Report the unfinished part so the server knows where the base is
        Serial.print("BASE STOPPED ");
        Serial.println(baseRemaining);
        baseRemaining = 0;
        baseEnabled = false;
      }
      // BT<ms>: run for this long, negative for the other direction
      else if (cmd.startsWith("BT") && baseEnabled)
        baseRemaining = constrain(baseRemaining + cmd.substring(2).toInt(), -BASE_MAX_MS, BASE_MAX_MS);

      /* ---------- SHOULDER (FIXED) ---------- */
      else if (cmd.startsWith("STS")) {
        startAngle(cmd, shoulderStarted, currentShoulder, targetShoulder, SHOULDER_MIN, SHOULDER_MAX);
        shoulderServo.attach(SHOULDER_PIN, 500, 2500);
        shoulderServo.write((int)currentShoulder);
        shoulderEnabled = true;
      }
      else if (cmd == "SPS") {
        shoulderServo.detach();
        shoulderEnabled = false;
      }
      else if (cmd.startsWith("S") && cmd.length() > 1 && isDigit(cmd.charAt(1)) && shoulderEnabled)
        targetShoulder = constrain(cmd.substring(1).toInt(), SHOULDER_MIN, SHOULDER_MAX);
      else if (shoulderEnabled && cmd == "SU")
        targetShoulder = min(SHOULDER_MAX, targetShoulder + JOINT_STEP);
      else if (shoulderEnabled && cmd == "SD")
        targetShoulder = max(SHOULDER_MIN, targetShoulder - JOINT_STEP);

      /* ---------- ELBOW ---------- */
      else if (cmd.startsWith("STE")) {
        startAngle(cmd, elbowStarted, currentElbow, targetElbow, ELBOW_MIN, ELBOW_MAX);
        elbowServo.attach(ELBOW_PIN);
        elbowServo.write((int)currentElbow);
        elbowEnabled = true;
      }
      else if (cmd == "SPE") {
        elbowServo.detach();
        elbowEnabled = false;
      }
      else if (cmd.startsWith("E") && cmd.length() > 1 && isDigit(cmd.charAt(1)) && elbowEnabled)
        targetElbow = constrain(cmd.substring(1).toInt(), ELBOW_MIN, ELBOW_MAX);
      else if (elbowEnabled && cmd == "EU")
        targetElbow = min(ELBOW_MAX, targetElbow + JOINT_STEP);
      else if (elbowEnabled && cmd == "ED")
        targetElbow = max(ELBOW_MIN, targetElbow - JOINT_STEP);
    }
  }

  updateBase();

  /* ---------- SMOOTH UPDATE ---------- */
  if (millis() - lastUpdate >= UPDATE_INTERVAL) {
    lastUpdate = millis();

    // Gripper (fast)
    if (currentGripper != targetGripper) {
      if (abs(targetGripper - currentGripper) <= GRIPPER_STEP)
        currentGripper = targetGripper;
      else
        currentGripper += (targetGripper > currentGripper) ? GRIPPER_STEP : -GRIPPER_STEP;

      gripperServo.write((int)currentGripper);
    }

    updateServo(wristPitch, currentPitch, targetPitch, pitchEnabled);
    updateServo(wristRoll, currentRoll, targetRoll, rollEnabled);
    updateServo(shoulderServo, currentShoulder, targetShoulder, shoulderEnabled);
    updateServo(elbowServo, currentElbow, targetElbow, elbowEnabled);
  }
}

/* ---------- First Angle After Power Up ---------- */
void startAngle(const String &cmd, bool &started, float &current, int &target, int minAngle, int maxAngle) {
  if (started) return;
  started = true;
  if (cmd.length() > 3) {
    target = constrain(cmd.substring(3).toInt(), minAngle, maxAngle);
    current = target;
  }
}

/* ---------- Timed Base Rotation ---------- */
void updateBase() {
  unsigned long now = millis();
  long elapsed = now - baseLastTick;
  baseLastTick = now;

  if (baseRemaining != 0) {
    if (!baseServo.attached()) {
      baseServo.attach(BASE_PIN);
      baseServo.write(BASE_STOP);
      elapsed = 0;
    }
    if (baseRemaining > 0) baseRemaining = max(0L, baseRemaining - elapsed);
    else baseRemaining = min(0L, baseRemaining + elapsed);
    baseBrakeStart = now;
  }

  if (!baseServo.attached()) return;

  if (baseRemaining > 0) baseServo.write(BASE_STOP + BASE_SPEED);
  else if (baseRemaining < 0) baseServo.write(BASE_STOP - BASE_SPEED);
  else {
    baseServo.write(BASE_STOP);
    // Cut the signal after braking so the base can't creep
    if (now - baseBrakeStart >= BASE_BRAKE_MS) baseServo.detach();
  }
}

/* ---------- Smooth Servo Helper ---------- */
void updateServo(ArmServo &servo, float &current, int target, bool enabled) {
  if (!enabled) return;

  if (current != target) {
    if (abs(target - current) <= SMOOTH_STEP)
      current = target;
    else
      current += (target > current) ? SMOOTH_STEP : -SMOOTH_STEP;

    servo.write((int)current);
  }
}
