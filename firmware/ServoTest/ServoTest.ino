// Tests one servo at a time on pin D9. Used with tools/servo-test/server.js.
// Upload ArmArduino.ino again to go back to the full arm.
//
// Commands (38400 baud, one per line):
//   T<angle>        move to the angle (the first one after X is immediate)
//   R<speed>,<ms>   360 degree servo: turn at speed -30..30 for up to 2000 ms
//   X               servo off
//   ?               print the state
#include <Servo.h>

const int SERVO_PIN = 9;
const int STOP_ANGLE = 90;          // A 360 degree servo stands still here
const long MAX_RUN_MS = 2000;
const unsigned long STEP_MS = 20;   // 1 degree each step = 50 degrees per second

Servo servo;
int current = STOP_ANGLE;
int target = STOP_ANGLE;
bool running = false;               // A timed 360 degree run is active
unsigned long runStart = 0;
long runMs = 0;
unsigned long lastStep = 0;
char line[16];
byte length = 0;

void printState() {
  Serial.print(F("SERVO_TEST on="));
  Serial.print(servo.attached() ? 1 : 0);
  Serial.print(F(" angle="));
  Serial.print(current);
  Serial.print(F(" busy="));
  Serial.println(running || current != target ? 1 : 0);
}

void servoOff() {
  servo.detach();
  running = false;
  target = current;
}

void handle(const char *cmd) {
  if (cmd[0] == 'X') {
    servoOff();
  } else if (cmd[0] == 'T' && isDigit(cmd[1])) {
    if (running) servoOff();
    target = constrain(atoi(cmd + 1), 0, 180);
    if (!servo.attached()) {
      current = target;
      servo.write(current);         // Set the angle first so it doesn't pass 90
      servo.attach(SERVO_PIN);
    }
  } else if (cmd[0] == 'R') {
    const char *comma = strchr(cmd, ',');
    if (!comma) return;
    int speed = constrain(atoi(cmd + 1), -30, 30);
    runMs = constrain(atol(comma + 1), 0L, MAX_RUN_MS);
    current = target = STOP_ANGLE;
    servo.write(STOP_ANGLE + speed);
    if (!servo.attached()) servo.attach(SERVO_PIN);
    runStart = millis();
    running = true;
  }
  printState();
}

void setup() {
  Serial.begin(38400);
  printState();                     // The servo stays off until a command
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      line[length] = 0;
      if (length) handle(line);
      length = 0;
    } else if (c != '\r' && length < sizeof(line) - 1) {
      line[length++] = c;
    }
  }

  unsigned long now = millis();
  if (running) {
    long elapsed = now - runStart;
    if (elapsed >= runMs) servo.write(STOP_ANGLE);
    if (elapsed >= runMs + 100) servoOff();   // Brake first, then cut the signal
  } else if (servo.attached() && now - lastStep >= STEP_MS) {
    lastStep = now;
    if (current != target) {
      current += target > current ? 1 : -1;
      servo.write(current);
    }
  }
}
