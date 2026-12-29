// Minimal Servo replacement for the ESP32, so no extra library is needed.
#pragma once
#include <Arduino.h>

class ArmServo {
 public:
  // channel: a different one per servo (only used by ESP32 core 2.x)
  explicit ArmServo(int channel) : channel(channel) {}

  void attach(int newPin, int minPulse = 544, int maxPulse = 2400) {
    minUs = minPulse;
    maxUs = maxPulse;
    if (pin >= 0) return;
    pin = newPin;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if (!ledcAttach(pin, FREQUENCY, RESOLUTION)) {
      Serial.print("ERROR: no PWM on GPIO ");
      Serial.println(pin);
    }
#else
    ledcSetup(channel, FREQUENCY, RESOLUTION);
    ledcAttachPin(pin, channel);
#endif
  }

  void write(int angle) {
    if (pin < 0) return;
    long us = map(constrain(angle, 0, 180), 0, 180, minUs, maxUs);
    uint32_t duty = (uint32_t)us * (1UL << RESOLUTION) / PERIOD_US;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, duty);
#else
    ledcWrite(channel, duty);
#endif
  }

  void detach() {
    if (pin < 0) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(pin);
#else
    ledcDetachPin(pin);
#endif
    // Hold the signal low: a floating wire can make a servo twitch
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    pin = -1;
  }

  bool attached() const { return pin >= 0; }

 private:
  static const int FREQUENCY = 50;
  static const int RESOLUTION = 14;
  static const uint32_t PERIOD_US = 20000;
  int channel;
  int pin = -1;
  int minUs = 544;
  int maxUs = 2400;
};
