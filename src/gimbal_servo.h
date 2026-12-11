#pragma once
#include <Arduino.h>
#include <Servo.h>

// Servo driven with fractional degrees (writeMicroseconds), using the same
// 544-2400 us range as Servo.write() so 90.0 here == write(90).
class GimbalServo {
 public:
  void begin(uint8_t pin, float startDeg) {
    servo_.attach(pin);
    write(startDeg);
  }
  void write(float deg) {
    deg = constrain(deg, 0.0f, 180.0f);
    deg_ = deg;
    servo_.writeMicroseconds((int)(544.0f + (2400.0f - 544.0f) * deg / 180.0f + 0.5f));
  }
  float read() const { return deg_; }

 private:
  Servo servo_;
  float deg_ = 90.0f;
};
