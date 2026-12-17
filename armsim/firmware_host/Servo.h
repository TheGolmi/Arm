// =============================================================================
// Servo.h - a PC stand-in for the Arduino Servo library (simulator only).
//
// Instead of generating PWM pulses on a pin, it records "pin N is currently
// sending pulses of W microseconds" (or "no pulses") in a table that the
// simulator reads every millisecond and feeds to its servo models.
//
// It deliberately copies two behaviors of the real library that matter for
// safety, so the simulator shows the same consequences as the real arm:
//   * writeMicroseconds() before attach() stores the value, and the first
//     pulses after attach() use it (that's what Joint::attach relies on).
//   * values are clamped to the [min, max] window: 544..2400 us until
//     attach(pin, min, max) sets the calibrated range.
// =============================================================================
#pragma once

#include <stdint.h>

class Servo {
 public:
  uint8_t attach(int pin);
  uint8_t attach(int pin, int minUs, int maxUs);
  void detach();
  void write(int value);             // degrees (0..180), or microseconds if >= 544
  void writeMicroseconds(int us);
  int read() const;                  // degrees
  int readMicroseconds() const { return us_; }
  bool attached() const { return pin_ >= 0; }

 private:
  void publish() const;              // copy our pulse width into the pin table

  int pin_ = -1;
  int min_ = 544;                    // the library's defaults (MIN/MAX_PULSE_WIDTH)
  int max_ = 2400;
  int us_ = 1500;                    // DEFAULT_PULSE_WIDTH
};
