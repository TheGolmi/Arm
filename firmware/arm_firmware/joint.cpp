// =============================================================================
// joint.cpp - see joint.h for the overview.
// =============================================================================
#include "joint.h"

void Joint::begin(uint8_t pin, float minDeg, float maxDeg, float restDeg,
                  uint16_t pulseAt0, uint16_t pulseAt180) {
  pin_ = pin;
  minDeg_ = minDeg;
  maxDeg_ = maxDeg;
  restDeg_ = restDeg;
  pulseAt0_ = pulseAt0;
  pulseAt180_ = pulseAt180;
  current_ = start_ = target_ = restDeg;  // the first ATTACH holds the arm here
  moving_ = false;
}

void Joint::attach() {
  if (attached_) return;
  // WHY write BEFORE attach(): the Servo library starts pulsing the moment
  // attach() is called. If no position was written yet, the first pulses use
  // the library default (1500 us, about 90 degrees) and the servo snaps there.
  // Writing our position first means the very first pulse is the right one.
  //
  // (A hobby servo has no idea where it is until it gets its first pulse, and
  // then it moves there at full speed. After power-up, position() is the
  // REST pose from config.h, where the Pi's shutdown leaves the arm. If the
  // arm is somewhere else, no software can prevent that jump.)
  servo_.writeMicroseconds(degToPulse(current_));
  // Pass our calibrated pulse range, otherwise the library clamps writes to
  // its default 544..2400 us window.
  servo_.attach(pin_, min(pulseAt0_, pulseAt180_), max(pulseAt0_, pulseAt180_));
  // Write again now that the range is known (the pre-attach write was
  // clamped to the default window).
  servo_.writeMicroseconds(degToPulse(current_));
  attached_ = true;
}

void Joint::detach() {
  servo_.detach();
  attached_ = false;
  stop();
}

void Joint::moveTo(float targetDeg, unsigned long durationMs, unsigned long nowMs) {
  start_ = current_;  // retargeting mid-move starts from wherever we are now
  target_ = targetDeg;
  startMs_ = nowMs;
  durationMs_ = durationMs > 0 ? durationMs : 1;  // avoid dividing by zero
  moving_ = true;
}

void Joint::stop() {
  target_ = current_;
  moving_ = false;
}

void Joint::update(unsigned long nowMs) {
  if (!moving_) return;  // the Servo library keeps repeating the last pulse on its own

  // WHY subtract instead of comparing timestamps: millis() wraps back to 0
  // after ~49.7 days. With unsigned arithmetic, (now - start) is still the
  // correct elapsed time across the wrap; (now > start + duration) is not.
  unsigned long elapsed = nowMs - startMs_;
  if (elapsed >= durationMs_) {
    current_ = target_;
    moving_ = false;
  } else {
    float t = (float)elapsed / (float)durationMs_;
    float s = t * t * (3.0f - 2.0f * t);  // smoothstep
    current_ = start_ + (target_ - start_) * s;
  }
  if (attached_) {
    servo_.writeMicroseconds(degToPulse(current_));
  }
}

uint16_t Joint::degToPulse(float deg) const {
  // Straight line from (0 deg, pulseAt0) to (180 deg, pulseAt180). Works for
  // mirrored servos too, where pulseAt0 > pulseAt180.
  // writeMicroseconds() gives ~0.1-0.2 degree resolution, versus the 1 degree
  // steps of Servo::write(int degrees).
  float pulse = (float)pulseAt0_ + ((float)pulseAt180_ - (float)pulseAt0_) * (deg / 180.0f);
  return (uint16_t)(pulse + 0.5f);  // round to nearest
}
