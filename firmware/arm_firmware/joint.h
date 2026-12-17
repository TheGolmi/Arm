// =============================================================================
// joint.h - one servo joint: calibration, limits and smooth motion.
//
// A Joint doesn't know about serial, the Pi, or other joints. It knows how to
// get from where it is to where it's told to go, smoothly, over a given time.
// Keeping it this focused makes it easy to reason about, and easy to swap for
// a different kind of actuator later.
//
// Motion profile: smoothstep, s(t) = 3t^2 - 2t^3 for t in [0, 1].
//   * Velocity is zero at both ends, so the servo eases in and out instead of
//     jerking. That's gentler on gears and on whatever the arm is carrying.
//   * Peak velocity (at t = 0.5) is 1.5x the average. The Pi's motion
//     planner accounts for that when it picks durations.
//
// Known limitation (good exercise!): a new target mid-move restarts the
// curve from zero velocity. For frequent retargeting (visual tracking) a
// velocity-continuous profile, e.g. a trapezoidal or jerk-limited one,
// would be smoother.
// =============================================================================
#pragma once

#include <Arduino.h>
#include <Servo.h>

class Joint {
 public:
  // Store calibration and limits. Does NOT start sending pulses.
  // restDeg is where the arm is assumed to be until told otherwise.
  void begin(uint8_t pin, float minDeg, float maxDeg, float restDeg,
             uint16_t pulseAt0, uint16_t pulseAt180);

  void attach();  // start sending pulses (servo holds / goes to position())
  void detach();  // stop sending pulses (servo goes limp!)
  bool attached() const { return attached_; }

  bool inLimits(float deg) const { return deg >= minDeg_ && deg <= maxDeg_; }  // false for NaN too

  // Begin a smooth move from the current position to targetDeg.
  void moveTo(float targetDeg, unsigned long durationMs, unsigned long nowMs);
  // Freeze at the current (interpolated) position.
  void stop();
  // Advance the interpolation and write the servo. Call every MOTION_INTERVAL_MS.
  void update(unsigned long nowMs);

  bool  moving()   const { return moving_; }
  float position() const { return current_; }  // COMMANDED position (no sensor!)
  float minDeg()   const { return minDeg_; }
  float maxDeg()   const { return maxDeg_; }
  float restDeg()  const { return restDeg_; }

 private:
  uint16_t degToPulse(float deg) const;

  Servo servo_;
  uint8_t  pin_ = 0;
  float    minDeg_ = 0.0f, maxDeg_ = 180.0f, restDeg_ = 90.0f;
  uint16_t pulseAt0_ = 500, pulseAt180_ = 2500;

  float current_ = 90.0f;  // where we're commanding the servo to be right now
  float start_ = 90.0f;    // where the current move began
  float target_ = 90.0f;   // where the current move ends
  unsigned long startMs_ = 0;
  unsigned long durationMs_ = 1;
  bool moving_ = false;
  bool attached_ = false;
};
