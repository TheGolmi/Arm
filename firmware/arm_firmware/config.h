// =============================================================================
// config.h - compile-time settings for the arm firmware.
//
// Edit this file to match YOUR wiring and servos, then re-upload the sketch.
//
// Relationship to the Pi's config/arm.yaml:
//   * These limits are the firmware's HARD limits. The Pi's soft limits in
//     arm.yaml must sit inside them; the Pi checks this during the HELLO
//     handshake and refuses to run if they don't.
//   * NUM_JOINTS and the joint ORDER must match arm.yaml.
//   * The REST pose (restDeg) must match poses.park in arm.yaml, the pose
//     the Pi leaves the arm in when it shuts down. The Pi checks this too.
//   * SERIAL_BAUD must match serial.baud in arm.yaml.
//
// Why have limits in both places? Defense in depth: if a bug on the Pi (or a
// typo in arm.yaml) ever asks for an angle that would crash the arm into
// itself, the Arduino still refuses it (it replies NAK,LIMIT).
// =============================================================================
#pragma once

#include <Arduino.h>

// ---- Identity ----------------------------------------------------------------
// Semantic versioning. Bump the MAJOR number whenever you change the serial
// protocol in a way the Pi must know about; the Pi checks it on startup.
// (2.0.0: LIM's last value became the rest pose; in 1.x it was home.)
#define FIRMWARE_VERSION "2.0.0"

// ---- Serial ------------------------------------------------------------------
const unsigned long SERIAL_BAUD = 115200;

// ---- Timing (milliseconds) ---------------------------------------------------
const unsigned long MOTION_INTERVAL_MS    = 20;   // 50 Hz: hobby servos take a new pulse every 20 ms
const unsigned long TELEMETRY_INTERVAL_MS = 50;   // 20 Hz status reports to the Pi
const unsigned long WATCHDOG_TIMEOUT_MS   = 500;  // Pi silent this long -> stop and hold (FAULT)

// ---- Joints ------------------------------------------------------------------
const uint8_t NUM_JOINTS = 4;

struct JointConfig {
  const char* name;
  uint8_t     pin;         // any digital pin works with Servo.h (avoid 0/1: those are USB serial)
  float       minDeg;      // hard limits, in servo degrees
  float       maxDeg;
  float       restDeg;     // where the arm is assumed to be at power-up (see below)
  uint16_t    pulseAt0;    // pulse width in microseconds that puts THIS servo at 0 degrees
  uint16_t    pulseAt180;  // ... and at 180 degrees
};

// CALIBRATION: 500/2500 us is typical for MG996R / DS3218-class servos,
// but every servo differs slightly. To calibrate a joint, temporarily
// command known pulse widths and measure the angle, then enter the values
// that give exactly 0 and 180 degrees. If a servo is mounted mirrored (moves
// the "wrong way"), swap its two pulse values instead of changing code.
//
// REST POSE: a hobby servo can't report where it is. When ATTACH sends the
// first pulse, the servo goes to that angle AT FULL SPEED, from wherever it
// happens to be. So the first pulse must be where the arm already is.
// At power-up that's where the Pi left it: shutdown parks the arm in
// poses.park (arm.yaml) and lets the servos go limp. restDeg is that pose.
// After ATTACH the Pi moves the arm from here to home, slowly.
// (If the arm is somewhere else at power-up, e.g. after a crash or a brownout
// mid-move, it WILL jump to this pose on ATTACH. Move it here by hand first.)
const JointConfig JOINTS[NUM_JOINTS] = {
  //  name         pin   minDeg  maxDeg  restDeg  us@0  us@180
  { "base",        3,    5.0,    175.0,  90.0,    500,  2500 },
  { "shoulder",    5,    25.0,   155.0,  140.0,   500,  2500 },
  { "elbow",       6,    15.0,   165.0,  40.0,    500,  2500 },
  { "wrist",       9,    15.0,   165.0,  90.0,    500,  2500 },
};
