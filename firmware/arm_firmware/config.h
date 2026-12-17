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
#define FIRMWARE_VERSION "1.0.0"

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
  float       homeDeg;     // where the servo is told to be at power-up (see Joint::attach)
  uint16_t    pulseAt0;    // pulse width in microseconds that puts THIS servo at 0 degrees
  uint16_t    pulseAt180;  // ... and at 180 degrees
};

// CALIBRATION: 500/2500 us is typical for MG996R / DS3218-class servos,
// but every servo differs slightly. To calibrate a joint, temporarily
// command known pulse widths and measure the angle, then enter the values
// that give exactly 0 and 180 degrees. If a servo is mounted mirrored (moves
// the "wrong way"), swap its two pulse values instead of changing code.
const JointConfig JOINTS[NUM_JOINTS] = {
  //  name         pin   minDeg  maxDeg  homeDeg  us@0  us@180
  { "base",        3,    5.0,    175.0,  90.0,    500,  2500 },
  { "shoulder",    5,    25.0,   155.0,  90.0,    500,  2500 },
  { "elbow",       6,    15.0,   165.0,  90.0,    500,  2500 },
  { "wrist",       9,    15.0,   165.0,  90.0,    500,  2500 },
};
