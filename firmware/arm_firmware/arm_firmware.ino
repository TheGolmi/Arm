// =============================================================================
// arm_firmware.ino - the Arduino half of the robot arm.
//
// Division of labor
// -----------------
// The Raspberry Pi decides WHAT the arm should do; this firmware makes sure
// it happens smoothly and safely. The firmware:
//   * turns "go to these angles in N ms" into smooth servo motion at 50 Hz,
//   * enforces hard joint limits, even if the Pi asks for something bad,
//   * stops and holds if the Pi goes silent (watchdog),
//   * reports what it's doing 20 times a second (telemetry).
// It knows nothing about cameras, modes or behaviors.
//
// Why split the work this way? Linux on the Pi is not "real-time". A busy
// moment (a garbage collection, the SD card, a burst of Wi-Fi) can pause
// a Python program for tens of milliseconds. The Arduino runs nothing but
// this loop, so its servo timing and its safety checks never pause.
//
// The loop never blocks
// ---------------------
// There's no delay() anywhere. Each pass through loop() checks what is due
// (a new command? time for a motion step? time for telemetry?) using
// millis() timestamps, does it, and returns immediately. Every job gets
// serviced within a millisecond or so, and none can starve the others. This
// "cooperative multitasking" pattern is the most important one in embedded
// programming.
//
// Firmware state machine (much smaller than the Pi's)
//
//            ATTACH            MOVE
//   DETACHED ──────► READY ◄────────► MOVING      (MOVING -> READY when done / STOP)
//                      │                 │
//      ESTOP command   ├────► ESTOP ◄────┤         latched: needs CLEAR
//      watchdog        └────► FAULT ◄────┘         latched: needs CLEAR
//
// The Pi-side twin of this file, for testing without hardware, is
// robot_arm/hardware/sim_arduino.py. Keep the two in sync.
//
// Board: Arduino Uno / Nano (ATmega328P). Libraries: Servo (built in).
// =============================================================================

#include <Servo.h>

#include "config.h"
#include "joint.h"
#include "protocol.h"

// ---- Types -------------------------------------------------------------------

enum class FwState : uint8_t { DETACHED, READY, MOVING, ESTOP, FAULT };

enum FaultCode : uint8_t {
  FAULT_NONE = 0,
  FAULT_WATCHDOG = 1,  // no command from the Pi within WATCHDOG_TIMEOUT_MS
};

// ---- Global state --------------------------------------------------------------
// Globals are normal in Arduino sketches: there is exactly one of each thing,
// and they must outlive loop(). Everything below is only touched from
// loop() (no interrupts), so no locking is needed.

Joint joints[NUM_JOINTS];
LineReader reader;
MessageWriter msg(Serial);

FwState state = FwState::DETACHED;
uint8_t faultCode = FAULT_NONE;
unsigned long lastMoveSeq = 0;      // seq of the last MOVE we accepted (reported in telemetry)
unsigned long lastCommandMs = 0;    // when the Pi last sent us a valid command
unsigned long lastMotionMs = 0;
unsigned long lastTelemetryMs = 0;

// ---- Forward declarations (the order functions appear in below) ----------------

void handleCommand(unsigned long now);
void handleMove(unsigned long seq, unsigned long now);
void handleAttach(unsigned long seq);
void handleDetach(unsigned long seq);
void handleClear(unsigned long seq);
void checkWatchdog(unsigned long now);
void updateMotion(unsigned long now);
void stopAll();
bool anyJointMoving();
void sendTelemetry();
void sendInfo();
void sendLog(const char* text);
void ack(unsigned long seq);
void nak(unsigned long seq, const char* reason);
const char* stateCode(FwState s);

// =============================================================================
// setup() and loop()
// =============================================================================

void setup() {
  Serial.begin(SERIAL_BAUD);

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    const JointConfig& c = JOINTS[i];
    joints[i].begin(c.pin, c.minDeg, c.maxDeg, c.homeDeg, c.pulseAt0, c.pulseAt180);
  }
  // Servos stay DETACHED (no pulses, limp) until the Pi has checked that
  // we're compatible and sends ATTACH. Nothing moves until someone who
  // understands the whole system says so.

  msg.begin("BOOT");
  msg.addText(FIRMWARE_VERSION);
  msg.end();
}

void loop() {
  unsigned long now = millis();

  // 1. Commands: handle every complete line that has arrived.
  while (reader.poll(Serial)) {
    lastCommandMs = now;  // any valid message proves the Pi is alive
    handleCommand(now);
  }

  // 2. Safety: stop if the Pi has gone quiet.
  checkWatchdog(now);

  // 3. Motion: advance the interpolation at a steady 50 Hz.
  if (now - lastMotionMs >= MOTION_INTERVAL_MS) {
    lastMotionMs = now;
    updateMotion(now);
  }

  // 4. Telemetry: tell the Pi what we're doing.
  if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = now;
    sendTelemetry();
  }
}

// =============================================================================
// Command handling
// =============================================================================

void handleCommand(unsigned long now) {
  // Every command is "NAME,seq,...". Without a valid seq we can't reply, so
  // the line is ignored (the Pi will time out waiting and handle it).
  if (reader.fieldCount() < 2) return;
  const char* cmd = reader.field(0);
  char* end;
  unsigned long seq = strtoul(reader.field(1), &end, 10);
  if (end == reader.field(1) || *end != '\0') return;

  if (strcmp(cmd, "PING") == 0) {
    ack(seq);  // heartbeat; the watchdog was already fed in loop()
  } else if (strcmp(cmd, "HELLO") == 0) {
    sendInfo();
    ack(seq);
  } else if (strcmp(cmd, "MOVE") == 0) {
    handleMove(seq, now);
  } else if (strcmp(cmd, "STOP") == 0) {
    stopAll();
    if (state == FwState::MOVING) state = FwState::READY;
    ack(seq);
  } else if (strcmp(cmd, "ESTOP") == 0) {
    // Freeze and HOLD position. We deliberately don't detach: a limp arm
    // falls under gravity, which could be worse than stopping where it is.
    stopAll();
    state = FwState::ESTOP;
    ack(seq);
  } else if (strcmp(cmd, "ATTACH") == 0) {
    handleAttach(seq);
  } else if (strcmp(cmd, "DETACH") == 0) {
    handleDetach(seq);
  } else if (strcmp(cmd, "CLEAR") == 0) {
    handleClear(seq);
  } else {
    nak(seq, "UNKNOWN");
  }
}

// MOVE,seq,a0,a1,...,a(N-1),durationMs
void handleMove(unsigned long seq, unsigned long now) {
  if (reader.fieldCount() != 2 + NUM_JOINTS + 1) {
    nak(seq, "ARGS");
    return;
  }
  if (state != FwState::READY && state != FwState::MOVING) {
    nak(seq, "STATE");  // detached, e-stopped or faulted
    return;
  }

  // Validate EVERYTHING before touching ANY joint. If joint 3 is out of
  // range, joints 0-2 must not start moving: a half-executed command leaves
  // the arm in a pose nobody asked for.
  float targets[NUM_JOINTS];
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    const char* text = reader.field(2 + i);
    char* endPtr;
    targets[i] = (float)strtod(text, &endPtr);
    if (endPtr == text || *endPtr != '\0') {
      nak(seq, "ARGS");
      return;
    }
    if (!joints[i].inLimits(targets[i])) {
      nak(seq, "LIMIT");
      return;
    }
  }
  const char* durationText = reader.field(2 + NUM_JOINTS);
  char* endPtr;
  unsigned long durationMs = strtoul(durationText, &endPtr, 10);
  if (endPtr == durationText || *endPtr != '\0') {
    nak(seq, "ARGS");
    return;
  }

  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    joints[i].moveTo(targets[i], durationMs, now);
  }
  lastMoveSeq = seq;
  state = FwState::MOVING;
  ack(seq);
}

void handleAttach(unsigned long seq) {
  if (state == FwState::ESTOP || state == FwState::FAULT) {
    nak(seq, "STATE");  // CLEAR first
    return;
  }
  for (uint8_t i = 0; i < NUM_JOINTS; i++) joints[i].attach();
  if (state == FwState::DETACHED) state = FwState::READY;
  ack(seq);
}

void handleDetach(unsigned long seq) {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) joints[i].detach();
  // A latched ESTOP/FAULT stays latched even when detached.
  if (state != FwState::ESTOP && state != FwState::FAULT) state = FwState::DETACHED;
  ack(seq);
}

void handleClear(unsigned long seq) {
  if (state == FwState::ESTOP || state == FwState::FAULT) {
    faultCode = FAULT_NONE;
    state = joints[0].attached() ? FwState::READY : FwState::DETACHED;
  }
  ack(seq);
}

// =============================================================================
// Safety, motion and telemetry
// =============================================================================

void checkWatchdog(unsigned long now) {
  // Only guard while the servos are live and following the Pi. When
  // detached there's nothing to protect; in ESTOP/FAULT we're already stopped.
  if (state != FwState::READY && state != FwState::MOVING) return;

  if (now - lastCommandMs > WATCHDOG_TIMEOUT_MS) {
    stopAll();  // hold position (see ESTOP for why we don't detach)
    state = FwState::FAULT;
    faultCode = FAULT_WATCHDOG;
    sendLog("watchdog - no command from Pi - holding position");
  }
}

void updateMotion(unsigned long now) {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) joints[i].update(now);
  if (state == FwState::MOVING && !anyJointMoving()) state = FwState::READY;
}

void stopAll() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) joints[i].stop();
}

bool anyJointMoving() {
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    if (joints[i].moving()) return true;
  }
  return false;
}

// TEL,state,fault,lastMoveSeq,moving,a0,a1,...
void sendTelemetry() {
  msg.begin("TEL");
  msg.addText(stateCode(state));
  msg.addUnsigned(faultCode);
  msg.addUnsigned(lastMoveSeq);
  msg.addText(anyJointMoving() ? "1" : "0");
  for (uint8_t i = 0; i < NUM_JOINTS; i++) msg.addDegrees(joints[i].position());
  msg.end();
}

// Reply to HELLO: INFO,version,numJoints then LIM,index,min,max,home per joint.
void sendInfo() {
  msg.begin("INFO");
  msg.addText(FIRMWARE_VERSION);
  msg.addUnsigned(NUM_JOINTS);
  msg.end();
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    msg.begin("LIM");
    msg.addUnsigned(i);
    msg.addDegrees(joints[i].minDeg());
    msg.addDegrees(joints[i].maxDeg());
    msg.addDegrees(joints[i].homeDeg());
    msg.end();
  }
}

void sendLog(const char* text) {
  msg.begin("LOG");
  msg.addText(text);  // must not contain ',', '*' or '$'
  msg.end();
}

void ack(unsigned long seq) {
  msg.begin("ACK");
  msg.addUnsigned(seq);
  msg.end();
}

void nak(unsigned long seq, const char* reason) {
  msg.begin("NAK");
  msg.addUnsigned(seq);
  msg.addText(reason);
  msg.end();
}

const char* stateCode(FwState s) {
  switch (s) {
    case FwState::DETACHED: return "DET";
    case FwState::READY:    return "RDY";
    case FwState::MOVING:   return "MOV";
    case FwState::ESTOP:    return "EST";
    case FwState::FAULT:    return "FLT";
  }
  return "???";
}
