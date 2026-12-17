// =============================================================================
// sim_bridge.cpp - the glue between the real firmware and the simulator.
//
// The firmware is compiled together with this file into a shared library
// (libarmfw.so). Python loads it with ctypes and drives it through the small
// C API at the bottom of this file:
//
//     Python simulator                         this library
//     ----------------                         ------------
//     fw_set_micros(t)          ──────────►    millis()/micros() return t
//     fw_rx_push(bytes)         ──────────►    Serial.available()/read()
//     fw_setup() / fw_loop()    ──────────►    the sketch's setup()/loop()
//     fw_tx_pop()               ◄──────────    Serial.write()
//     fw_pin_pulse_us(pin)      ◄──────────    Servo::writeMicroseconds()
//
// The simulator calls fw_loop() once per simulated millisecond. That's far
// slower than a real Uno (which spins loop() tens of thousands of times per
// second), but millis() only changes once per millisecond anyway, so the
// firmware can't tell the difference.
//
// One library instance = one power-on. Static variables can't be reset, so to
// simulate a reboot the simulator loads a FRESH copy of the library, which
// starts with every global at its initial value, just like a real reset.
// =============================================================================
#include "Arduino.h"
#include "Servo.h"

#define SIM_API extern "C" __attribute__((visibility("default")))

// ---- Virtual clock -----------------------------------------------------------
static unsigned long long g_micros = 0;

unsigned long millis() { return (unsigned long)(g_micros / 1000ULL); }
unsigned long micros() { return (unsigned long)g_micros; }

// ---- Serial: receive ring buffer (64 bytes, like the Uno) + transmit queue ----
static uint8_t g_rx[SERIAL_RX_BUFFER_SIZE];
static int g_rxHead = 0;  // next byte to read
static int g_rxCount = 0;

// The Uno's transmit buffer is also 64 bytes, and Serial.write() BLOCKS (stalls
// loop()) when it's full. Here writes never block; instead the simulator
// drains this queue at the baud rate and reports how deep it got, so you can
// spot output bursts that would have stalled the real loop.
static const int TX_CAPACITY = 8192;
static uint8_t g_tx[TX_CAPACITY];
static int g_txHead = 0;
static int g_txCount = 0;
static unsigned long g_txDropped = 0;

HardwareSerial Serial;

int HardwareSerial::available() { return g_rxCount; }

int HardwareSerial::read() {
  if (g_rxCount == 0) return -1;
  uint8_t c = g_rx[g_rxHead];
  g_rxHead = (g_rxHead + 1) % SERIAL_RX_BUFFER_SIZE;
  g_rxCount--;
  return c;
}

int HardwareSerial::peek() { return g_rxCount == 0 ? -1 : g_rx[g_rxHead]; }

size_t HardwareSerial::write(uint8_t c) {
  if (g_txCount == TX_CAPACITY) {
    g_txDropped++;
    return 0;
  }
  g_tx[(g_txHead + g_txCount) % TX_CAPACITY] = c;
  g_txCount++;
  return 1;
}

// ---- Servo: a table of "what is each pin sending right now" -------------------
static const int NUM_PINS = 20;  // Uno: D0-D13 + A0-A5
static int g_pinPulseUs[NUM_PINS];  // 0 = no pulses (servo unpowered / limp)

void Servo::publish() const {
  if (pin_ >= 0 && pin_ < NUM_PINS) g_pinPulseUs[pin_] = us_;
}

uint8_t Servo::attach(int pin) { return attach(pin, 544, 2400); }

uint8_t Servo::attach(int pin, int minUs, int maxUs) {
  pin_ = pin;
  min_ = minUs;
  max_ = maxUs;
  // The real library keeps the stored pulse width, clamped by writeMicroseconds
  // at the time it was written, and starts sending it immediately.
  publish();
  return 0;
}

void Servo::detach() {
  if (pin_ >= 0 && pin_ < NUM_PINS) g_pinPulseUs[pin_] = 0;
  pin_ = -1;
}

void Servo::writeMicroseconds(int us) {
  if (us < min_) us = min_;
  if (us > max_) us = max_;
  us_ = us;
  publish();
}

void Servo::write(int value) {
  if (value < 544) {  // the library treats small values as degrees
    if (value < 0) value = 0;
    if (value > 180) value = 180;
    value = min_ + (long)(max_ - min_) * value / 180;
  }
  writeMicroseconds(value);
}

int Servo::read() const { return (int)((long)(us_ - min_) * 180 / (max_ - min_)); }

// ---- The sketch ----------------------------------------------------------------
void setup();
void loop();

// ---- C API used by armsim/firmware.py ------------------------------------------
SIM_API void fw_set_micros(unsigned long long us) { g_micros = us; }
SIM_API void fw_setup() { setup(); }
SIM_API void fw_loop() { loop(); }

// Deliver bytes into the receive buffer. Returns how many fit; the caller
// counts the rest as overflow (lost bytes), as on real hardware.
SIM_API int fw_rx_push(const uint8_t* data, int n) {
  int accepted = 0;
  while (accepted < n && g_rxCount < SERIAL_RX_BUFFER_SIZE) {
    g_rx[(g_rxHead + g_rxCount) % SERIAL_RX_BUFFER_SIZE] = data[accepted++];
    g_rxCount++;
  }
  return accepted;
}

SIM_API int fw_rx_space() { return SERIAL_RX_BUFFER_SIZE - g_rxCount; }

SIM_API int fw_tx_pending() { return g_txCount; }

SIM_API unsigned long fw_tx_dropped() { return g_txDropped; }

// Take up to `max` bytes the firmware has written to Serial.
SIM_API int fw_tx_pop(uint8_t* out, int max) {
  int n = 0;
  while (n < max && g_txCount > 0) {
    out[n++] = g_tx[g_txHead];
    g_txHead = (g_txHead + 1) % TX_CAPACITY;
    g_txCount--;
  }
  return n;
}

SIM_API int fw_num_pins() { return NUM_PINS; }

SIM_API int fw_pin_pulse_us(int pin) {
  return (pin >= 0 && pin < NUM_PINS) ? g_pinPulseUs[pin] : 0;
}
