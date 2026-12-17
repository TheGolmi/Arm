// =============================================================================
// Arduino.h - a PC stand-in for the Arduino core, used ONLY by the simulator.
//
// The simulator compiles the real firmware (firmware/arm_firmware/*.ino and
// *.cpp, unchanged) with the PC's C++ compiler. Those files #include
// <Arduino.h> and <Servo.h>; on the PC, these shim headers are found first
// and provide just enough of the Arduino API for the sketch to run:
//
//   millis()/micros()  -> a VIRTUAL clock the simulator advances. Firmware
//                         time is simulation time, so the firmware's 20 ms
//                         motion steps and 500 ms watchdog line up exactly
//                         with the physics.
//   Serial             -> two byte buffers the simulator fills and drains
//                         (see sim_bridge.cpp for the UART model).
//
// What this does NOT emulate (so the AVR build is still worth checking):
//   * type sizes: on an Uno, int is 16 bits, long is 32 bits and double is
//     the same as float. Here int is 32 bits and long is 64 bits, so an
//     integer overflow that would bite on the Uno can hide on the PC.
//   * speed and memory: the Uno runs ~1000x slower and has 2 KB of RAM.
//   * interrupts: nothing here runs "behind the sketch's back".
// =============================================================================
#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <type_traits>

typedef uint8_t byte;
typedef bool boolean;

unsigned long millis();
unsigned long micros();

// The real core defines min/max as macros; templates behave the same for the
// sketch's uses without the macro double-evaluation pitfalls. They must
// return BY VALUE (std::common_type), not a reference to a parameter that
// no longer exists once the function returns.
template <typename A, typename B>
inline typename std::common_type<A, B>::type min(A a, B b) { return a < b ? a : b; }
template <typename A, typename B>
inline typename std::common_type<A, B>::type max(A a, B b) { return a > b ? a : b; }
template <typename T>
inline T constrain(T x, T lo, T hi) { return x < lo ? lo : (x > hi ? hi : x); }

// ---- Print / Stream: the same small class hierarchy as the real core --------
class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t c) = 0;
  size_t write(const char* text) {
    size_t n = 0;
    while (*text) n += write((uint8_t)*text++);
    return n;
  }
  size_t print(const char* text) { return write(text); }
  size_t println(const char* text) { return write(text) + write((uint8_t)'\n'); }
};

class Stream : public Print {
 public:
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() = 0;
};

// ---- Serial ----------------------------------------------------------------
// Sizes match the Uno's HardwareSerial: a 64-byte receive buffer. If the Pi
// sends faster than loop() reads, bytes are DROPPED, exactly as on the real
// board (the simulator counts these as "RX overflows").
const int SERIAL_RX_BUFFER_SIZE = 64;

class HardwareSerial : public Stream {
 public:
  void begin(unsigned long baud) { baud_ = baud; }
  unsigned long baud() const { return baud_; }
  int available() override;
  int read() override;
  int peek() override;
  using Print::write;
  size_t write(uint8_t c) override;
  void flush() {}
  explicit operator bool() const { return true; }

 private:
  unsigned long baud_ = 0;
};

extern HardwareSerial Serial;
