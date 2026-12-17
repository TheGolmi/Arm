// =============================================================================
// protocol.h - reading and writing framed serial messages.
//
// Wire format (identical to the Pi's robot_arm/hardware/protocol.py):
//
//     $BODY*HH\n        BODY = comma-separated fields, HH = XOR of BODY bytes in hex
//     $MOVE,17,90.0,45.0,120.0,90.0,800*1D
//
// Memory note: an Uno has only 2048 BYTES of RAM. So there's no String class
// here. Each String allocates on the heap, and after hours of messages the
// heap fragments until an allocation fails, usually as a mysterious crash
// or reset. Instead, one fixed buffer is reused for every line, and fields
// are parsed in place.
// =============================================================================
#pragma once

#include <Arduino.h>

// Longest line body we accept (between '$' and '\n'). The longest real
// command, "MOVE,4294967295,180.0,180.0,180.0,180.0,65535*HH", is ~50 chars.
const uint8_t MAX_LINE_LENGTH = 64;
const uint8_t MAX_FIELDS = 10;

// ---------------------------------------------------------------------------
// LineReader: collects bytes until a complete, checksum-valid line arrives.
// Non-blocking: poll() only reads bytes that are already waiting.
// ---------------------------------------------------------------------------
class LineReader {
 public:
  // Returns true when a complete valid line is ready; read it with field().
  // Call repeatedly: bytes after that line stay in the serial buffer.
  bool poll(Stream& in);

  uint8_t fieldCount() const { return fieldCount_; }
  const char* field(uint8_t i) const { return i < fieldCount_ ? fields_[i] : ""; }
  unsigned long errorCount() const { return errors_; }  // bad checksums, overlong lines

 private:
  bool finishLine();

  char buffer_[MAX_LINE_LENGTH + 1];  // +1 for the terminating '\0'
  uint8_t length_ = 0;
  bool inFrame_ = false;  // true after '$' until '\n'
  char* fields_[MAX_FIELDS];
  uint8_t fieldCount_ = 0;
  unsigned long errors_ = 0;
};

// ---------------------------------------------------------------------------
// MessageWriter: writes a framed message field by field, computing the
// checksum on the fly (so no buffer is needed).
//
//     msg.begin("ACK"); msg.addUnsigned(seq); msg.end();   ->  $ACK,17*HH\n
// ---------------------------------------------------------------------------
class MessageWriter {
 public:
  explicit MessageWriter(Print& out) : out_(out) {}

  void begin(const char* type);
  void addText(const char* text);
  void addInt(long value);
  void addUnsigned(unsigned long value);
  void addDegrees(float value);  // fixed one decimal place, e.g. 90.0
  void end();

 private:
  void put(char c);  // write one body character and update the checksum

  Print& out_;
  uint8_t checksum_ = 0;
};
