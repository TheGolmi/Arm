// =============================================================================
// protocol.cpp - see protocol.h for the overview.
// =============================================================================
#include "protocol.h"

#include <stdio.h>

namespace {

// '0'-'9', 'A'-'F', 'a'-'f' -> 0..15; anything else -> 0xFF.
uint8_t hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return 0xFF;
}

}  // namespace

// ---------------------------------------------------------------------------
// LineReader
// ---------------------------------------------------------------------------

bool LineReader::poll(Stream& in) {
  while (in.available() > 0) {
    char c = (char)in.read();

    if (c == '$') {  // start of a frame; also resynchronises after garbage
      inFrame_ = true;
      length_ = 0;
      continue;
    }
    if (!inFrame_ || c == '\r') continue;  // noise between frames / Windows line endings

    if (c == '\n') {
      inFrame_ = false;
      if (finishLine()) return true;
      errors_++;
      continue;
    }

    if (length_ >= MAX_LINE_LENGTH) {  // too long to be real: drop the frame
      inFrame_ = false;
      errors_++;
      continue;
    }
    buffer_[length_++] = c;
  }
  return false;
}

bool LineReader::finishLine() {
  buffer_[length_] = '\0';

  // The line must end with "*HH".
  if (length_ < 4 || buffer_[length_ - 3] != '*') return false;
  uint8_t hi = hexValue(buffer_[length_ - 2]);
  uint8_t lo = hexValue(buffer_[length_ - 1]);
  if (hi > 15 || lo > 15) return false;

  uint8_t bodyLength = length_ - 3;
  uint8_t checksum = 0;
  for (uint8_t i = 0; i < bodyLength; i++) checksum ^= (uint8_t)buffer_[i];
  if (checksum != (uint8_t)((hi << 4) | lo)) return false;
  buffer_[bodyLength] = '\0';  // chop off "*HH"

  // Split into fields IN PLACE: each ',' becomes '\0', and fields_[] points
  // at the start of each piece. No copying, no allocation.
  fieldCount_ = 0;
  fields_[fieldCount_++] = buffer_;
  for (uint8_t i = 0; i < bodyLength && fieldCount_ < MAX_FIELDS; i++) {
    if (buffer_[i] == ',') {
      buffer_[i] = '\0';
      fields_[fieldCount_++] = &buffer_[i + 1];
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// MessageWriter
// ---------------------------------------------------------------------------

void MessageWriter::put(char c) {
  checksum_ ^= (uint8_t)c;
  out_.write(c);
}

void MessageWriter::begin(const char* type) {
  checksum_ = 0;
  out_.write('$');  // framing characters are not part of the checksum
  while (*type) put(*type++);
}

void MessageWriter::addText(const char* text) {
  put(',');
  while (*text) put(*text++);
}

void MessageWriter::addInt(long value) {
  char buf[12];
  snprintf(buf, sizeof(buf), "%ld", value);
  addText(buf);
}

void MessageWriter::addUnsigned(unsigned long value) {
  char buf[12];
  snprintf(buf, sizeof(buf), "%lu", value);
  addText(buf);
}

void MessageWriter::addDegrees(float value) {
  // AVR's printf leaves out %f support to save flash, so format by hand:
  // round to tenths, then print whole part "." tenths digit.
  long tenths = (long)(value * 10.0f + (value >= 0.0f ? 0.5f : -0.5f));
  unsigned long magnitude = (unsigned long)(tenths < 0 ? -tenths : tenths);
  char buf[24];  // generous: fits any unsigned long on any platform
  snprintf(buf, sizeof(buf), "%s%lu.%lu", tenths < 0 ? "-" : "", magnitude / 10, magnitude % 10);
  addText(buf);
}

void MessageWriter::end() {
  static const char HEX_DIGITS[] = "0123456789ABCDEF";
  out_.write('*');
  out_.write(HEX_DIGITS[checksum_ >> 4]);
  out_.write(HEX_DIGITS[checksum_ & 0x0F]);
  out_.write('\n');
}
