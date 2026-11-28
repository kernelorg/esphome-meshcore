// Arduino Stream subset used by MeshCore (Identity::readFrom/writeTo/printTo, Utils::printHex).
// The base class is a line-buffered text sink that writes to the ESP-IDF log ("meshcore.lib");
// subclasses override read/write for byte I/O.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>

class Stream {
 public:
  virtual ~Stream() = default;

  virtual size_t write(uint8_t c);
  virtual size_t write(const uint8_t *buf, size_t len);
  virtual int read() { return -1; }
  virtual int available() { return 0; }
  size_t readBytes(uint8_t *buf, size_t len);
  size_t readBytes(char *buf, size_t len) { return readBytes((uint8_t *) buf, len); }

  size_t print(const char *s);
  size_t print(char c) { return write((uint8_t) c); }
  size_t print(int v);
  size_t print(unsigned int v);
  size_t print(long v);
  size_t print(unsigned long v);
  size_t print(double v, int digits = 2);
  size_t println() { return print('\n'); }
  size_t println(const char *s) { return print(s) + println(); }
  template<typename T> size_t println(T v) { return print(v) + println(); }
  size_t printf(const char *fmt, ...) __attribute__((format(printf, 2, 3)));
  void flush();

 protected:
  char line_[160]{};
  size_t line_len_{0};
};
