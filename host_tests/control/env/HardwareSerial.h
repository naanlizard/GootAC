// The CN105 line: the test plays the AC on the other end.
#pragma once
#include <deque>
#include <functional>
#include <stdint.h>

#define SERIAL_8E1 0

struct HardwareSerial {
  std::deque<uint8_t> rx;
  std::function<void(uint8_t)> on_write;
  void begin(int, int) {}
  int available() { return (int)rx.size(); }
  int read() {
    if (rx.empty()) return -1;
    const uint8_t b = rx.front();
    rx.pop_front();
    return b;
  }
  void write(uint8_t b) { on_write(b); }
};
