// Just enough Arduino to build src/HeatPump.cpp on the host. Time moves only
// when the test or a waiting driver loop moves it.
#pragma once
#include <functional>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <string>

typedef uint8_t byte;
extern uint32_t g_now;
inline unsigned long millis() { return g_now; }
inline void yield() { g_now++; }
inline void delay(unsigned long ms) { g_now += ms; }

#define PROGMEM
#define PGM_P const char *
#define PSTR(s) (s)
#define pgm_read_byte(p) (*(const uint8_t *)(p))
#define memcpy_P memcpy

struct String {
  std::string s;
  String(double v, int digits) {
    char buf[32];
    snprintf(buf, sizeof(buf), "%.*f", digits, v);
    s = buf;
  }
  const char *c_str() const { return s.c_str(); }
};

struct EspStub {
  void wdtFeed() {}
};
inline EspStub ESP;
