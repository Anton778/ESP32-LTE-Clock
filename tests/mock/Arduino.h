// SPDX-License-Identifier: GPL-3.0-only
// Test-only substitutes. No PC clock is read, and no system clock can be written.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <sys/time.h>
#define CONFIG_IDF_TARGET_ESP32 1
extern int64_t mockNowUs;
extern int64_t mockSetUs;
inline void delay(unsigned) {}
inline void delayMicroseconds(unsigned) {}
inline uint32_t esp_random(){return 0;}
inline int testOnlySetClock(const timeval* t,const void*) {
  mockSetUs=int64_t(t->tv_sec)*1000000+t->tv_usec;
  return 0;
}
#define settimeofday testOnlySetClock
