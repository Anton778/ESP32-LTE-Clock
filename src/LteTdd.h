// SPDX-License-Identifier: GPL-3.0-only
// 3GPP TS 36.211 tables 4.2-2 and 6.9-1, normal CP. No uplink reception.
#pragma once
#include <stdint.h>
namespace esp32_lte_time {
constexpr uint8_t UnknownTdd = 0xff;
inline bool band38(unsigned f100) { return f100>=25700 && f100<26200; }
inline bool fullDownlink(unsigned cfg, unsigned sf) {
  static const char* const slots[] = {
    "DSUUUDSUUU","DSUUDDSUUD","DSUDDDSUDD","DSUUUDDDDD",
    "DSUUDDDDDD","DSUDDDDDDD","DSUUUDSUUD"
  };
  return cfg<7 && sf<10 && slots[cfg][sf]=='D';
}
inline unsigned phichMi(unsigned cfg,unsigned sf) {
  static const uint8_t mi[7][10]={
    {2,1,0,0,0,2,1,0,0,0},{0,1,0,0,1,0,1,0,0,1},
    {0,0,0,1,0,0,0,0,1,0},{1,0,0,0,0,0,0,0,1,1},
    {0,0,0,0,0,0,0,0,1,1},{0,0,0,0,0,0,0,0,1,0},
    {1,1,0,0,0,1,1,1,0,1}
  };
  return cfg<7 && sf<10 ? mi[cfg][sf] : 0;
}
} // namespace
