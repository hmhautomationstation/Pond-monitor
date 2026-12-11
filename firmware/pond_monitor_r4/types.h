// Types shared by the sketch. Kept in a header (not the .ino) because the Arduino
// build step auto-generates function prototypes ahead of the .ino body, and any
// function taking these types would otherwise fail to compile.
#pragma once
#include <stdint.h>

// Settings saved to flash by the web page.
struct Config {
  uint32_t magic;
  float    feedHours;
  float    fillLow;
  float    fillHigh;
  uint16_t feedMs;
  uint16_t crc;     // must stay last (checksum covers everything before it)
};
#define CFG_MAGIC 0x504D3031UL

struct FeedEvent { uint32_t ms; uint16_t dur; uint8_t src; };   // src 0=auto 1=web 2=mqtt
