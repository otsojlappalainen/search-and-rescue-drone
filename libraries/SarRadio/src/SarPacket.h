#pragma once

#include <stddef.h>
#include <stdint.h>

namespace sar {

// Little-endian B2 status with no appended device records. The radio hardware
// adds its own header and CRC. Never serialize a native struct or a log record.
constexpr size_t kFrameBytes = 39;
constexpr int8_t kAbsent = -127;
constexpr int16_t kNoAltitude = INT16_MIN;
constexpr uint16_t kMissing = UINT16_MAX;

struct Status {
  uint16_t sequence = 0;
  uint32_t session = 0;  // 24 random bits, regenerated on every boot
  uint32_t uptimeMs = 0;
  bool fix = false;
  uint8_t mode = 1;
  int32_t latE7 = 0;
  int32_t lonE7 = 0;
  int16_t altitudeDm = kNoAltitude;
  uint16_t speedKmh100 = kMissing;
  uint16_t hdop100 = kMissing;
  uint8_t used = 0;
  uint8_t visible = 0;
  uint32_t utc = 0;
  uint8_t flashPct = 255;
  uint8_t wifi = 0;
  uint8_t ble = 0;
  int8_t noise = kAbsent;
  int8_t sarWifi = kAbsent;
  int8_t sarBle = kAbsent;
};

struct Frame {
  uint8_t bytes[kFrameBytes] = {};
};

inline void writeLe(uint8_t *dst, uint32_t value, size_t count) {
  while (count--) { *dst++ = uint8_t(value); value >>= 8; }
}

inline uint32_t readLe(const uint8_t *src, size_t count) {
  uint32_t value = 0;
  while (count) value = (value << 8) | src[--count];
  return value;
}

inline bool validPosition(int32_t lat, int32_t lon) {
  return lat >= -900000000 && lat <= 900000000 &&
         lon >= -1800000000 && lon <= 1800000000;
}

inline Frame encode(const Status &s) {
  Frame f;
  auto *p = f.bytes;
  const bool fix = s.fix && validPosition(s.latE7, s.lonE7);
  p[0] = 0xB2;
  p[1] = 0x05;
  writeLe(p + 2, s.sequence, 2);
  writeLe(p + 4, s.session, 3);
  writeLe(p + 7, s.uptimeMs, 4);
  p[11] = uint8_t((fix ? 3 : 0) | ((s.mode & 7) << 2) |
                  (s.sarWifi != kAbsent ? 32 : 0) | (s.sarBle != kAbsent ? 64 : 0));
  writeLe(p + 12, fix ? uint32_t(s.latE7) : 0, 4);
  writeLe(p + 16, fix ? uint32_t(s.lonE7) : 0, 4);
  writeLe(p + 20, uint16_t(fix ? s.altitudeDm : kNoAltitude), 2);
  writeLe(p + 22, fix ? s.speedKmh100 : kMissing, 2);
  writeLe(p + 24, fix ? s.hdop100 : kMissing, 2);
  p[26] = s.used;
  p[27] = s.visible;
  writeLe(p + 28, s.utc, 4);
  p[32] = s.flashPct;
  p[33] = s.wifi;
  p[34] = s.ble;
  p[35] = uint8_t(s.noise);
  p[36] = uint8_t(s.sarWifi);
  p[37] = uint8_t(s.sarBle);
  p[38] = 0;
  return f;
}

inline bool decode(const uint8_t *p, size_t n, Status &out) {
  if (!p || n != kFrameBytes || p[0] != 0xB2 || p[1] != 5 || p[38] != 0) return false;
  Status s;
  s.sequence = uint16_t(readLe(p + 2, 2));
  s.session = readLe(p + 4, 3);
  s.uptimeMs = readLe(p + 7, 4);
  const uint8_t flags = p[11];
  s.fix = (flags & 3) == 3;
  s.mode = (flags >> 2) & 7;
  s.latE7 = int32_t(readLe(p + 12, 4));
  s.lonE7 = int32_t(readLe(p + 16, 4));
  s.altitudeDm = int16_t(readLe(p + 20, 2));
  s.speedKmh100 = uint16_t(readLe(p + 22, 2));
  s.hdop100 = uint16_t(readLe(p + 24, 2));
  s.used = p[26];
  s.visible = p[27];
  s.utc = readLe(p + 28, 4);
  s.flashPct = p[32];
  s.wifi = p[33];
  s.ble = p[34];
  s.noise = int8_t(p[35]);
  s.sarWifi = int8_t(p[36]);
  s.sarBle = int8_t(p[37]);
  if ((flags & 0x80) || (flags & 3) != (s.fix ? 3 : 0) ||
      s.mode > 3 || !validPosition(s.latE7, s.lonE7) ||
      (!s.fix && (s.latE7 || s.lonE7 || s.altitudeDm != kNoAltitude ||
                  s.speedKmh100 != kMissing || s.hdop100 != kMissing)) ||
      bool(flags & 32) != (s.sarWifi != kAbsent) ||
      bool(flags & 64) != (s.sarBle != kAbsent) ||
      (s.flashPct > 100 && s.flashPct != 255) ||
      s.utc > 235960 || s.utc / 100 % 100 > 59 || s.utc % 100 > 60) return false;
  out = s;
  return true;
}

}  // namespace sar
