#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>

namespace sar {

struct BaroSample {
  uint32_t pressurePa;
  int16_t temperatureCentiC;
};

// Bosch BMP280, BST-BMP280-DS001, sections 3.11, 4 and appendix 8.
// The ADC values and trim registers use different byte orders.
template <class Bus>
class Bmp280 {
 public:
  explicit Bmp280(Bus &bus) : bus_(bus) {}

  uint8_t address() const { return address_; }

  bool begin() {
    for (address_ = 0x76; address_ <= 0x77; ++address_) {
      uint8_t id, status, trim[24];
      if (!read(0xD0, &id, 1) || id != 0x58) continue;
      if (!read(0xF3, &status, 1) || (status & 1) || !read(0x88, trim, sizeof(trim))) continue;

      // Only T1 and P1 are unsigned. Reject blank trim data and division by zero.
      t1_ = readLE(trim);
      p1_ = readLE(trim + 6);
      if (!t1_ || t1_ == 0xFFFF || !p1_ || p1_ == 0xFFFF) continue;
      t2_ = static_cast<int16_t>(readLE(trim + 2));
      t3_ = static_cast<int16_t>(readLE(trim + 4));
      for (size_t i = 0; i < 8; ++i) {
        p_[i] = static_cast<int16_t>(readLE(trim + 8 + 2 * i));
      }
      return true;
    }
    address_ = 0;
    return false;
  }

  // Temperature x1, pressure x4, one forced conversion. Read on a later loop.
  bool trigger() {
    if (!address_) return false;
    bus_.beginTransmission(address_);
    bus_.write(0xF4);
    bus_.write(0x2D);
    return bus_.endTransmission() == 0;
  }

  bool sample(BaroSample &out) {
    uint8_t status, raw[6];
    if (!address_ || !read(0xF3, &status, 1) || (status & 0x09) ||
        !read(0xF7, raw, sizeof(raw))) return false;
    const uint32_t adcP = adc(raw), adcT = adc(raw + 3);
    if (adcP == 0x80000 || adcT == 0x80000 || !adcP || !adcT ||
        adcP == 0xFFFFF || adcT == 0xFFFFF) return false;

    const double dt = (adcT - 16.0 * t1_) / 131072.0;
    const double fine = dt * (8.0 * t2_ + dt * t3_);
    const double temperature = fine / 5120.0;
    const double x = static_cast<int32_t>(fine) / 2.0 - 64000.0;
    // p_[0..7] correspond to the device-specific coefficients P2..P9.
    const double offset = 65536.0 * p_[2] + x * (p_[3] / 2.0 + x * p_[4] / 131072.0);
    const double gain = p1_ * (1.0 + x * (p_[0] + x * p_[1] / 524288.0) / 17179869184.0);
    if (!(gain > 0)) return false;
    const double base = (1048576.0 - adcP - offset / 4096.0) * 6250.0 / gain;
    const double pressure = base + (p_[5] + base * (p_[6] / 32768.0 + base * p_[7] / 2147483648.0)) / 16.0;
    if (!(temperature >= -40 && temperature <= 85 && pressure >= 30000 && pressure <= 110000)) return false;
    out = {static_cast<uint32_t>(lround(pressure)), static_cast<int16_t>(lround(temperature * 100))};
    return true;
  }

 private:
  Bus &bus_;
  uint8_t address_ = 0;
  uint16_t t1_ = 0, p1_ = 0;
  int16_t t2_ = 0, t3_ = 0, p_[8] = {};

  static uint16_t readLE(const uint8_t *b) { return b[0] | (uint16_t(b[1]) << 8); }
  static uint32_t adc(const uint8_t *b) {
    return (uint32_t(b[0]) << 12) | (uint32_t(b[1]) << 4) | (b[2] >> 4);
  }

  bool read(uint8_t reg, uint8_t *dst, size_t count) {
    bus_.beginTransmission(address_);
    bus_.write(reg);
    if (bus_.endTransmission(false) != 0 || bus_.requestFrom(address_, count) != count) return false;
    for (size_t i = 0; i < count; ++i) {
      const int byteRead = bus_.read();
      if (byteRead < 0) return false;
      dst[i] = static_cast<uint8_t>(byteRead);
    }
    return true;
  }
};

}  // namespace sar
