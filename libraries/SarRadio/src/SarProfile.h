#pragma once

#include <stdint.h>
#include "SarPacket.h"

namespace sar {

// Single Finnish SRD profile. No persistent settings or run-time tuning.
constexpr uint32_t kFrequencyHz = 869525000;
constexpr uint32_t kBandwidthHz = 62500;
constexpr uint8_t kSf = 10;
constexpr uint8_t kCr = 6;
constexpr uint16_t kPreamble = 8;
constexpr uint8_t kSync = 0x12;
constexpr int8_t kPowerDbm = 14;

static_assert(kFrequencyHz - kBandwidthHz / 2 >= 869400000 &&
              kFrequencyHz + kBandwidthHz / 2 <= 869650000, "Outside SRD band");
static_assert(kPowerDbm <= 14, "Reassess ERP, including antenna gain and tolerances");
static_assert(kSf == 10 && kCr == 6 && kBandwidthHz == 62500 &&
              kPreamble == 8 && kFrameBytes == 39, "Recalculate fixed airtime");

// Explicit header, CRC, low-data-rate optimization, SF10. Payload adds
// 8 + 6 * ceil((8 * 39 + 4) / 32) symbols. The preamble adds 8 + 4.25.
constexpr uint32_t kAirtimeUs = 1314816;
constexpr uint32_t kTxCutoffMs = 1600;
constexpr uint32_t kTxTicks = kTxCutoffMs * 64;  // 15.625 us per SX1262 tick
constexpr uint32_t kBudgetUs = 2000000;
constexpr int64_t kQuietUs = 30000000;
constexpr int64_t kLeaseUs = 1800000000;
constexpr int64_t kHourUs = 3600000000LL;
static_assert(kAirtimeUs < kTxCutoffMs * 1000 && kTxCutoffMs * 1000 < kBudgetUs &&
              kTxTicks > 0 && kTxTicks < 0x7FFFFF, "Invalid hardware cutoff");
// Include a frame straddling a window boundary. Every start requires a
// full quiet interval after boot, arming and the preceding completion.
constexpr int64_t kWindowUs = (1 + (kHourUs + kQuietUs - 1) / kQuietUs) * kBudgetUs;
static_assert(kWindowUs < kHourUs / 10, "Insufficient margin for a moving hour");

}  // namespace sar
