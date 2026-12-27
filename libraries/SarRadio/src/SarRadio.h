#pragma once

#include <RadioLib.h>
#include "SarProfile.h"

#if RADIOLIB_VERSION_MAJOR != 8 || RADIOLIB_VERSION_MINOR != 0 || RADIOLIB_VERSION_PATCH != 0
#error "Use RadioLib 8.0.0. Recheck staged TX and airtime before changing versions."
#endif

namespace sar {

// Seeed XIAO ESP32S3 + Wio-SX1262 board-to-board connector.
constexpr int kSck = 7;
constexpr int kMiso = 8;
constexpr int kMosi = 9;
constexpr int kNss = 41;
constexpr int kDio1 = 39;
constexpr int kReset = 42;
constexpr int kBusy = 40;
constexpr int kRxEn = 38;

inline void holdRadioInReset() {
  pinMode(kReset, OUTPUT);
  digitalWrite(kReset, LOW);
  pinMode(kRxEn, OUTPUT);
  digitalWrite(kRxEn, LOW);
}

inline int16_t configureRadio(SX1262 &radio) {
  radio.tcxoVoltage = Voltage1V8;
  ConfigLoRa_t cfg{};
  cfg.frequency = kFrequencyHz;
  cfg.bandwidth = kBandwidthHz;
  cfg.spreadingFactor = kSf;
  cfg.codingRate = kCr;
  cfg.syncWord = kSync;
  cfg.power = kPowerDbm;
  cfg.preambleLength = kPreamble;
  int16_t st = radio.begin(cfg);
  if (!st) st = radio.explicitHeader();
  if (!st) st = radio.setCRC(2);
  if (!st) st = radio.forceLDRO(true);
  if (!st) st = radio.setDio2AsRfSwitch(true);
  if (!st) radio.setRfSwitchPins(kRxEn, RADIOLIB_NC);
  if (!st) st = radio.setCurrentLimit(140.0f);
  if (!st) st = radio.standby();
  if (!st && radio.getTimeOnAir(kFrameBytes) != kAirtimeUs) st = RADIOLIB_ERR_UNKNOWN;
  if (st) holdRadioInReset();
  return st;
}

}  // namespace sar
