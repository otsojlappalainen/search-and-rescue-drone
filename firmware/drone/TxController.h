#pragma once

#include <stdint.h>
#include <string.h>
#include <SarProfile.h>

namespace sar {

// One owner (the main loop) for policy, SPI and completion handling.
// The monotonic clock is in microseconds. The application cannot queue a TX.
template <class Radio, class Clock>
class TxController {
 public:
  TxController(Radio &radio, Clock clock) : radio_(radio), clock_(clock) {}

  void begin(bool configured) {
    if (initialized_) return;
    initialized_ = true;
    if (!configured) fail();
  }

  bool command(const char *cmd) {
    const auto now = clock_();
    if (!strcmp(cmd, "LORA OFF")) {
      armed_ = false;
      if (busy_ && !radio_.stop()) fail();
      busy_ = false;
      return true;
    }
    if (strcmp(cmd, "LORA ARM FI") || !initialized_ || fault_ || busy_ || armed_) return false;
    armed_ = true;
    armedAt_ = quietFrom_ = now;
    return true;
  }

  template <class Snapshot>
  void poll(Snapshot snapshot) {
    if (!armed_ || fault_) return;
    const auto now = clock_();
    if (now < quietFrom_) { fail(); return; }
    if (busy_) {
      if (now - quietFrom_ >= kBudgetUs) { fail(); return; }
      if (!radio_.done()) return;
      if (!radio_.success() || !radio_.stop()) { fail(); return; }
      quietFrom_ = clock_();
      busy_ = false;
      ++sent_;
    }
    // Leave room for a complete attempt before the lease ends.
    if (now - armedAt_ >= kLeaseUs - kBudgetUs) { armed_ = false; return; }
    if (now - quietFrom_ < kQuietUs) return;

    const Frame frame = encode(snapshot(uint16_t(attempts_ + 1)));
    if (radio_.airtimeUs() != kAirtimeUs) { fail(); return; }
    quietFrom_ = clock_();
    if (quietFrom_ < now || quietFrom_ - armedAt_ >= kLeaseUs - kBudgetUs) {
      armed_ = false;
      return;
    }
    // Reserve BEFORE touching TX. Ambiguous results never retry.
    ++attempts_;
    busy_ = true;
    if (!radio_.send(frame)) fail();
  }

  const char *state() const {
    if (!initialized_ || fault_) return "fault";
    if (busy_) return "tx";
    return armed_ ? "armed" : "off";
  }
  bool armed() const { return armed_; }
  uint32_t attempts() const { return attempts_; }
  uint32_t sent() const { return sent_; }

 private:
  void fail() {
    armed_ = busy_ = false;
    fault_ = true;
    radio_.disable();
  }
  Radio &radio_;
  Clock clock_;
  bool initialized_ = false;
  bool armed_ = false;
  bool busy_ = false;
  bool fault_ = false;
  int64_t armedAt_ = 0;
  int64_t quietFrom_ = 0;
  uint32_t attempts_ = 0;
  uint32_t sent_ = 0;
};

}  // namespace sar
