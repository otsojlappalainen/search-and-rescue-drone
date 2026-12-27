#pragma once

#include <SarRadio.h>

namespace sar {

// The only TX launch in the project. RadioLib 8.0.0 stages IRQs, packet
// parameters and FIFO contents. Supply a nonzero SetTx timeout to the chip
// ourselves so a stalled MCU or lost DIO1 cannot hold the transmitter on.
class BoundedRadio : private SX1262 {
 public:
  explicit BoundedRadio(Module *module) : SX1262(module) {}
  int16_t configure() { return configureRadio(*this); }
  uint32_t airtimeUs() { return getTimeOnAir(kFrameBytes); }
  bool send(const Frame &frame) {
    RadioModeConfig_t cfg{};
    cfg.transmit.data = frame.bytes;
    cfg.transmit.len = sizeof(frame.bytes);
    cfg.transmit.addr = 0;
    if (stageMode(RADIOLIB_RADIO_MODE_TX, &cfg) != RADIOLIB_ERR_NONE) return false;
    getMod()->setRfSwitchState(txMode);
    stagedMode = RADIOLIB_RADIO_MODE_NONE;
    return setTx(kTxTicks) == RADIOLIB_ERR_NONE;
  }
  bool done() const { return digitalRead(kDio1) == HIGH; }
  bool success() { return getIrqFlags() == RADIOLIB_SX126X_IRQ_TX_DONE; }
  bool stop() { return finishTransmit() == RADIOLIB_ERR_NONE; }
  void disable() { holdRadioInReset(); }
};

}  // namespace sar
