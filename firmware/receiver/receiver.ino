// Receive-only ground station. USB is output only.
#include <Arduino.h>
#include <SPI.h>
#include <SarRadio.h>

Module module(sar::kNss, sar::kDio1, sar::kReset, sar::kBusy, SPI);
SX1262 radio(&module);
int16_t radioCode = RADIOLIB_ERR_UNKNOWN;
uint32_t received = 0;
uint32_t rejected = 0;
uint32_t lastStatus = 0;

static void heartbeat() {
  Serial.printf("{\"kind\":\"lora\",\"role\":\"receiver\",\"firmware\":\"sar-3\","
                "\"mode\":\"%s\",\"init_code\":%d,\"rx_count\":%lu,\"rx_errors\":%lu,"
                "\"tx_count\":0,\"freq_hz\":%lu,\"bw_hz\":%lu,\"sf\":%u,\"cr\":%u}\n",
                radioCode ? "fault" : "rx", radioCode, (unsigned long)received,
                (unsigned long)rejected, (unsigned long)sar::kFrequencyHz,
                (unsigned long)sar::kBandwidthHz, sar::kSf, sar::kCr);
}

static void numberOrNull(bool valid, double value, int decimals) {
  if (valid && isfinite(value)) Serial.print(value, decimals);
  else Serial.print("null");
}

static void emitStatus(const sar::Status &s, float rssi, float snr) {
  Serial.printf("{\"kind\":\"status\",\"session\":\"%06lX\",\"seq\":%u,"
                "\"uptime_ms\":%lu,\"fix\":%s,\"lat\":",
                (unsigned long)s.session, s.sequence, (unsigned long)s.uptimeMs,
                s.fix ? "true" : "false");
  numberOrNull(s.fix, s.latE7 / 1e7, 7);
  Serial.print(",\"lon\":");
  numberOrNull(s.fix, s.lonE7 / 1e7, 7);
  Serial.print(",\"alt_m\":");
  numberOrNull(s.altitudeDm != sar::kNoAltitude, s.altitudeDm / 10.0, 1);
  Serial.print(",\"speed_kmh\":");
  numberOrNull(s.speedKmh100 != sar::kMissing, s.speedKmh100 / 100.0, 2);
  Serial.print(",\"hdop\":");
  numberOrNull(s.hdop100 != sar::kMissing, s.hdop100 / 100.0, 2);
  Serial.printf(",\"sats_used\":%u,\"visible\":%u,\"utc\":%lu,"
                "\"wifi\":%u,\"ble\":%u,\"flash_pct\":",
                s.used, s.visible, (unsigned long)s.utc, s.wifi, s.ble);
  numberOrNull(s.flashPct != 255, s.flashPct, 0);
  Serial.print(",\"noise_dbm\":");
  numberOrNull(s.noise != sar::kAbsent, s.noise, 0);
  Serial.print(",\"sar_wifi_dbm\":");
  numberOrNull(s.sarWifi != sar::kAbsent, s.sarWifi, 0);
  Serial.print(",\"sar_ble_dbm\":");
  numberOrNull(s.sarBle != sar::kAbsent, s.sarBle, 0);
  Serial.print(",\"link_dbm\":");
  numberOrNull(true, rssi, 1);
  Serial.print(",\"snr_db\":");
  numberOrNull(true, snr, 2);
  Serial.println('}');
}

static void listen() {
  if (!radioCode) radioCode = radio.startReceive();
  if (radioCode) sar::holdRadioInReset();
}

void setup() {
  sar::holdRadioInReset();
  Serial.begin(115200);
  pinMode(sar::kNss, OUTPUT);
  digitalWrite(sar::kNss, HIGH);
  if (SPI.begin(sar::kSck, sar::kMiso, sar::kMosi, -1)) radioCode = sar::configureRadio(radio);
  listen();
  heartbeat();
}

void loop() {
  if (!radioCode && digitalRead(sar::kDio1) == HIGH) {
    sar::Frame frame;
    sar::Status status;
    bool crcPresent = false;
    // In explicit mode the sender controls the CRC-present bit. Require it
    // and also check the chip's payload CRC result returned by readData().
    radioCode = radio.standby();
    const bool ok = !radioCode && (radio.getIrqFlags() & RADIOLIB_SX126X_IRQ_RX_DONE) &&
        radio.getPacketLength() == sizeof(frame.bytes) &&
        radio.getLoRaRxHeaderInfo(nullptr, &crcPresent) == RADIOLIB_ERR_NONE && crcPresent &&
        radio.readData(frame.bytes, sizeof(frame.bytes)) == RADIOLIB_ERR_NONE &&
        sar::decode(frame.bytes, sizeof(frame.bytes), status);
    float rssi = ok ? radio.getRSSI(true) : 0;
    float snr = ok ? radio.getSNR() : 0;
    listen();
    if (ok) { ++received; emitStatus(status, rssi, snr); }
    else ++rejected;
  }
  if (millis() - lastStatus >= 1000) { lastStatus = millis(); heartbeat(); }
  delay(2);
}
