// XIAO ESP32S3 survey logger. All data collection runs with LoRa off.
// Only a local USB command can authorize a bounded telemetry session.
#include <Arduino.h>
#include <atomic>
#include <FS.h>
#include <LittleFS.h>
#include <NimBLEDevice.h>
#include <RadioLib.h>
#include <SarRadio.h>
#include <UsbLine.h>
#include "BoundedRadio.h"
#include "TxController.h"
#include <SD.h>
#include <SPI.h>
#include <Wire.h>
#include "Bmp280.h"
#include "FlightSdLog.h"
#include <esp_event.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <esp_partition.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

constexpr int GNSS_RX_PIN = D7;
constexpr int GNSS_TX_PIN = D6;
constexpr uint32_t DEFAULT_GNSS_BAUD = 9600;

// Adafruit 3V microSD breakout uses the same SPI wires as the Wio B2B.
constexpr int SD_CS_PIN = D3;  // GPIO4. D0 and D2 are reserved for the L76K.
constexpr uint32_t SD_SPI_HZ = 4000000;
constexpr int BARO_SDA_PIN = D4;
constexpr int BARO_SCL_PIN = D5;
static_assert(SD_CS_PIN != sar::kNss, "SD and LoRa need independent chip selects");

constexpr uint8_t LAST_CHANNEL = 13;
uint32_t dwellMs = 110;
constexpr int SPEC_MIN_MHZ = 2400;
constexpr int SPEC_MAX_MHZ = 2484;
constexpr int SPEC_BINS = SPEC_MAX_MHZ - SPEC_MIN_MHZ + 1;
constexpr int8_t NO_SIGNAL_DBM = -127;

constexpr size_t MAX_WIFI_DEVICES = 128;
constexpr size_t MAX_BLE_DEVICES = 128;
constexpr size_t MAX_SATS = 48;
constexpr size_t PKT_QUEUE_LEN = 256;
constexpr size_t CSI_QUEUE_LEN = 16;
constexpr size_t BLE_QUEUE_LEN = 64;

constexpr uint8_t EV_BEACON  = 1 << 0;
constexpr uint8_t EV_FROM_DS = 1 << 1;
constexpr uint8_t EV_TO_DS   = 1 << 2;
constexpr uint8_t EV_PROBE   = 1 << 3;
constexpr uint8_t EV_ASSOC   = 1 << 4;
constexpr uint8_t EV_DIRECT  = 1 << 5;

// Local records consumed by tools/flight_log.py.
constexpr uint8_t REC_SPEC    = 0x02; // 85-bin spectrum
constexpr uint8_t REC_GNSS_V2 = 0x11; // Flash full GNSS + heading + PDOP/VDOP + UTC date + skyplot
constexpr uint8_t REC_WIFI_V2 = 0x13; // Flash full Wi-Fi + BSSID + 32-bit IE hash + window stats + probe SSID
constexpr uint8_t REC_BLE_V2  = 0x14; // Flash full BLE + 32-bit FP + service UUID + 16B raw mfg + window stats
constexpr uint8_t REC_BARO    = 0x15; // Local only: uint32 ms, uint32 Pa, int16 hundredths of °C, all LE

// ---- LittleFS Black-Box Constants ----
constexpr size_t FLASH_BUF_CAP = 65536;        // 64 KB PSRAM write buffer
constexpr size_t FLASH_FLUSH_THRESH = 4096;    // Flush at 4 KB or every 4 s
constexpr uint32_t FLASH_FLUSH_MS = 4000;
constexpr size_t FLASH_MAX_FILE_BYTES = 262144; // 256 KB rotating files

HardwareSerial GnssSerial(1);
Module radioModule(sar::kNss, sar::kDio1, sar::kReset, sar::kBusy, SPI);
sar::BoundedRadio radio(&radioModule);
sar::TxController<sar::BoundedRadio, decltype(&esp_timer_get_time)> telemetry(radio, esp_timer_get_time);
int16_t radioCode = RADIOLIB_ERR_UNKNOWN;
uint32_t sessionId = 0;
sar::UsbLine commands;

struct PktObs {
  uint8_t mac[6];
  uint8_t bssid[6];
  int8_t rssi;
  int8_t noiseFloor;
  uint8_t channel;
  uint8_t dsChannel;
  uint8_t type;
  uint8_t subtype;
  uint8_t evidence;
  uint16_t seqNum;
  uint32_t ieHash;
  uint8_t ssidLen;
  bool hasSsid;
  bool ssidFromProbe;
  uint8_t ssid[32];
  uint32_t at;
};

struct CsiObs {
  int8_t rssi;
  int8_t noiseFloor;
  uint8_t channel;
  bool firstWordInvalid;
  uint16_t len;
  int8_t buf[128];
  uint32_t at;
};

struct BleObs {
  uint8_t mac[6];
  char macStr[18];
  uint8_t addrType;
  uint8_t randSubtype;
  int8_t rssi;
  int8_t txPower;
  uint16_t companyId;
  uint8_t appleType;
  uint16_t serviceUuid;
  uint32_t fpHash;
  uint8_t mfgLen;
  uint8_t mfgRaw[16];
  char name[28];
  uint32_t at;
};

struct WifiDeviceInfo {
  uint8_t mac[6];
  uint8_t bssid[6];
  uint8_t ssid[32];
  uint8_t ssidLen;
  bool hasSsid;
  bool ssidFromProbe;
  bool used;
  uint8_t evidence;
  uint8_t primaryCh;
  int8_t primaryRssi;
  int8_t bestRssi;
  uint32_t totalPkts;
  uint32_t bleedPkts;
  uint16_t lastSeq;
  uint32_t ieHash;
  uint32_t lastSeen;
  // 1-second window stats for local log
  int32_t winRssiSum;
  int8_t winRssiMin;
  int8_t winRssiMax;
  uint16_t winPkts;
};

struct BleDeviceInfo {
  uint8_t mac[6];
  char macStr[18];
  uint8_t addrType;
  uint8_t randSubtype;
  int8_t rssi;
  int8_t bestRssi;
  int8_t txPower;
  uint16_t companyId;
  uint8_t appleType;
  uint16_t serviceUuid;
  uint32_t fpHash;
  uint8_t mfgLen;
  uint8_t mfgRaw[16];
  char name[28];
  uint32_t packets;
  uint32_t lastSeen;
  bool used;
  // 1-second window stats for local log
  int32_t winRssiSum;
  int8_t winRssiMin;
  int8_t winRssiMax;
  uint16_t winPkts;
};

struct ChannelStats {
  uint32_t packets;
  uint32_t csiCount;
  int8_t maxRssi;
  int64_t noiseSum;
  uint64_t noiseCount;
  uint32_t lastSeen;
};

struct SpectrumBin {
  float dbm;
  uint32_t updatedAt;
  bool fromCsi;
};

struct SatInfo {
  char talker[3];
  uint16_t prn;
  int16_t elev;
  int16_t azim;
  int16_t snr;
  uint32_t updatedAt;
  bool used;
};

struct GnssState {
  uint32_t baud = DEFAULT_GNSS_BAUD;
  uint32_t uartBytes = 0;
  uint32_t nmeaOk = 0;
  uint32_t nmeaBadCs = 0;
  uint32_t lastByteMs = 0;
  uint32_t lastSentenceMs = 0;
  uint32_t lastFixMs = 0;
  uint32_t lastGgaMs = 0;
  uint32_t lastRmcMs = 0;
  bool hasFix = false;
  bool rmcValid = false;
  uint8_t fixQuality = 0;
  uint8_t fixMode = 1;
  double lat = 0.0;
  double lon = 0.0;
  bool hasLatLon = false;
  float altM = NAN;
  float speedKmh = NAN;
  float courseDeg = NAN;
  uint8_t satsUsed = 0;
  float pdop = NAN;
  float hdop = NAN;
  float vdop = NAN;
  char utcTime[16] = "";
  char utcDate[16] = "";
};

struct FlashLogState {
  bool mounted = false;
  bool enabled = true;
  uint8_t *buf = nullptr;
  size_t bufCap = 0;
  size_t bufLen = 0;
  uint32_t fileIdx = 0;
  char activePath[24] = "";
  size_t activeFileSize = 0;
  uint32_t totalRecs = 0;
  uint32_t totalBytesWritten = 0;
  uint32_t lastFlushMs = 0;
  uint32_t lastTickMs = 0;
  size_t fsTotalBytes = 0;
  size_t fsUsedBytes = 0;
};

QueueHandle_t pktQueue = nullptr;
QueueHandle_t csiQueue = nullptr;
QueueHandle_t bleQueue = nullptr;

WifiDeviceInfo wifiDevices[MAX_WIFI_DEVICES] = {};
BleDeviceInfo bleDevices[MAX_BLE_DEVICES] = {};
ChannelStats chStats[LAST_CHANNEL + 1] = {};
SpectrumBin specBins[SPEC_BINS] = {};
SatInfo sats[MAX_SATS] = {};
GnssState gnss;
FlashLogState flog;
sar::FlightSdLog cardLog;
sar::Bmp280<TwoWire> barometer(Wire);
bool baroBusReady = false;
bool baroPending = false;
uint32_t baroStartedMs = 0;
uint32_t baroLastProbeMs = 0;
uint32_t baroErrors = 0;
uint32_t baroSamples = 0;
uint32_t flashWriteErrors = 0;

std::atomic<uint32_t> totalPackets = 0;
std::atomic<uint32_t> totalCsiFrames = 0;
std::atomic<uint32_t> totalBlePackets = 0;
std::atomic<uint32_t> pktDropped = 0;
std::atomic<uint32_t> csiDropped = 0;
std::atomic<uint32_t> bleDropped = 0;

uint8_t currentChannel = 1;
bool hopping = true;
bool paused = false;
bool csiEnabled = false;
bool bleEnabled = false;
bool streamNmea = false;
bool streamDetails = false;

uint32_t lastHopMs = 0;
uint32_t lastRfEmitMs = 0;
uint32_t lastGnssEmitMs = 0;
uint32_t lastDevEmitMs = 0;
uint32_t lastBleEmitMs = 0;
uint32_t lastNmeaEmitMs = 0;
uint32_t lastLoraEmitMs = 0;
uint32_t gnssAutoBaudCheckMs = 0;
uint32_t gnssBytesAtLastCheck = 0;

char nmeaLineBuf[160];
size_t nmeaLineLen = 0;

// ---- Helpers ----
static inline uint32_t fnv1aUpdate(uint32_t h, uint8_t b) {
  h ^= b;
  return h * 16777619UL;
}

static uint8_t crc8Calc(const uint8_t *data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

static inline void putU16(uint8_t *p, uint16_t v) {
  p[0] = v & 0xFF;
  p[1] = (v >> 8) & 0xFF;
}

static inline void putI16(uint8_t *p, int16_t v) {
  putU16(p, static_cast<uint16_t>(v));
}

static inline void putU32(uint8_t *p, uint32_t v) {
  p[0] = v & 0xFF;
  p[1] = (v >> 8) & 0xFF;
  p[2] = (v >> 16) & 0xFF;
  p[3] = (v >> 24) & 0xFF;
}

static inline void putI32(uint8_t *p, int32_t v) {
  putU32(p, static_cast<uint32_t>(v));
}

static uint8_t talkerToCode(const char *t) {
  if (t[0] == 'G' && t[1] == 'P') return 0;
  if (t[0] == 'G' && t[1] == 'L') return 1;
  if (t[0] == 'G' && t[1] == 'A') return 2;
  if (t[0] == 'G' && (t[1] == 'B' || t[1] == 'D')) return 3;
  if (t[0] == 'G' && t[1] == 'Q') return 4;
  return 5;
}

static uint8_t evidenceToCatCode(uint8_t ev) {
  if (ev & (EV_BEACON | EV_FROM_DS)) return 1;  // router
  if (ev & (EV_TO_DS | EV_ASSOC)) return 2;     // client
  if (ev & EV_PROBE) return 3;                  // probe
  if (ev & EV_DIRECT) return 4;                 // direct
  return 0;                                     // other
}

static bool isPriorityName(const char *s, size_t len) {
  return (len >= 4 && strncmp(s, "SAR-", 4) == 0);
}

static void printMac(const uint8_t *mac) {
  Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void printJsonEscaped(const char *s) {
  Serial.print('"');
  for (; *s; ++s) {
    unsigned char c = static_cast<unsigned char>(*s);
    if (c == '"' || c == '\\') {
      Serial.print('\\');
      Serial.print(static_cast<char>(c));
    } else if (c >= 0x20 && c < 0x7F) {
      Serial.print(static_cast<char>(c));
    }
  }
  Serial.print('"');
}

static void printFloatOrNull(float v, int decimals = 2) {
  if (isnan(v) || isinf(v)) Serial.print("null");
  else Serial.print(v, decimals);
}

static void printDoubleOrNull(bool valid, double v, int decimals = 7) {
  if (!valid || isnan(v) || isinf(v)) Serial.print("null");
  else Serial.print(v, decimals);
}

static bool validUnicast(const uint8_t *mac) {
  static const uint8_t zero[6] = {};
  return !(mac[0] & 1) && memcmp(mac, zero, 6) != 0;
}

static int channelToFreqMhz(uint8_t ch) {
  if (ch >= 1 && ch <= 13) return 2407 + 5 * ch;
  return 2412;
}

static void parseMacStrToBytes(const char *s, uint8_t out[6]) {
  memset(out, 0, 6);
  unsigned int b[6] = {};
  if (sscanf(s, "%02X:%02X:%02X:%02X:%02X:%02X", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
    for (int i = 0; i < 6; ++i) out[i] = static_cast<uint8_t>(b[i]);
  }
}

static uint16_t hundredths(float v) {
  return isfinite(v) && v >= 0 && v <= 655.34f ? uint16_t(lroundf(v * 100)) : sar::kMissing;
}

static int16_t altitudeDm() {
  return isfinite(gnss.altM) && fabsf(gnss.altM) <= 3276.7f
             ? int16_t(lroundf(gnss.altM * 10)) : sar::kNoAltitude;
}

static uint32_t utcCode() {
  if (strspn(gnss.utcTime, "0123456789") < 6) return 0;
  char tmp[7] = {};
  memcpy(tmp, gnss.utcTime, 6);
  const uint32_t t = strtoul(tmp, nullptr, 10);
  return t <= 235960 && t / 100 % 100 < 60 && t % 100 <= 60 ? t : 0;
}

static float meanNoise(float fallback = -95.0f) {
  int64_t sum = 0;
  uint64_t count = 0;
  for (int ch = 1; ch <= LAST_CHANNEL; ++ch) {
    sum += chStats[ch].noiseSum;
    count += chStats[ch].noiseCount;
  }
  return count ? float(sum) / count : fallback;
}

static sar::Status snapshot(uint16_t sequence) {
  sar::Status s;
  s.sequence = sequence;
  s.session = sessionId;
  s.uptimeMs = millis();
  s.fix = gnss.hasFix && gnss.hasLatLon && s.uptimeMs - gnss.lastFixMs < 5000;
  s.mode = s.fix && gnss.fixMode <= 3 ? gnss.fixMode : 1;
  if (s.fix) {
    s.latE7 = int32_t(llround(gnss.lat * 1e7));
    s.lonE7 = int32_t(llround(gnss.lon * 1e7));
    s.altitudeDm = altitudeDm();
    s.speedKmh100 = hundredths(gnss.speedKmh);
    s.hdop100 = hundredths(gnss.hdop);
    s.utc = utcCode();
    s.used = gnss.satsUsed;
  }
  for (const auto &sat : sats) if (sat.used && s.uptimeMs - sat.updatedAt <= 8000) ++s.visible;
  if (flog.mounted && flog.fsTotalBytes) {
    s.flashPct = uint8_t(min<size_t>(100, flog.fsUsedBytes * 100 / flog.fsTotalBytes));
  }
  s.noise = int8_t(lroundf(meanNoise(sar::kAbsent)));
  for (const auto &d : wifiDevices) {
    if (!d.used || d.primaryRssi == NO_SIGNAL_DBM || s.uptimeMs - d.lastSeen > 12000) continue;
    ++s.wifi;
    if (d.hasSsid && isPriorityName(reinterpret_cast<const char *>(d.ssid), d.ssidLen))
      s.sarWifi = max(s.sarWifi, d.primaryRssi);
  }
  for (const auto &d : bleDevices) {
    if (!d.used || s.uptimeMs - d.lastSeen > 12000) continue;
    ++s.ble;
    if (isPriorityName(d.name, strlen(d.name))) s.sarBle = max(s.sarBle, d.rssi);
  }
  return s;
}

static size_t packSpectrumPayload(uint8_t *out, size_t maxOut, uint32_t now) {
  if (19 + SPEC_BINS > maxOut) return 0;
  const float avgNoise = meanNoise();

  size_t pos = 0;
  putU32(out + pos, now); pos += 4;
  out[pos++] = currentChannel;
  putI16(out + pos, static_cast<int16_t>(lroundf(avgNoise * 10.0f))); pos += 2;
  putU32(out + pos, totalPackets); pos += 4;
  putU32(out + pos, totalCsiFrames); pos += 4;
  putU32(out + pos, totalBlePackets); pos += 4;
  for (int i = 0; i < SPEC_BINS; ++i) {
    const SpectrumBin &b = specBins[i];
    if (b.updatedAt > 0 && now - b.updatedAt <= 4500) {
      float age = (now - b.updatedAt) / 1000.0f;
      float val = b.dbm;
      if (age > 1.5f) {
        float frac = min(1.0f, (age - 1.5f) / 3.0f);
        val = val + frac * (avgNoise - val);
      }
      int iv = lroundf(val);
      if (iv < -120) iv = -120;
      if (iv > -10) iv = -10;
      out[pos++] = static_cast<uint8_t>(static_cast<int8_t>(iv));
    } else {
      out[pos++] = static_cast<uint8_t>(NO_SIGNAL_DBM);
    }
  }
  return pos;
}

// ---- Buffered log mirrored to internal flash and microSD ----
static void refreshFsStats() {
  if (!flog.mounted) return;
  flog.fsTotalBytes = LittleFS.totalBytes();
  flog.fsUsedBytes = LittleFS.usedBytes();
}

static bool logName(const char *base) {
  if (strncmp(base, "log_", 4)) return false;
  const size_t digits = strspn(base + 4, "0123456789");
  return digits >= 4 && digits <= 10 && !strcmp(base + 4 + digits, ".bin");
}

static void pruneOldestLogIfNeeded() {
  if (!flog.mounted) return;
  refreshFsStats();
  while (flog.fsTotalBytes > 0 && (flog.fsUsedBytes * 100 / flog.fsTotalBytes) >= 92) {
    uint32_t oldestIdx = 0xFFFFFFFFUL;
    char oldestPath[32] = "";
    File root = LittleFS.open("/");
    if (!root) break;
    File entry = root.openNextFile();
    while (entry) {
      const char *nm = entry.name();
      unsigned long idx = 0;
      const char *base = (nm[0] == '/') ? nm + 1 : nm;
      if (logName(base) && sscanf(base, "log_%lu.bin", &idx) == 1) {
        char full[32];
        snprintf(full, sizeof(full), "/%s", base);
        if (strcmp(full, flog.activePath) != 0 && idx < oldestIdx) {
          oldestIdx = idx;
          strncpy(oldestPath, full, sizeof(oldestPath) - 1);
        }
      }
      entry.close();
      entry = root.openNextFile();
    }
    root.close();
    if (!oldestPath[0]) break;
    if (!LittleFS.remove(oldestPath)) break;
    refreshFsStats();
  }
}

static void openNextLogFile() {
  if (!flog.mounted) return;
  if (flog.fileIdx == UINT32_MAX) { flog.mounted = false; ++flashWriteErrors; return; }
  ++flog.fileIdx;
  snprintf(flog.activePath, sizeof(flog.activePath), "/log_%04lu.bin", (unsigned long)flog.fileIdx);
  flog.activeFileSize = 0;
  pruneOldestLogIfNeeded();
}

// A corrupt or unrecognised filesystem may contain recoverable logs.
// Permit first-use formatting only after checking every byte is erased.
static bool logPartitionBlank() {
  const auto *part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, "spiffs");
  if (!part || !flog.buf || !flog.bufCap) return false;
  for (size_t pos = 0; pos < part->size; ) {
    const size_t n = min<size_t>(flog.bufCap, part->size - pos);
    if (esp_partition_read(part, pos, flog.buf, n) != ESP_OK) return false;
    for (size_t i = 0; i < n; ++i) if (flog.buf[i] != 0xff) return false;
    pos += n;
    yield();
  }
  return true;
}

static bool initFlashLogger() {
  flog.bufCap = FLASH_BUF_CAP;
  flog.buf = static_cast<uint8_t *>(ps_malloc(flog.bufCap));
  if (!flog.buf) {
    flog.bufCap = 16384;
    flog.buf = static_cast<uint8_t *>(malloc(flog.bufCap));
  }
  if (!flog.buf) return false;

  if (!LittleFS.begin(false, "/littlefs", 10, "spiffs") &&
      (!logPartitionBlank() || !LittleFS.begin(true, "/littlefs", 10, "spiffs"))) {
    flog.mounted = false;
    return false;
  }
  flog.mounted = true;

  uint32_t maxIdx = 0;
  File root = LittleFS.open("/");
  if (root) {
    File entry = root.openNextFile();
    while (entry) {
      const char *nm = entry.name();
      const char *base = (nm[0] == '/') ? nm + 1 : nm;
      unsigned long idx = 0;
      if (logName(base) && sscanf(base, "log_%lu.bin", &idx) == 1 && idx > maxIdx) {
        maxIdx = idx;
      }
      entry.close();
      entry = root.openNextFile();
    }
    root.close();
  }
  flog.fileIdx = maxIdx;
  openNextLogFile();
  refreshFsStats();
  flog.lastFlushMs = millis();
  flog.lastTickMs = millis();
  return true;
}

static void flashFlushBuffer() {
  if (!flog.buf || flog.bufLen == 0) return;
  // Both media receive the exact same complete frames, including their CRC.
  if (cardLog.enabled() && !cardLog.append(flog.buf, flog.bufLen)) {
    Serial.printf("{\"kind\":\"sd_error\",\"state\":\"%s\"}\n", cardLog.state());
  }
  if (flog.mounted) {
    if (flog.activeFileSize + flog.bufLen > FLASH_MAX_FILE_BYTES) openNextLogFile();
    File f = flog.mounted ? LittleFS.open(flog.activePath, FILE_APPEND) : File();
    const size_t w = f ? f.write(flog.buf, flog.bufLen) : 0;
    if (f) {
      f.flush();
      f.close();
    }
    if (w != flog.bufLen) ++flashWriteErrors;
    flog.activeFileSize += w;
    flog.totalBytesWritten += w;
  }
  flog.bufLen = 0;
  flog.lastFlushMs = millis();
  refreshFsStats();
}

static void flashAppendRecord(uint8_t recType, const uint8_t *payload, size_t len) {
  if ((!flog.mounted && !cardLog.enabled()) || !flog.enabled || !flog.buf || len == 0 || len > 1024) return;
  const size_t frameLen = 5 + len + 1; // [A5 5A type lenLo lenHi] + payload + crc8
  if (flog.bufLen + frameLen > flog.bufCap) {
    flashFlushBuffer();
  }
  if (flog.bufLen + frameLen > flog.bufCap) return;

  uint8_t *dst = flog.buf + flog.bufLen;
  dst[0] = 0xA5;
  dst[1] = 0x5A;
  dst[2] = recType;
  putU16(dst + 3, static_cast<uint16_t>(len));
  memcpy(dst + 5, payload, len);
  dst[5 + len] = crc8Calc(dst + 2, 3 + len);
  flog.bufLen += frameLen;
  ++flog.totalRecs;
}

static size_t packGnssV2Payload(uint8_t *out, size_t maxOut, uint8_t maxSatsLimit, uint32_t now) {
  int visibleCount = 0;
  int satIdxs[MAX_SATS];
  int satCnt = 0;
  for (int i = 0; i < static_cast<int>(MAX_SATS); ++i) {
    if (sats[i].used && now - sats[i].updatedAt <= 8000) {
      ++visibleCount;
      if (sats[i].snr > 0) satIdxs[satCnt++] = i;
    }
  }
  for (int i = 0; i < satCnt; ++i) {
    for (int j = i + 1; j < satCnt; ++j) {
      if (sats[satIdxs[j]].snr > sats[satIdxs[i]].snr) {
        int tmp = satIdxs[i]; satIdxs[i] = satIdxs[j]; satIdxs[j] = tmp;
      }
    }
  }
  uint8_t nSats = static_cast<uint8_t>(satCnt > maxSatsLimit ? maxSatsLimit : satCnt);
  if (38u + nSats * 5u > maxOut) return 0;

  uint8_t flags = (gnss.hasFix ? 1 : 0) | (gnss.hasLatLon ? 2 : 0)
                  | ((gnss.fixMode & 0x07) << 2) | ((gnss.fixQuality & 0x07) << 5);
  int32_t latE7 = gnss.hasLatLon ? static_cast<int32_t>(llround(gnss.lat * 1e7)) : 0;
  int32_t lonE7 = gnss.hasLatLon ? static_cast<int32_t>(llround(gnss.lon * 1e7)) : 0;
  const int16_t altDm = altitudeDm();
  const uint16_t speed100 = hundredths(gnss.speedKmh);
  const uint16_t crsDdeg = isfinite(gnss.courseDeg) && gnss.courseDeg >= 0 && gnss.courseDeg <= 360
                             ? uint16_t(lroundf(gnss.courseDeg * 10)) : sar::kMissing;
  const uint16_t hdop100 = hundredths(gnss.hdop);
  const uint16_t pdop100 = hundredths(gnss.pdop);
  const uint16_t vdop100 = hundredths(gnss.vdop);
  const uint16_t fixAge = gnss.hasFix ? uint16_t(min<uint32_t>(65534, now - gnss.lastFixMs)) : sar::kMissing;
  const uint32_t utcTimeNum = utcCode();
  uint32_t utcDateNum = 0;
  if (strlen(gnss.utcDate) >= 6) {
    char tmp[7]; memcpy(tmp, gnss.utcDate, 6); tmp[6] = '\0';
    utcDateNum = strtoul(tmp, nullptr, 10);
  }

  size_t pos = 0;
  putU32(out + pos, now); pos += 4;
  out[pos++] = flags;
  putI32(out + pos, latE7); pos += 4;
  putI32(out + pos, lonE7); pos += 4;
  putI16(out + pos, altDm); pos += 2;
  putU16(out + pos, speed100); pos += 2;
  putU16(out + pos, crsDdeg); pos += 2;
  putU16(out + pos, hdop100); pos += 2;
  putU16(out + pos, pdop100); pos += 2;
  putU16(out + pos, vdop100); pos += 2;
  putU16(out + pos, fixAge); pos += 2;
  out[pos++] = gnss.satsUsed;
  out[pos++] = static_cast<uint8_t>(min(255, visibleCount));
  putU32(out + pos, utcTimeNum); pos += 4;
  putU32(out + pos, utcDateNum); pos += 4;
  out[pos++] = nSats;
  for (uint8_t i = 0; i < nSats; ++i) {
    const auto &s = sats[satIdxs[i]];
    out[pos++] = talkerToCode(s.talker);
    out[pos++] = static_cast<uint8_t>(min<uint16_t>(255, s.prn));
    out[pos++] = static_cast<uint8_t>(min<int16_t>(255, max<int16_t>(0, s.snr)));
    out[pos++] = static_cast<uint8_t>(static_cast<int8_t>(s.elev >= 0 && s.elev <= 90 ? s.elev : -1));
    out[pos++] = (s.azim >= 0 && s.azim <= 360) ? static_cast<uint8_t>(s.azim / 2) : 255;
  }
  return pos;
}

static void emitStorageStatus() {
  Serial.printf("{\"kind\":\"storage\",\"sd\":\"%s\",\"sd_dir\":\"%s\",\"sd_bytes\":%llu,"
                "\"flash_mounted\":%s,\"flash_errors\":%lu,\"logging\":%s,"
                "\"bmp280_addr\":%u,\"baro_samples\":%lu,\"baro_errors\":%lu}\n",
                cardLog.state(), cardLog.directory(), (unsigned long long)cardLog.written(),
                flog.mounted ? "true" : "false", (unsigned long)flashWriteErrors,
                (flog.enabled && flog.buf && (flog.mounted || cardLog.enabled())) ? "true" : "false",
                (unsigned)barometer.address(), (unsigned long)baroSamples, (unsigned long)baroErrors);
}

static void pollBarometer() {
  if (!baroBusReady) return;
  const uint32_t now = millis();
  if (!barometer.address()) {
    if (now - baroLastProbeMs < 30000) return;
    baroLastProbeMs = now;
    if (!barometer.begin()) return;
    emitStorageStatus();
  }
  if (!baroPending) {
    if (now - baroStartedMs < 1000) return;
    baroStartedMs = now;
    baroPending = barometer.trigger();
    if (!baroPending) ++baroErrors;
    return;
  }
  // No delay in the scan loop while the sensor performs its conversion.
  if (now - baroStartedMs < 25) return;
  baroPending = false;
  sar::BaroSample reading;
  if (!barometer.sample(reading)) {
    ++baroErrors;
    return;
  }
  ++baroSamples;
  uint8_t data[10];
  putU32(data, now);  // Timestamp the completed read, after any intervening RF records.
  putU32(data + 4, reading.pressurePa);
  putI16(data + 8, reading.temperatureCentiC);
  flashAppendRecord(REC_BARO, data, sizeof(data));
  if (!Serial) return;
  Serial.printf("{\"kind\":\"baro\",\"uptime_ms\":%lu,\"pressure_pa\":%lu,"
                "\"pressure_hpa\":%.2f,\"temperature_c\":%.2f}\n",
                (unsigned long)now, (unsigned long)reading.pressurePa,
                reading.pressurePa / 100.0, reading.temperatureCentiC / 100.0);
}

static void tickFlashBlackBox() {
  if ((!flog.mounted && !cardLog.enabled()) || !flog.enabled || !flog.buf) return;
  const uint32_t now = millis();
  if (now - flog.lastTickMs < 1000) return;
  flog.lastTickMs = now;

  // GNSS + heading + PDOP/VDOP + UTC date + skyplot (up to 24 sats)
  uint8_t tmp[900];
  size_t n = packGnssV2Payload(tmp, sizeof(tmp), 24, now);
  if (n > 0) flashAppendRecord(REC_GNSS_V2, tmp, n);

  // 85-bin spectrum
  n = packSpectrumPayload(tmp, sizeof(tmp), now);
  if (n > 0) flashAppendRecord(REC_SPEC, tmp, n);

  // Batch Wi-Fi devices updated since last flash tick
  size_t pos = 5; // [uptime_ms(4), count(1)]
  uint8_t wcnt = 0;
  putU32(tmp, now);
  for (auto &d : wifiDevices) {
    if (!d.used || d.primaryRssi == NO_SIGNAL_DBM) continue;
    if (!d.winPkts) continue;
    uint8_t slen = (d.hasSsid && d.ssidLen > 0) ? min<uint8_t>(32, d.ssidLen) : 0;
    if (pos + 31 + slen > sizeof(tmp) || wcnt >= 22) {
      tmp[4] = wcnt;
      flashAppendRecord(REC_WIFI_V2, tmp, pos);
      pos = 5;
      wcnt = 0;
    }
    const int8_t rMean = int8_t(lroundf(float(d.winRssiSum) / d.winPkts));
    uint16_t obsAge = static_cast<uint16_t>(min<uint32_t>(65535UL, now - d.lastSeen));

    memcpy(tmp + pos, d.mac, 6); pos += 6;
    memcpy(tmp + pos, d.bssid, 6); pos += 6;
    uint8_t flags = evidenceToCatCode(d.evidence)
                    | ((d.evidence & EV_PROBE) ? 8 : 0)
                    | (((d.mac[0] & 2) != 0) ? 16 : 0)
                    | (d.ssidFromProbe ? 32 : 0);
    tmp[pos++] = flags;
    tmp[pos++] = d.evidence;
    tmp[pos++] = d.primaryCh;
    tmp[pos++] = static_cast<uint8_t>(d.primaryRssi);
    tmp[pos++] = static_cast<uint8_t>(rMean);
    tmp[pos++] = static_cast<uint8_t>(d.winRssiMin);
    tmp[pos++] = static_cast<uint8_t>(d.winRssiMax);
    tmp[pos++] = static_cast<uint8_t>(d.bestRssi);
    putU16(tmp + pos, d.winPkts); pos += 2;
    putU16(tmp + pos, obsAge); pos += 2;
    putU32(tmp + pos, d.ieHash); pos += 4;
    putU16(tmp + pos, d.lastSeq); pos += 2;
    tmp[pos++] = slen;
    if (slen > 0) { memcpy(tmp + pos, d.ssid, slen); pos += slen; }

    d.winRssiSum = 0; d.winRssiMin = 127; d.winRssiMax = -127; d.winPkts = 0;
    ++wcnt;
  }
  if (wcnt > 0) {
    tmp[4] = wcnt;
    flashAppendRecord(REC_WIFI_V2, tmp, pos);
  }

  // Batch BLE devices updated since last flash tick
  pos = 5;
  uint8_t bcnt = 0;
  putU32(tmp, now);
  for (auto &d : bleDevices) {
    if (!d.used) continue;
    if (!d.winPkts) continue;
    uint8_t mlen = min<uint8_t>(16, d.mfgLen);
    uint8_t nlen = d.name[0] ? min<size_t>(24, strlen(d.name)) : 0;
    if (pos + 28 + mlen + nlen > sizeof(tmp) || bcnt >= 18) {
      tmp[4] = bcnt;
      flashAppendRecord(REC_BLE_V2, tmp, pos);
      pos = 5;
      bcnt = 0;
    }
    const int8_t rMean = int8_t(lroundf(float(d.winRssiSum) / d.winPkts));
    uint16_t obsAge = static_cast<uint16_t>(min<uint32_t>(65535UL, now - d.lastSeen));

    memcpy(tmp + pos, d.mac, 6); pos += 6;
    uint8_t at = (d.addrType == 0) ? 0 : (d.randSubtype == 1) ? 1 : (d.randSubtype == 2) ? 2 : 3;
    tmp[pos++] = at;
    tmp[pos++] = static_cast<uint8_t>(d.rssi);
    tmp[pos++] = static_cast<uint8_t>(rMean);
    tmp[pos++] = static_cast<uint8_t>(d.winRssiMin);
    tmp[pos++] = static_cast<uint8_t>(d.winRssiMax);
    tmp[pos++] = static_cast<uint8_t>(d.bestRssi);
    tmp[pos++] = static_cast<uint8_t>(d.txPower);
    putU16(tmp + pos, d.winPkts); pos += 2;
    putU16(tmp + pos, obsAge); pos += 2;
    putU16(tmp + pos, d.companyId); pos += 2;
    tmp[pos++] = d.appleType;
    putU16(tmp + pos, d.serviceUuid); pos += 2;
    putU32(tmp + pos, d.fpHash); pos += 4;
    tmp[pos++] = mlen;
    if (mlen > 0) { memcpy(tmp + pos, d.mfgRaw, mlen); pos += mlen; }
    tmp[pos++] = nlen;
    if (nlen > 0) { memcpy(tmp + pos, d.name, nlen); pos += nlen; }

    d.winRssiSum = 0; d.winRssiMin = 127; d.winRssiMax = -127; d.winPkts = 0;
    ++bcnt;
  }
  if (bcnt > 0) {
    tmp[4] = bcnt;
    flashAppendRecord(REC_BLE_V2, tmp, pos);
  }

  if (flog.bufLen >= FLASH_FLUSH_THRESH || (now - flog.lastFlushMs >= FLASH_FLUSH_MS)) {
    flashFlushBuffer();
  }
}

static_assert(D8 == sar::kSck && D9 == sar::kMiso && D10 == sar::kMosi &&
              D3 == 4 && D4 == 5 && D5 == 6 && D6 == 43 && D7 == 44, "Select the XIAO ESP32S3");

static bool initSharedSpi() {
  // Enter SD SPI mode before any SX1262 transfers. Keep both selects idle
  // even when a device is missing. Never format a user's card on mount failure.
  pinMode(sar::kNss, OUTPUT);
  digitalWrite(sar::kNss, HIGH);
  pinMode(SD_CS_PIN, OUTPUT);
  digitalWrite(SD_CS_PIN, HIGH);
  if (!SPI.begin(sar::kSck, sar::kMiso, sar::kMosi, -1)) return false;
  if (flog.buf && SD.begin(SD_CS_PIN, SPI, SD_SPI_HZ, "/sd", 3, false)) {
    cardLog.start();
  }
  digitalWrite(SD_CS_PIN, HIGH);
  return true;
}

// ---- Wi-Fi & CSI & BLE Callbacks ----
static void receivePacket(void *buffer, wifi_promiscuous_pkt_type_t packetType) {
  if (packetType == WIFI_PKT_MISC || !buffer) return;
  auto *pkt = static_cast<wifi_promiscuous_pkt_t *>(buffer);
  if (pkt->rx_ctrl.rx_state != 0 || pkt->rx_ctrl.sig_len < 14) return;

  const uint8_t *p = pkt->payload;
  const size_t length = pkt->rx_ctrl.sig_len - 4;
  const uint8_t ch = pkt->rx_ctrl.channel;
  if (ch < 1 || ch > LAST_CHANNEL || (p[0] & 3) != 0) return;

  ++totalPackets;

  PktObs obs = {};
  obs.rssi = pkt->rx_ctrl.rssi;
  obs.noiseFloor = pkt->rx_ctrl.noise_floor;
  obs.channel = ch;
  obs.type = (p[0] >> 2) & 3;
  obs.subtype = p[0] >> 4;
  obs.at = millis();

  if ((obs.type == 0 || obs.type == 2) && length >= 24 && validUnicast(p + 10)) {
    memcpy(obs.mac, p + 10, 6);
    obs.seqNum = (static_cast<uint16_t>(p[22]) | (static_cast<uint16_t>(p[23]) << 8)) >> 4;

    if (obs.type == 0) {
      memcpy(obs.bssid, p + 16, 6);
      if (obs.subtype == 8 || obs.subtype == 5) obs.evidence |= EV_BEACON;
      else if (obs.subtype == 4) obs.evidence |= EV_PROBE;
      else if (obs.subtype == 0 || obs.subtype == 2 || obs.subtype == 11) obs.evidence |= EV_ASSOC;

      size_t ieStart = (obs.subtype == 8 || obs.subtype == 5) ? 36 : (obs.subtype == 4 ? 24 : 0);
      if (ieStart > 0 && length > ieStart) {
        uint32_t ieHash = 2166136261UL;
        bool hasIe = false;
        for (size_t i = ieStart; i + 2 <= length;) {
          uint8_t id = p[i];
          uint8_t sz = p[i + 1];
          if (i + 2 + sz > length) break;
          const uint8_t *val = p + i + 2;
          if (id == 0 && sz <= 32 && (obs.subtype == 8 || obs.subtype == 5 || (obs.subtype == 4 && sz > 0))) {
            obs.hasSsid = true;
            obs.ssidFromProbe = (obs.subtype == 4);
            obs.ssidLen = sz;
            memcpy(obs.ssid, val, sz);
          } else if (id == 3 && sz == 1 && val[0] >= 1 && val[0] <= LAST_CHANNEL) {
            obs.dsChannel = val[0];
          }
          if (obs.subtype == 4 && id != 0 && id != 3) {
            hasIe = true;
            ieHash = fnv1aUpdate(ieHash, id);
            ieHash = fnv1aUpdate(ieHash, sz);
            if (id == 1 || id == 50 || id == 45 || id == 127 || id == 191) {
              uint8_t take = sz > 12 ? 12 : sz;
              for (uint8_t b = 0; b < take; ++b) ieHash = fnv1aUpdate(ieHash, val[b]);
            } else if (id == 221 && sz >= 4) {
              for (uint8_t b = 0; b < 4; ++b) ieHash = fnv1aUpdate(ieHash, val[b]);
            } else if (id == 255 && sz >= 1) {
              uint8_t take = sz > 8 ? 8 : sz;
              for (uint8_t b = 0; b < take; ++b) ieHash = fnv1aUpdate(ieHash, val[b]);
            }
          }
          i += 2 + sz;
        }
        if (hasIe) obs.ieHash = ieHash;
      }
    } else if (obs.type == 2) {
      const bool toDS = (p[1] & 1) != 0;
      const bool fromDS = (p[1] & 2) != 0;
      if (toDS && !fromDS) { obs.evidence |= EV_TO_DS; memcpy(obs.bssid, p + 4, 6); }
      else if (!toDS && fromDS) { obs.evidence |= EV_FROM_DS; memcpy(obs.bssid, p + 10, 6); }
      else if (!toDS && !fromDS) { obs.evidence |= EV_DIRECT; memcpy(obs.bssid, p + 16, 6); }
    }
  }
  if (xQueueSend(pktQueue, &obs, 0) != pdTRUE) ++pktDropped;
}

static void receiveCsi(void *ctx, wifi_csi_info_t *info) {
  (void)ctx;
  if (!info || !info->buf || info->len < 64) return;
  uint8_t ch = info->rx_ctrl.channel;
  if (ch < 1 || ch > LAST_CHANNEL) return;
  ++totalCsiFrames;

  CsiObs obs = {};
  obs.rssi = info->rx_ctrl.rssi;
  obs.noiseFloor = info->rx_ctrl.noise_floor;
  obs.channel = ch;
  obs.firstWordInvalid = info->first_word_invalid;
  obs.len = info->len > sizeof(obs.buf) ? sizeof(obs.buf) : info->len;
  memcpy(obs.buf, info->buf, obs.len);
  obs.at = millis();
  if (xQueueSend(csiQueue, &obs, 0) != pdTRUE) ++csiDropped;
}

class SarBleCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice *dev) override {
    if (!dev || !bleQueue) return;
    ++totalBlePackets;

    BleObs obs = {};
    obs.at = millis();
    obs.rssi = dev->getRSSI();
    obs.txPower = dev->haveTXPower() ? dev->getTXPower() : NO_SIGNAL_DBM;
    obs.companyId = 0xFFFF;
    obs.addrType = dev->getAddressType();

    std::string addr = dev->getAddress().toString();
    size_t alen = addr.size() < 17 ? addr.size() : 17;
    for (size_t i = 0; i < alen; ++i) {
      char c = addr[i];
      if (c >= 'a' && c <= 'f') c = c - 'a' + 'A';
      obs.macStr[i] = c;
    }
    obs.macStr[alen] = '\0';
    parseMacStrToBytes(obs.macStr, obs.mac);

    if (obs.addrType != 0 && alen >= 2) {
      char hi = obs.macStr[0];
      uint8_t nib = (hi >= '0' && hi <= '9') ? (hi - '0') : (hi - 'A' + 10);
      uint8_t top2 = (nib >> 2) & 3;
      if (top2 == 3) obs.randSubtype = 1;
      else if (top2 == 1) obs.randSubtype = 2;
      else if (top2 == 0) obs.randSubtype = 3;
    }

    if (dev->haveName()) {
      std::string nm = dev->getName();
      size_t nlen = nm.size() < sizeof(obs.name) - 1 ? nm.size() : sizeof(obs.name) - 1;
      memcpy(obs.name, nm.data(), nlen);
      obs.name[nlen] = '\0';
    }

    if (dev->haveManufacturerData()) {
      std::string mfg = dev->getManufacturerData();
      if (mfg.size() >= 2) {
        obs.companyId = static_cast<uint8_t>(mfg[0]) | (static_cast<uint16_t>(static_cast<uint8_t>(mfg[1])) << 8);
        if (obs.companyId == 0x004C && mfg.size() >= 3) obs.appleType = static_cast<uint8_t>(mfg[2]);
      }
      obs.mfgLen = static_cast<uint8_t>(min<size_t>(sizeof(obs.mfgRaw), mfg.size()));
      if (obs.mfgLen > 0) memcpy(obs.mfgRaw, mfg.data(), obs.mfgLen);
    } else if (dev->haveServiceData()) {
      std::string sd = dev->getServiceData(0);
      obs.mfgLen = static_cast<uint8_t>(min<size_t>(sizeof(obs.mfgRaw), sd.size()));
      if (obs.mfgLen > 0) memcpy(obs.mfgRaw, sd.data(), obs.mfgLen);
    }

    if (dev->haveServiceUUID()) {
      NimBLEUUID u = dev->getServiceUUID(0);
      if (u.bitSize() == 16) {
        const uint8_t *v = u.getValue();
        obs.serviceUuid = static_cast<uint16_t>(v[0]) | (static_cast<uint16_t>(v[1]) << 8);
      }
    } else if (dev->haveServiceData()) {
      NimBLEUUID u = dev->getServiceDataUUID(0);
      if (u.bitSize() == 16) {
        const uint8_t *v = u.getValue();
        obs.serviceUuid = static_cast<uint16_t>(v[0]) | (static_cast<uint16_t>(v[1]) << 8);
      }
    }

    uint32_t fp = 2166136261UL;
    fp = fnv1aUpdate(fp, obs.addrType);
    fp = fnv1aUpdate(fp, obs.randSubtype);
    fp = fnv1aUpdate(fp, obs.companyId & 0xFF);
    fp = fnv1aUpdate(fp, (obs.companyId >> 8) & 0xFF);
    fp = fnv1aUpdate(fp, obs.appleType);
    fp = fnv1aUpdate(fp, obs.serviceUuid & 0xFF);
    fp = fnv1aUpdate(fp, (obs.serviceUuid >> 8) & 0xFF);
    const std::vector<uint8_t> &raw = dev->getPayload();
    for (size_t i = 0; i < raw.size();) {
      uint8_t len = raw[i];
      if (len == 0 || i + len >= raw.size()) break;
      fp = fnv1aUpdate(fp, raw[i + 1]);
      fp = fnv1aUpdate(fp, len);
      i += len + 1;
    }
    obs.fpHash = fp;

    if (xQueueSend(bleQueue, &obs, 0) != pdTRUE) ++bleDropped;
  }
};

SarBleCallbacks bleCallbacks;

// ---- RF Processing ----
static void updateSpecBin(int freqMhz, float dbm, uint32_t now, bool fromCsi) {
  if (freqMhz < SPEC_MIN_MHZ || freqMhz > SPEC_MAX_MHZ) return;
  SpectrumBin &b = specBins[freqMhz - SPEC_MIN_MHZ];
  const bool stale = (b.updatedAt == 0) || (now - b.updatedAt > 2800);
  if (stale) b.dbm = dbm;
  else if (dbm > b.dbm) b.dbm = 0.72f * dbm + 0.28f * b.dbm;
  else b.dbm = 0.25f * dbm + 0.75f * b.dbm;
  b.updatedAt = now;
  if (fromCsi) b.fromCsi = true;
}

static void processPacket(const PktObs &o) {
  ChannelStats &cs = chStats[o.channel];
  ++cs.packets;
  if (cs.packets == 1 || o.rssi > cs.maxRssi) cs.maxRssi = o.rssi;
  if (o.noiseFloor < -40 && o.noiseFloor > -120) {
    cs.noiseSum += o.noiseFloor;
    ++cs.noiseCount;
  }
  cs.lastSeen = o.at;

  const bool isKnownBleed = (o.dsChannel > 0 && o.dsChannel != o.channel);
  if (!isKnownBleed) {
    const int center = channelToFreqMhz(o.channel);
    for (int df = -10; df <= 10; ++df) {
      int adf = abs(df);
      float rolloff = (adf <= 7) ? (0.25f * adf) : (1.75f + 4.0f * (adf - 7));
      updateSpecBin(center + df, static_cast<float>(o.rssi) - rolloff, o.at, false);
    }
  }

  if (!validUnicast(o.mac)) return;

  WifiDeviceInfo *slot = nullptr;
  WifiDeviceInfo *oldest = nullptr;
  for (auto &d : wifiDevices) {
    if (d.used && memcmp(d.mac, o.mac, 6) == 0) { slot = &d; break; }
    if (!d.used && !slot) slot = &d;
    if (d.used && (!oldest || (int32_t)(d.lastSeen - oldest->lastSeen) < 0)) oldest = &d;
  }
  if (!slot) { slot = oldest; *slot = {}; }
  if (!slot->used) {
    slot->used = true;
    memcpy(slot->mac, o.mac, 6);
    slot->bestRssi = NO_SIGNAL_DBM;
    slot->primaryRssi = NO_SIGNAL_DBM;
    slot->winRssiMin = 127;
    slot->winRssiMax = -127;
    slot->primaryCh = o.dsChannel ? o.dsChannel : o.channel;
  }

  ++slot->totalPkts;
  slot->lastSeq = o.seqNum;
  slot->evidence |= o.evidence;
  if (validUnicast(o.bssid)) memcpy(slot->bssid, o.bssid, 6);
  if (o.ieHash != 0) slot->ieHash = o.ieHash;
  if (o.hasSsid && (!slot->hasSsid || (o.ssidLen > 0 && (!o.ssidFromProbe || slot->ssidFromProbe)))) {
    slot->hasSsid = true;
    slot->ssidFromProbe = o.ssidFromProbe;
    slot->ssidLen = o.ssidLen;
    memcpy(slot->ssid, o.ssid, o.ssidLen);
  }

  const bool probeOnly = (slot->evidence == EV_PROBE);
  bool acceptRssi = false;
  if (o.dsChannel > 0) {
    if (o.channel == o.dsChannel) { slot->primaryCh = o.dsChannel; acceptRssi = true; }
    else ++slot->bleedPkts;
  } else if (probeOnly) {
    slot->primaryCh = o.channel;
    acceptRssi = true;
  } else {
    if (o.channel == slot->primaryCh) acceptRssi = true;
    else if (o.rssi > slot->primaryRssi + 4 || slot->primaryRssi == NO_SIGNAL_DBM) {
      slot->primaryCh = o.channel;
      acceptRssi = true;
    } else ++slot->bleedPkts;
  }

  if (acceptRssi) {
    // Adjacent-channel detections must not refresh an old RSSI sample.
    slot->lastSeen = o.at;
    slot->primaryRssi = o.rssi;
    if (o.rssi > slot->bestRssi) slot->bestRssi = o.rssi;
    if (slot->winPkts == UINT16_MAX) return;
    slot->winRssiSum += o.rssi;
    if (slot->winPkts == 0 || o.rssi < slot->winRssiMin) slot->winRssiMin = o.rssi;
    if (slot->winPkts == 0 || o.rssi > slot->winRssiMax) slot->winRssiMax = o.rssi;
    ++slot->winPkts;
  }
}

static void processCsi(const CsiObs &c) {
  ChannelStats &cs = chStats[c.channel];
  ++cs.csiCount;
  if (c.len / 2 < 64) return;

  float mags[64] = {};
  float activeSum = 0.0f;
  int activeCount = 0;
  for (int idx = 0; idx < 64; ++idx) {
    int k = (idx < 32) ? idx : (idx - 64);
    int ordered = k + 32;
    if (c.firstWordInvalid && idx < 2) { mags[ordered] = 0.0f; continue; }
    int8_t im = c.buf[2 * idx];
    int8_t re = c.buf[2 * idx + 1];
    float amp = sqrtf(static_cast<float>(re) * re + static_cast<float>(im) * im);
    mags[ordered] = amp;
    if (k != 0 && k >= -26 && k <= 26 && amp > 0.5f) { activeSum += amp; ++activeCount; }
  }
  if (activeCount < 8 || activeSum <= 1.0f) return;
  const float meanAmp = activeSum / activeCount;

  const float centerMhz = static_cast<float>(channelToFreqMhz(c.channel));
  float binSum[25] = {};
  int binCnt[25] = {};
  const int baseMhz = channelToFreqMhz(c.channel) - 12;
  for (int k = -26; k <= 26; ++k) {
    if (k == 0) continue;
    float amp = mags[k + 32];
    if (amp < 0.5f) continue;
    float relDb = 20.0f * log10f(amp / meanAmp);
    if (relDb < -18.0f) relDb = -18.0f;
    if (relDb > 12.0f) relDb = 12.0f;
    int fBin = lroundf(centerMhz + k * 0.3125f);
    int relIdx = fBin - baseMhz;
    if (relIdx >= 0 && relIdx < 25) { binSum[relIdx] += (c.rssi + relDb); ++binCnt[relIdx]; }
  }
  for (int i = 0; i < 25; ++i) {
    if (binCnt[i] > 0) updateSpecBin(baseMhz + i, binSum[i] / binCnt[i], c.at, true);
  }
}

static void processBle(const BleObs &b) {
  BleDeviceInfo *slot = nullptr;
  BleDeviceInfo *oldest = nullptr;
  for (auto &d : bleDevices) {
    if (d.used && memcmp(d.mac, b.mac, 6) == 0) { slot = &d; break; }
    if (!d.used && !slot) slot = &d;
    if (d.used && (!oldest || (int32_t)(d.lastSeen - oldest->lastSeen) < 0)) oldest = &d;
  }
  if (!slot) { slot = oldest; *slot = {}; }
  if (!slot->used) {
    slot->used = true;
    memcpy(slot->mac, b.mac, 6);
    strncpy(slot->macStr, b.macStr, sizeof(slot->macStr) - 1);
    slot->bestRssi = NO_SIGNAL_DBM;
    slot->txPower = NO_SIGNAL_DBM;
    slot->winRssiMin = 127;
    slot->winRssiMax = -127;
    slot->companyId = 0xFFFF;
  }
  slot->addrType = b.addrType;
  slot->randSubtype = b.randSubtype;
  slot->rssi = b.rssi;
  if (b.rssi > slot->bestRssi) slot->bestRssi = b.rssi;
  if (b.txPower != NO_SIGNAL_DBM) slot->txPower = b.txPower;
  if (b.companyId != 0xFFFF) slot->companyId = b.companyId;
  if (b.appleType != 0) slot->appleType = b.appleType;
  if (b.serviceUuid != 0) slot->serviceUuid = b.serviceUuid;
  if (b.fpHash != 0) slot->fpHash = b.fpHash;
  if (b.mfgLen > 0) {
    slot->mfgLen = b.mfgLen;
    memcpy(slot->mfgRaw, b.mfgRaw, b.mfgLen);
  }
  if (b.name[0]) strncpy(slot->name, b.name, sizeof(slot->name) - 1);
  ++slot->packets;
  slot->lastSeen = b.at;
  if (slot->winPkts == UINT16_MAX) return;
  slot->winRssiSum += b.rssi;
  if (slot->winPkts == 0 || b.rssi < slot->winRssiMin) slot->winRssiMin = b.rssi;
  if (slot->winPkts == 0 || b.rssi > slot->winRssiMax) slot->winRssiMax = b.rssi;
  ++slot->winPkts;
}

// ---- NMEA-0183 Parser ----
static int splitCsv(char *str, char *fields[], int maxFields) {
  int n = 0;
  char *p = str;
  while (n < maxFields) {
    fields[n++] = p;
    char *comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
  }
  return n;
}

static bool parseNmeaCoord(const char *val, const char *hemi, bool latitude, double &outDeg) {
  if (!val || !hemi || !*hemi || hemi[1]) return false;
  if (!strchr(latitude ? "NS" : "EW", *hemi)) return false;
  const size_t digits = strspn(val, "0123456789");
  if (digits != (latitude ? 4u : 5u)) return false;
  if (val[digits] && (val[digits] != '.' || !val[digits + 1] ||
      strspn(val + digits + 1, "0123456789") != strlen(val + digits + 1))) return false;
  const double raw = atof(val);
  const int deg = int(raw / 100);
  const double mins = raw - deg * 100;
  const double dec = deg + mins / 60;
  if (mins >= 60 || dec > (latitude ? 90 : 180)) return false;
  outDeg = (*hemi == 'S' || *hemi == 'W') ? -dec : dec;
  return true;
}

static void invalidateFix() {
  gnss.hasFix = gnss.hasLatLon = gnss.rmcValid = false;
  gnss.altM = gnss.speedKmh = gnss.courseDeg = NAN;
  gnss.hdop = gnss.pdop = gnss.vdop = NAN;
  gnss.satsUsed = gnss.fixQuality = 0;
  gnss.fixMode = 1;
}

static void upsertSat(const char *talker, uint16_t prn, int16_t elev, int16_t azim, int16_t snr, uint32_t now) {
  if (prn == 0) return;
  SatInfo *slot = nullptr;
  SatInfo *oldest = nullptr;
  for (auto &s : sats) {
    if (s.used && s.prn == prn && s.talker[0] == talker[0] && s.talker[1] == talker[1]) { slot = &s; break; }
    if (!s.used && !slot) slot = &s;
    if (s.used && (!oldest || (int32_t)(s.updatedAt - oldest->updatedAt) < 0)) oldest = &s;
  }
  if (!slot) slot = oldest;
  slot->used = true;
  slot->talker[0] = talker[0]; slot->talker[1] = talker[1]; slot->talker[2] = '\0';
  slot->prn = prn; slot->elev = elev; slot->azim = azim; slot->snr = snr; slot->updatedAt = now;
}

static bool validateNmeaChecksum(const char *line) {
  if (line[0] != '$') return false;
  const char *star = strchr(line, '*');
  if (!star || strlen(star + 1) != 2 || strspn(star + 1, "0123456789ABCDEFabcdef") != 2) return false;
  uint8_t cs = 0;
  for (const char *p = line + 1; p < star; ++p) cs ^= static_cast<uint8_t>(*p);
  char hex[3] = {star[1], star[2], '\0'};
  char *end = nullptr;
  unsigned long expected = strtoul(hex, &end, 16);
  return end && *end == '\0' && cs == static_cast<uint8_t>(expected);
}

static void parseNmeaSentence(const char *rawLine) {
  const uint32_t now = millis();
  if (!validateNmeaChecksum(rawLine)) { ++gnss.nmeaBadCs; return; }
  ++gnss.nmeaOk;
  gnss.lastSentenceMs = now;

  if (streamNmea && (now - lastNmeaEmitMs >= 160)) {
    lastNmeaEmitMs = now;
    Serial.print("{\"kind\":\"nmea\",\"raw\":");
    printJsonEscaped(rawLine);
    Serial.println("}");
  }

  char work[160];
  const char *star = strchr(rawLine, '*');
  size_t len = star ? static_cast<size_t>(star - rawLine - 1) : strlen(rawLine + 1);
  if (len >= sizeof(work)) len = sizeof(work) - 1;
  memcpy(work, rawLine + 1, len);
  work[len] = '\0';

  char *f[24];
  int nf = splitCsv(work, f, 24);
  if (nf < 2 || strlen(f[0]) != 5 || strspn(f[0], "ABCDEFGHIJKLMNOPQRSTUVWXYZ") != 5) return;
  const char *talker = f[0];
  const char *type = f[0] + 2;

  if (strcmp(type, "GGA") == 0 && nf >= 10) {
    strncpy(gnss.utcTime, f[1], sizeof(gnss.utcTime) - 1);
    double lat = 0, lon = 0;
    bool okLat = parseNmeaCoord(f[2], f[3], true, lat);
    bool okLon = parseNmeaCoord(f[4], f[5], false, lon);
    gnss.fixQuality = static_cast<uint8_t>(atoi(f[6]));
    gnss.satsUsed = static_cast<uint8_t>(atoi(f[7]));
    gnss.hdop = f[8][0] ? atof(f[8]) : NAN;
    gnss.altM = f[9][0] ? atof(f[9]) : NAN;
    gnss.lastGgaMs = now;
    if (gnss.fixQuality > 0 && gnss.fixQuality <= 5 && okLat && okLon) {
      gnss.lat = lat; gnss.lon = lon; gnss.hasLatLon = true; gnss.hasFix = true;
      gnss.lastFixMs = now;
    } else invalidateFix();
  } else if (strcmp(type, "RMC") == 0 && nf >= 10) {
    strncpy(gnss.utcTime, f[1], sizeof(gnss.utcTime) - 1);
    gnss.rmcValid = !strcmp(f[2], "A");
    double lat = 0, lon = 0;
    bool okLat = parseNmeaCoord(f[3], f[4], true, lat);
    bool okLon = parseNmeaCoord(f[5], f[6], false, lon);
    gnss.speedKmh = f[7][0] ? atof(f[7]) * 1.852f : NAN;
    gnss.lastRmcMs = now;
    gnss.courseDeg = f[8][0] ? atof(f[8]) : NAN;
    if (f[9][0]) strncpy(gnss.utcDate, f[9], sizeof(gnss.utcDate) - 1);
    if (gnss.rmcValid && okLat && okLon) {
      gnss.lat = lat; gnss.lon = lon; gnss.hasLatLon = true; gnss.hasFix = true;
      gnss.lastFixMs = now;
    } else invalidateFix();
  } else if (strcmp(type, "GSA") == 0 && nf >= 18) {
    if (f[2][0]) gnss.fixMode = static_cast<uint8_t>(atoi(f[2]));
    if (f[15][0]) gnss.pdop = atof(f[15]);
    if (f[16][0]) gnss.hdop = atof(f[16]);
    if (f[17][0]) gnss.vdop = atof(f[17]);
  } else if (strcmp(type, "GSV") == 0 && nf >= 8) {
    for (int i = 4; i + 3 < nf; i += 4) {
      if (!f[i][0]) continue;
      uint16_t prn = static_cast<uint16_t>(atoi(f[i]));
      int16_t elev = f[i + 1][0] ? static_cast<int16_t>(atoi(f[i + 1])) : -1;
      int16_t azim = f[i + 2][0] ? static_cast<int16_t>(atoi(f[i + 2])) : -1;
      int16_t snr = f[i + 3][0] ? static_cast<int16_t>(atoi(f[i + 3])) : -1;
      upsertSat(talker, prn, elev, azim, snr, now);
    }
  }
}

static void checkGnssAutoBaud() {
  const uint32_t now = millis();
  if (gnss.nmeaOk > 0) return;
  if (gnssAutoBaudCheckMs == 0) {
    gnssAutoBaudCheckMs = now;
    gnssBytesAtLastCheck = gnss.uartBytes;
    return;
  }
  if (now - gnssAutoBaudCheckMs >= 3000) {
    uint32_t delta = gnss.uartBytes - gnssBytesAtLastCheck;
    gnssAutoBaudCheckMs = now;
    gnssBytesAtLastCheck = gnss.uartBytes;
    if (delta > 120) {
      gnss.baud = (gnss.baud == 9600) ? 115200 : 9600;
      GnssSerial.updateBaudRate(gnss.baud);
      nmeaLineLen = 0;
    }
  }
}

static void pollGnssUart() {
  uint32_t budget = 512;
  while (GnssSerial.available() && budget--) {
    int ch = GnssSerial.read();
    if (ch < 0) break;
    ++gnss.uartBytes;
    gnss.lastByteMs = millis();
    char c = static_cast<char>(ch);
    if (c == '$') { nmeaLineLen = 0; nmeaLineBuf[nmeaLineLen++] = c; }
    else if (c == '\r' || c == '\n') {
      if (nmeaLineLen > 6 && nmeaLineBuf[0] == '$') {
        nmeaLineBuf[nmeaLineLen] = '\0';
        parseNmeaSentence(nmeaLineBuf);
      }
      nmeaLineLen = 0;
    } else if (nmeaLineLen) {
      if (c < 32 || c > 126 || nmeaLineLen >= sizeof(nmeaLineBuf) - 1) nmeaLineLen = 0;
      else nmeaLineBuf[nmeaLineLen++] = c;
    }
  }
  checkGnssAutoBaud();
  const uint32_t now = millis();
  if (gnss.hasFix && now - gnss.lastFixMs >= 5000) invalidateFix();
  if (now - gnss.lastGgaMs >= 5000) { gnss.altM = gnss.hdop = NAN; gnss.satsUsed = gnss.fixQuality = 0; }
  if (now - gnss.lastRmcMs >= 5000) { gnss.speedKmh = gnss.courseDeg = NAN; gnss.rmcValid = false; }
}

// ---- JSON Emitters ----
static void emitHello() {
  Serial.printf("{\"kind\":\"hello\",\"firmware\":\"sar-3\",\"role\":\"drone\","
                "\"csi_enabled\":%s,\"ble_enabled\":%s,\"gnss_baud\":%lu}\n",
                csiEnabled ? "true" : "false", bleEnabled ? "true" : "false",
                (unsigned long)gnss.baud);
}

static void emitLoraStatus() {
  Serial.printf("{\"kind\":\"lora\",\"role\":\"drone\",\"firmware\":\"sar-3\","
                "\"mode\":\"%s\",\"init_code\":%d,\"tx_count\":%lu,\"attempts\":%lu,"
                "\"freq_hz\":%lu,\"bw_hz\":%lu,\"sf\":%u,\"cr\":%u,\"power_dbm\":%d}\n",
                telemetry.state(), radioCode, (unsigned long)telemetry.sent(),
                (unsigned long)telemetry.attempts(), (unsigned long)sar::kFrequencyHz,
                (unsigned long)sar::kBandwidthHz, sar::kSf, sar::kCr, sar::kPowerDbm);
}

static void emitRfSpectrum() {
  const uint32_t now = millis();
  const float avgNoise = meanNoise();

  Serial.printf("{\"kind\":\"rf\",\"uptime_ms\":%lu,\"channel\":%u,\"freq_mhz\":%d,\"hopping\":%s,\"paused\":%s,\"csi_enabled\":%s,\"ble_enabled\":%s,\"total_packets\":%lu,\"total_csi\":%lu,\"total_ble\":%lu,\"wifi_dropped\":%lu,\"ble_dropped\":%lu,\"csi_dropped\":%lu,\"noise_floor_dbm\":%.1f,\"bins_dbm\":[",
                (unsigned long)now, currentChannel, channelToFreqMhz(currentChannel),
                hopping ? "true" : "false", paused ? "true" : "false",
                csiEnabled ? "true" : "false", bleEnabled ? "true" : "false",
                (unsigned long)totalPackets, (unsigned long)totalCsiFrames, (unsigned long)totalBlePackets,
                (unsigned long)pktDropped, (unsigned long)bleDropped, (unsigned long)csiDropped, avgNoise);
  for (int i = 0; i < SPEC_BINS; ++i) {
    if (i > 0) Serial.print(',');
    SpectrumBin &b = specBins[i];
    if (b.updatedAt > 0 && now - b.updatedAt <= 4500) {
      float age = (now - b.updatedAt) / 1000.0f;
      float val = b.dbm;
      if (age > 1.5f) val = val + min(1.0f, (age - 1.5f) / 3.0f) * (avgNoise - val);
      Serial.print(val, 1);
    } else Serial.print("null");
  }
  Serial.println("]}");
}

static void emitGnss() {
  const uint32_t now = millis();
  int visibleCount = 0;
  for (auto &s : sats) {
    if (s.used && now - s.updatedAt > 8000) s.used = false;
    if (s.used) ++visibleCount;
  }
  Serial.printf("{\"kind\":\"gnss\",\"uptime_ms\":%lu,\"baud\":%lu,\"uart_bytes\":%lu,\"nmea_ok\":%lu,\"nmea_bad_cs\":%lu,\"has_fix\":%s,\"fix_quality\":%u,\"fix_mode\":%u,\"sats_used\":%u,\"sats_visible\":%d,\"lat\":",
                (unsigned long)now, (unsigned long)gnss.baud, (unsigned long)gnss.uartBytes,
                (unsigned long)gnss.nmeaOk, (unsigned long)gnss.nmeaBadCs,
                gnss.hasFix ? "true" : "false", gnss.fixQuality, gnss.fixMode, gnss.satsUsed, visibleCount);
  printDoubleOrNull(gnss.hasLatLon, gnss.lat, 7);
  Serial.print(",\"lon\":"); printDoubleOrNull(gnss.hasLatLon, gnss.lon, 7);
  Serial.print(",\"alt_m\":"); printFloatOrNull(gnss.altM, 1);
  Serial.print(",\"speed_kmh\":"); printFloatOrNull(gnss.speedKmh, 2);
  Serial.print(",\"hdop\":"); printFloatOrNull(gnss.hdop, 2);
  Serial.print(",\"utc_time\":"); printJsonEscaped(gnss.utcTime);
  Serial.print(",\"utc_date\":"); printJsonEscaped(gnss.utcDate);
  Serial.print(",\"sats\":[");
  bool first = true;
  for (const auto &s : sats) {
    if (!s.used) continue;
    if (!first) Serial.print(',');
    first = false;
    Serial.printf("{\"sys\":\"%s\",\"prn\":%u,\"elev\":%d,\"azim\":%d,\"snr\":%d}", s.talker, s.prn, s.elev, s.azim, s.snr);
  }
  Serial.println("]}");
}

static const char *classifyWifiCategory(uint8_t ev) {
  if (ev & (EV_BEACON | EV_FROM_DS)) return "router";
  if (ev & (EV_TO_DS | EV_ASSOC)) return "client";
  if (ev & EV_PROBE) return "probe";
  if (ev & EV_DIRECT) return "direct";
  return "other";
}

static void emitWifiDevices() {
  const uint32_t now = millis();
  Serial.print("{\"kind\":\"devices\",\"list\":[");
  bool first = true;
  for (auto &d : wifiDevices) {
    if (!d.used || now - d.lastSeen > 15000 || d.primaryRssi == NO_SIGNAL_DBM) continue;
    if (!first) Serial.print(',');
    first = false;
    bool localMac = (d.mac[0] & 2) != 0;
    Serial.print("{\"proto\":\"wifi\",\"category\":\""); Serial.print(classifyWifiCategory(d.evidence));
    Serial.print("\",\"mac\":\""); printMac(d.mac);
    Serial.printf("\",\"ch\":%u,\"freq_mhz\":%d,\"rssi\":%d,\"best_rssi\":%d,\"packets\":%lu,\"probe\":%s,\"local_mac\":%s,\"seq\":%u,\"fp\":",
                  d.primaryCh, channelToFreqMhz(d.primaryCh), d.primaryRssi, d.bestRssi,
                  (unsigned long)d.totalPkts, (d.evidence & EV_PROBE) ? "true" : "false",
                  localMac ? "true" : "false", d.lastSeq);
    if (d.ieHash != 0) Serial.printf("\"W-%04X\"", static_cast<unsigned int>(d.ieHash & 0xFFFF));
    else Serial.print("null");
    Serial.print(",\"ssid\":");
    if (d.hasSsid && d.ssidLen > 0) {
      char s[33]; memcpy(s, d.ssid, d.ssidLen); s[d.ssidLen] = '\0'; printJsonEscaped(s);
    } else Serial.print("null");
    Serial.print('}');
  }
  Serial.println("]}");
}

static void emitBleDevices() {
  const uint32_t now = millis();
  Serial.print("{\"kind\":\"ble\",\"list\":[");
  bool first = true;
  for (auto &d : bleDevices) {
    if (!d.used || now - d.lastSeen > 15000) continue;
    if (!first) Serial.print(',');
    first = false;
    const char *atStr = (d.addrType == 0) ? "public" : (d.randSubtype == 1) ? "static" : (d.randSubtype == 2) ? "rpa" : "nrpa";
    Serial.printf("{\"proto\":\"ble\",\"mac\":\"%s\",\"addr_type\":\"%s\",\"rssi\":%d,\"best_rssi\":%d,\"packets\":%lu,\"tx_power\":",
                  d.macStr, atStr, d.rssi, d.bestRssi, (unsigned long)d.packets);
    if (d.txPower != NO_SIGNAL_DBM) Serial.print(d.txPower); else Serial.print("null");
    Serial.print(",\"company_id\":"); if (d.companyId != 0xFFFF) Serial.print(d.companyId); else Serial.print("null");
    Serial.print(",\"apple_type\":"); if (d.appleType != 0) Serial.print(d.appleType); else Serial.print("null");
    Serial.printf(",\"fp\":\"B-%04X\",\"name\":", static_cast<unsigned int>(d.fpHash & 0xFFFF));
    if (d.name[0]) printJsonEscaped(d.name); else Serial.print("null");
    Serial.print('}');
  }
  Serial.println("]}");
}

// ---- Flash Log USB Commands (LOG STATUS / LIST / DUMP) ----
static void printBase64(const uint8_t *data, size_t len) {
  static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  for (size_t i = 0; i < len; i += 3) {
    uint32_t v = static_cast<uint32_t>(data[i]) << 16;
    if (i + 1 < len) v |= static_cast<uint32_t>(data[i + 1]) << 8;
    if (i + 2 < len) v |= static_cast<uint32_t>(data[i + 2]);
    Serial.print(B64[(v >> 18) & 63]);
    Serial.print(B64[(v >> 12) & 63]);
    Serial.print((i + 1 < len) ? B64[(v >> 6) & 63] : '=');
    Serial.print((i + 2 < len) ? B64[v & 63] : '=');
  }
}

static void handleLogCommand(const char *sub) {
  if (!flog.mounted && strcmp(sub, "OFF") && strcmp(sub, "ON") && strcmp(sub, "STATUS")) {
    Serial.println("{\"kind\":\"error\",\"message\":\"LittleFS not mounted\"}");
    return;
  }
  flashFlushBuffer();

  if (!strcmp(sub, "STATUS")) {
    Serial.printf("{\"kind\":\"log_status\",\"mounted\":%s,\"enabled\":%s,\"active\":\"%s\",\"used_bytes\":%lu,\"total_bytes\":%lu,\"recs\":%lu,\"written\":%lu}\n",
                  flog.mounted ? "true" : "false",
                  flog.enabled ? "true" : "false", flog.activePath,
                  (unsigned long)flog.fsUsedBytes, (unsigned long)flog.fsTotalBytes,
                  (unsigned long)flog.totalRecs, (unsigned long)flog.totalBytesWritten);
  } else if (!strcmp(sub, "LIST")) {
    Serial.print("{\"kind\":\"log_list\",\"files\":[");
    File root = LittleFS.open("/");
    bool first = true;
    if (root) {
      File e = root.openNextFile();
      while (e) {
        const char *nm = e.name();
        const char *base = (nm[0] == '/') ? nm + 1 : nm;
        if (logName(base)) {
          if (!first) Serial.print(',');
          first = false;
          Serial.printf("{\"path\":\"/%s\",\"size\":%lu}", base, (unsigned long)e.size());
        }
        e.close();
        e = root.openNextFile();
      }
      root.close();
    }
    Serial.printf("],\"used_bytes\":%lu,\"total_bytes\":%lu}\n",
                  (unsigned long)flog.fsUsedBytes, (unsigned long)flog.fsTotalBytes);
  } else if (!strcmp(sub, "DUMP") || !strncmp(sub, "DUMP /log_", 10)) {
    const char *reqPath = (sub[4] == ' ' && sub[5] != '\0') ? (sub + 5) : nullptr;
    File root = LittleFS.open("/");
    if (!root) return;
    File e = root.openNextFile();
    while (e) {
      const char *nm = e.name();
      const char *base = (nm[0] == '/') ? nm + 1 : nm;
      char full[32];
      snprintf(full, sizeof(full), "/%s", base);
      if (logName(base) && (!reqPath || !strcmp(reqPath, full))) {
        uint8_t chunk[384];
        size_t offset = 0;
        while (e.available()) {
          size_t rd = e.read(chunk, sizeof(chunk));
          if (rd == 0) break;
          Serial.printf("{\"kind\":\"log_chunk\",\"path\":\"%s\",\"offset\":%lu,\"b64\":\"",
                        full, (unsigned long)offset);
          printBase64(chunk, rd);
          Serial.println("\"}");
          offset += rd;
          yield();
        }
      }
      e.close();
      e = root.openNextFile();
    }
    root.close();
    Serial.println("{\"kind\":\"log_done\"}");
  } else if (!strcmp(sub, "ON")) {
    flog.enabled = true;
    Serial.println("{\"kind\":\"log_status\",\"enabled\":true}");
  } else if (!strcmp(sub, "OFF")) {
    flog.enabled = false;
    flashFlushBuffer();
    Serial.println("{\"kind\":\"log_status\",\"enabled\":false}");
  }
}

// ---- USB Commands ----
static void runCommand(const char *cmd) {
  esp_err_t res = ESP_OK;
  if (!strcmp(cmd, "SD STATUS")) { flashFlushBuffer(); emitStorageStatus(); return; }
  if (!strncmp(cmd, "LOG ", 4)) {
    if (telemetry.armed() && !strncmp(cmd + 4, "DUMP", 4)) {
      Serial.println("{\"kind\":\"error\",\"message\":\"Disarm before reading logs\"}");
      return;
    }
    handleLogCommand(cmd + 4);
    return;
  }
  if (!strncmp(cmd, "LORA ", 5)) {
    if (strcmp(cmd, "LORA STATUS") && !telemetry.command(cmd))
      Serial.println("{\"kind\":\"error\",\"message\":\"LoRa command refused\"}");
    emitLoraStatus();
    return;
  }
  if (!strcmp(cmd, "HOP")) { hopping = true; lastHopMs = millis(); }
  else if (!strncmp(cmd, "CH ", 3)) {
    long req = strtol(cmd + 3, nullptr, 10);
    if (req >= 1 && req <= LAST_CHANNEL) {
      res = esp_wifi_set_channel(static_cast<uint8_t>(req), WIFI_SECOND_CHAN_NONE);
      if (res == ESP_OK) { currentChannel = static_cast<uint8_t>(req); hopping = false; }
    }
  } else if (!strcmp(cmd, "PAUSE")) {
    res = esp_wifi_set_promiscuous(false);
    if (res == ESP_OK) paused = true;
  } else if (!strcmp(cmd, "RESUME")) {
    res = esp_wifi_set_promiscuous(true);
    if (res == ESP_OK) paused = false;
  } else if (!strncmp(cmd, "BAUD ", 5)) {
    long b = strtol(cmd + 5, nullptr, 10);
    if (b == 9600 || b == 38400 || b == 57600 || b == 115200 || b == 230400) {
      gnss.baud = static_cast<uint32_t>(b);
      GnssSerial.updateBaudRate(gnss.baud);
      emitHello(); emitGnss(); return;
    }
  } else if (!strncmp(cmd, "DWELL ", 6)) {
    long ms = strtol(cmd + 6, nullptr, 10);
    if (ms >= 50 && ms <= 500) { dwellMs = static_cast<uint32_t>(ms); emitRfSpectrum(); return; }
  } else if (!strcmp(cmd, "NMEA ON")) { streamNmea = true; }
  else if (!strcmp(cmd, "DETAIL ON")) { streamDetails = true; }
  else if (!strcmp(cmd, "DETAIL OFF")) { streamDetails = false; }
  else if (!strcmp(cmd, "NMEA OFF")) { streamNmea = false; }
  else if (!strcmp(cmd, "STATUS")) { emitHello(); emitLoraStatus(); emitGnss(); emitStorageStatus(); }
  emitRfSpectrum();
}

static bool initWifiAndCsi() {
  ESP_ERROR_CHECK(esp_netif_init());
  esp_err_t ev = esp_event_loop_create_default();
  if (ev != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(ev);

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));

  wifi_country_t country = {"FI", 1, LAST_CHANNEL, 20, WIFI_COUNTRY_POLICY_MANUAL};
  ESP_ERROR_CHECK(esp_wifi_set_country(&country));
  ESP_ERROR_CHECK(esp_wifi_start());

  wifi_promiscuous_filter_t filter = {};
  filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA;
  ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));
  ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(receivePacket));
  ESP_ERROR_CHECK(esp_wifi_set_channel(currentChannel, WIFI_SECOND_CHAN_NONE));
  ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

  wifi_csi_config_t csiCfg = {};
  csiCfg.lltf_en = true;
  csiCfg.channel_filter_en = true;
  esp_err_t c1 = esp_wifi_set_csi_config(&csiCfg);
  esp_err_t c2 = (c1 == ESP_OK) ? esp_wifi_set_csi_rx_cb(receiveCsi, nullptr) : c1;
  esp_err_t c3 = (c2 == ESP_OK) ? esp_wifi_set_csi(true) : c2;
  return (c3 == ESP_OK);
}

static bool initBlePassive() {
  if (!NimBLEDevice::init("")) return false;
  NimBLEScan *scan = NimBLEDevice::getScan();
  if (!scan) return false;
  scan->setScanCallbacks(&bleCallbacks, true);
  scan->setActiveScan(false);
  scan->setInterval(80);
  scan->setWindow(40);
  scan->setMaxResults(0);
  return scan->start(0, false);
}

void setup() {
  sar::holdRadioInReset();
  Serial.begin(115200);

  pktQueue = xQueueCreate(PKT_QUEUE_LEN, sizeof(PktObs));
  csiQueue = xQueueCreate(CSI_QUEUE_LEN, sizeof(CsiObs));
  bleQueue = xQueueCreate(BLE_QUEUE_LEN, sizeof(BleObs));

  if (!pktQueue || !csiQueue || !bleQueue) {
    for (;;) {
      Serial.println("{\"kind\":\"error\",\"message\":\"Queue allocation failed, radio held in reset\"}");
      delay(1000);
    }
  }
  initFlashLogger();
  const bool spiReady = initSharedSpi();
  baroBusReady = Wire.begin(BARO_SDA_PIN, BARO_SCL_PIN, 100000);
  if (baroBusReady) {
    Wire.setTimeOut(20);
    barometer.begin();
    baroLastProbeMs = millis();
  }

  GnssSerial.setRxBufferSize(2048);
  GnssSerial.begin(gnss.baud, SERIAL_8N1, GNSS_RX_PIN, GNSS_TX_PIN);

  if (spiReady) radioCode = radio.configure();
  telemetry.begin(radioCode == RADIOLIB_ERR_NONE);
  csiEnabled = initWifiAndCsi();
  bleEnabled = initBlePassive();
  sessionId = esp_random() & 0xFFFFFFu;

  emitHello();
  emitStorageStatus();
  emitLoraStatus();
  emitGnss();
  emitRfSpectrum();

  uint32_t now = millis();
  lastHopMs = lastRfEmitMs = lastGnssEmitMs = lastDevEmitMs = lastBleEmitMs = lastLoraEmitMs = now;
}

void loop() {
  if (!Serial) commands.reset();
  else for (int i = 0; i < 128 && Serial.available(); ++i) {
    const char *cmd = commands.push(Serial.read());
    if (cmd) runCommand(cmd);
  }
  pollGnssUart();
  telemetry.poll(snapshot);
  pollBarometer();

  const uint32_t began = millis();
  PktObs po;
  while (xQueueReceive(pktQueue, &po, 0) == pdTRUE) {
    processPacket(po);
    if (millis() - began >= 10) break;
  }
  CsiObs co;
  while (xQueueReceive(csiQueue, &co, 0) == pdTRUE) {
    processCsi(co);
    if (millis() - began >= 16) break;
  }
  BleObs bo;
  while (xQueueReceive(bleQueue, &bo, 0) == pdTRUE) {
    processBle(bo);
    if (millis() - began >= 22) break;
  }

  const uint32_t now = millis();
  if (hopping && !paused && now - lastHopMs >= dwellMs) {
    uint8_t next = currentChannel >= LAST_CHANNEL ? 1 : currentChannel + 1;
    if (esp_wifi_set_channel(next, WIFI_SECOND_CHAN_NONE) == ESP_OK) currentChannel = next;
    lastHopMs = now;
  }

  tickFlashBlackBox();

  if (!Serial) { streamDetails = streamNmea = false; delay(1); return; }
  if (now - lastRfEmitMs >= 500) { emitRfSpectrum(); lastRfEmitMs = now; }
  if (now - lastGnssEmitMs >= 1000) { emitGnss(); lastGnssEmitMs = now; }
  if (now - lastLoraEmitMs >= 1000) { emitLoraStatus(); emitStorageStatus(); lastLoraEmitMs = now; }
  if (streamDetails && now - lastDevEmitMs >= 1000) { emitWifiDevices(); lastDevEmitMs = now; }
  if (streamDetails && now - lastBleEmitMs >= 1000) { emitBleDevices(); lastBleEmitMs = now; }

  delay(1);
}
