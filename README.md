# SAR survey logger

Two Seeed XIAO ESP32S3 boards with Wio-SX1262 radios. The drone records GNSS, passive Wi-Fi and BLE observations, Wi-Fi CSI summaries and BMP280 pressure. The ground station only receives telemetry. Both expose newline-delimited JSON over USB at 115200 baud.

## Connections

Plug each Wio into its board-to-board connector. Fit the correct antennas before power-up. Use 3.3 V and a common ground for the drone peripherals.

| Drone peripheral | XIAO pins |
| --- | --- |
| Seeed L76K, separate four-wire connection | TX to D7, RX to D6 |
| DFRobot BMP280, I²C address 0x76 or 0x77 | SDA to D4, SCL to D5 |
| Adafruit 3 V microSD breakout in SPI mode | CLK to D8, SO to D9, SI to D10, CS to D3 |

The card and Wio share SPI with separate chip selects. Insert a FAT32 card before power-up. Flash logs rotate automatically. Each boot creates a new card directory if the card is available. Pressure and temperature stay on the logger and its USB output. Telemetry altitude comes from GNSS.

## Build offline

Use Arduino CLI with ESP32 core 3.3.6, RadioLib 8.0.0 and NimBLE-Arduino 2.5.0. Build each sketch from the repository root with its supplied partition table.

```sh
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3:CDCOnBoot=default,USBMode=hwcdc,PSRAM=opi --library libraries/SarRadio firmware/receiver
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32S3:CDCOnBoot=default,USBMode=hwcdc,PSRAM=opi --library libraries/SarRadio firmware/drone
```

## Radio

LoRa starts **off** on every drone boot. The logger works independently. Use `LORA STATUS` over USB to check the state. Only after confirming the applicable rules and installed antenna, `LORA ARM FI` enables a single 30-minute session. `LORA OFF` stops it. A radio fault disables transmission until restart.

The [Finnish SRD profile](https://www.finlex.fi/en/authorities/regulations/traficom-viestinta/2026/4) uses 869.525 MHz, 62.5 kHz bandwidth, SF10, CR 4/6, LDRO, CRC and a nominal +14 dBm output. Under section 10.1 the limits for this band are 500 mW ERP and 10% duty cycle when using duty-cycle control. Verify antenna gain, losses, tolerances and actual emissions on the assembled equipment.

A 39-byte status takes 1.315 seconds on air. The SX1262 timeout is 1.6 seconds. A 30-second quiet interval follows arming and every completed frame. Even counting two seconds per attempt and a frame crossing the window boundary, the firmware budgets at most 242 seconds per hour. Account for any earlier use of the transmitter.

## Local data

Telemetry is **unencrypted** and includes the drone position when available. It carries counts and strongest `SAR-` beacon levels, with no device names or MAC addresses. Local logs contain positions and nearby device identifiers. Use authorized test beacons and keep recordings and derived files private.

Send `SD STATUS` to check storage and `LOG OFF` to flush and stop recording before powering down. Remove the card with power disconnected. Use Python 3.10+ and new output files outside the repository. Replace the example arguments with your private paths and beacon name.

```sh
python tools/flight_log.py --from-dir SESSION --out FLIGHT.jsonl --pressure-csv PRESSURE.csv
python tools/locate.py FLIGHT.jsonl --protocol ble --beacon NAME
```

The position estimate fits a stationary beacon using signal strength, GNSS fixes and a grid of candidate locations. Use `--protocol wifi` for Wi-Fi and `--session` to select one boot from a combined flash export. Terrain, obstructions and sparse measurements can shift the estimate.
