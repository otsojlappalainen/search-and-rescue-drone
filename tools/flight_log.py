"""Convert one local recording to JSON Lines and optional pressure CSV. Python 3.10+."""
import argparse
import csv
from contextlib import ExitStack
import json
from pathlib import Path
import re
import struct
import sys

GNSS, SPECTRUM, WIFI, BLE, BARO = 0x11, 0x02, 0x13, 0x14, 0x15
TALKERS = ("GP", "GL", "GA", "GB", "GQ", "GN")


def crc8_calc(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) & 255) ^ (7 if crc & 128 else 0)
    return crc


def scaled(value, factor):
    return value / factor if value != 65535 else None


def parse_gnss(p):
    (ms, flags, lat, lon, alt, speed, course, hdop, pdop, vdop, age,
     used, visible, utc, date, n) = struct.unpack_from("<IBiihHHHHHHBBIIB", p)
    if len(p) != 38 + 5 * n:
        raise ValueError("Invalid satellite count")
    sats = [dict(sys=TALKERS[t] if t < len(TALKERS) else "GN", prn=prn, snr=snr,
                 elev=elev, azim=-1 if az == 255 else az * 2)
            for t, prn, snr, elev, az in struct.iter_unpack("<BBBbB", p[38:])]
    fix = flags & 3 == 3 and abs(lat) <= 900000000 and abs(lon) <= 1800000000
    return dict(kind="gnss", uptime_ms=ms, has_fix=fix, fix_mode=(flags >> 2) & 7,
                fix_quality=flags >> 5, sats_used=used, sats_visible=visible, sats=sats,
                lat=lat / 1e7 if fix else None, lon=lon / 1e7 if fix else None,
                alt_m=alt / 10 if fix and alt != -32768 else None,
                speed_kmh=scaled(speed, 100), course_deg=scaled(course, 10),
                hdop=scaled(hdop, 100), pdop=scaled(pdop, 100), vdop=scaled(vdop, 100),
                fix_age_ms=age if age != 65535 else None, utc_time=f"{utc:06d}",
                utc_date=f"{date:06d}" if date else "")


def parse_devices(kind, p):
    ms, count = struct.unpack_from("<IB", p)
    pos = 5
    observations = []
    for _ in range(count):
        mac = p[pos:pos + 6].hex(":").upper()
        if kind == WIFI:
            bssid = p[pos + 6:pos + 12]
            (flags, ev, ch, last, mean, low, high, best, n, age, ie, seq, length) = \
                struct.unpack_from("<BBBbbbbbHHIHB", p, pos + 12)
            pos += 31
            if length > 32:
                raise ValueError("Invalid SSID length")
            item = dict(proto="wifi", bssid=bssid.hex(":").upper() if any(bssid) else None,
                        ch=ch, flags=flags, evidence=ev, seq=seq, ie_hash=ie)
            label = "ssid"
        else:
            (address, last, mean, low, high, best, power, n, age, company,
             subtype, service, fp, size) = struct.unpack_from("<BbbbbbbHHHBHIB", p, pos + 6)
            pos += 27
            if size > 16 or pos + size >= len(p):
                raise ValueError("Invalid manufacturer data length")
            data = p[pos:pos + size]
            length = p[pos + size]
            pos += size + 1
            if length > 24:
                raise ValueError("Invalid BLE name length")
            item = dict(proto="ble", addr_type=address, tx_power=None if power == -127 else power,
                        company_id=None if company == 65535 else company, apple_type=subtype or None,
                        service_uuid=service or None, fp32=fp, mfg_hex=data.hex().upper() or None)
            label = "name"
        item[label] = p[pos:pos + length].decode("utf-8", "replace") or None
        pos += length
        item.update(mac=mac, rssi=mean, rssi_last=last, rssi_min=low, rssi_max=high,
                    best_rssi=best, win_pkts=n, obs_age_ms=age)
        observations.append(item)
    if pos != len(p):
        raise ValueError("Invalid batch size")
    return dict(kind="devices" if kind == WIFI else "ble", uptime_ms=ms, list=observations)


def parse(kind, p):
    if kind == GNSS:
        return parse_gnss(p)
    if kind == BARO:
        ms, pa, centi = struct.unpack("<IIh", p)
        return dict(kind="baro", uptime_ms=ms, pressure_pa=pa, pressure_hpa=pa / 100,
                    temperature_c=centi / 100)
    if kind == SPECTRUM:
        ms, ch, noise, wifi, csi, ble, *bins = struct.unpack("<IBhIII85b", p)
        return dict(kind="rf", uptime_ms=ms, channel=ch, noise_floor_dbm=noise / 10,
                    total_packets=wifi, total_csi=csi, total_ble=ble,
                    bins_dbm=[None if x == -127 else x for x in bins])
    if kind in (WIFI, BLE):
        return parse_devices(kind, p)
    raise ValueError("Unknown record type")


def decode_records(raw):
    """Resynchronize after a damaged frame. Never invent missing samples."""
    records = []
    stats = dict(crc_bad=0, malformed=0, skipped_bytes=len(raw), baro=0)
    pos = 0
    while (start := raw.find(b"\xa5\x5a", pos)) >= 0 and start + 6 <= len(raw):
        kind, size = struct.unpack_from("<BH", raw, start + 2)
        end = start + size + 6
        pos = start + 2
        if not 0 < size <= 1024 or end > len(raw):
            continue
        if crc8_calc(raw[start + 2:end - 1]) != raw[end - 1]:
            stats["crc_bad"] += 1
            continue
        pos = end
        try:
            record = parse(kind, raw[start + 5:end - 1])
        except (ValueError, struct.error):
            stats["malformed"] += 1
            continue
        records.append(record)
        stats["skipped_bytes"] -= size + 6
        stats["baro"] += kind == BARO
    return records, stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--from-dir", type=Path, required=True, help="One SD session or flash log directory")
    parser.add_argument("--out", type=Path, required=True, help="New private JSONL file")
    parser.add_argument("--pressure-csv", type=Path, help="New private CSV file")
    args = parser.parse_args()
    if not args.from_dir.is_dir():
        parser.error("Choose a readable recording directory")
    files = sorted((p for p in args.from_dir.iterdir()
                    if p.is_file() and re.fullmatch(r"log_\d+\.bin", p.name, re.I)),
                   key=lambda p: int(p.stem[4:]))
    if not files:
        parser.error("No log files in this directory")
    outputs = [p.resolve() for p in (args.out, args.pressure_csv) if p]
    if len(outputs) != len(set(outputs)) or any(p.exists() for p in outputs):
        parser.error("Use distinct new output files")
    via = "sd" if re.fullmatch(r"SAR\d+", args.from_dir.name, re.I) else "flash"
    count = skipped = 0
    with ExitStack() as stack:
        output = stack.enter_context(args.out.open("x", encoding="utf-8"))
        if args.pressure_csv:
            csvfile = stack.enter_context(args.pressure_csv.open("x", newline="", encoding="utf-8"))
            writer = csv.DictWriter(csvfile, ["uptime_ms", "pressure_pa", "pressure_hpa", "temperature_c"],
                                    extrasaction="ignore")
            writer.writeheader()
        for file in files:
            records, stats = decode_records(file.read_bytes())
            count += len(records)
            skipped += stats["skipped_bytes"]
            for record in records:
                record["via"] = via
                output.write(json.dumps(record, separators=(",", ":")) + "\n")
                if args.pressure_csv and record["kind"] == "baro":
                    writer.writerow(record)
    print(f"Decoded {count} records from {len(files)} files. Skipped {skipped} damaged or unknown bytes.")
    return 0 if count and not skipped else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except OSError as exc:
        sys.exit(f"Could not read or write the recording. {exc}")
