"""Estimate a stationary project beacon's position from one local survey."""
import argparse
from bisect import bisect_left, bisect_right
from collections import defaultdict
import json
import math
from pathlib import Path
from statistics import mean, median


def observations(path, name, protocol, start=0, end=math.inf, session=None):
    """Match batches to the preceding GNSS tick. Ignore independent pressure ticks."""
    points = []
    tick = None
    ids = set()
    previous = 0
    boot = 1
    kind, label = ("ble", "name") if protocol == "ble" else ("devices", "ssid")
    with path.open(encoding="utf-8") as rows:
        for line in rows:
            row = json.loads(line)
            t = row["uptime_ms"] / 1000
            if t + 0.5 < previous:
                if session is None:
                    raise ValueError("Multiple boots detected. Choose one with --session (starts at 1).")
                boot += 1
                tick = None
            previous = t
            if (session is not None and boot != session) or not start <= t < end:
                continue
            if row["kind"] == "gnss":
                tick = None
                age = row.get("fix_age_ms")
                if row["has_fix"] and age is not None and 0 <= age < 5000:
                    tick = [t, row["lat"], row["lon"], None]
                    points.append(tick)
            elif row["kind"] == kind and tick is not None and abs(t - tick[0]) < 0.1:
                # Earlier loggers also stored the last RSSI when no new
                # on-channel packet was accepted. Ignore those empty windows.
                for item in row["list"]:
                    if (item[label] == name and item["win_pkts"] > 0 and
                            0 <= item["obs_age_ms"] < 2000 and -127 < item["rssi"] <= 0):
                        ids.add(item["mac"])
                        tick[3] = item["rssi"]
    if len(ids) > 1:
        raise ValueError("The name matched multiple addresses. Use a unique beacon and time range.")
    return points


def smooth(samples):
    """Hampel outlier filter followed by an asymmetric five-second Gaussian."""
    times = [t for t, _ in samples]

    def window(t, seconds):
        return slice(bisect_left(times, t - seconds), bisect_right(times, t + seconds))

    clean = []
    for t, r in samples:
        values = [v for _, v in samples[window(t, 8)]]
        m = median(values)
        mad = max(2, median(abs(v - m) for v in values))
        clean.append((t, m if len(values) >= 4 and abs(r - m) > 2.8 * 1.4826 * mad else r))
    for t, r in clean:
        weights = [(v, math.exp(-0.5 * ((u - t) / 5) ** 2) * (1.45 if v >= r else 0.65))
                   for u, v in clean[window(t, 16)]]
        yield sum(v * w for v, w in weights) / sum(w for _, w in weights)


def estimate(points, protocol):
    hits = [(t, r) for t, _, _, r in points if r is not None]
    if len(hits) < 3:
        raise ValueError("Need at least three observations with GNSS fixes")
    lat0 = mean(p[1] for p in points)
    lon0 = mean(p[2] for p in points)
    kx, ky = 111320 * math.cos(math.radians(lat0)), 111132
    if abs(kx) < 1:
        raise ValueError("Projection is unsuitable near the poles")
    # Limit the influence of long stops by pooling observations in 12 m cells.
    filtered = smooth(hits)
    visits = defaultdict(list)
    signals = defaultdict(list)
    xs, ys = [], []
    for _, lat, lon, rssi in points:
        x, y = (lon - lon0) * kx, (lat - lat0) * ky
        key = (math.floor(x / 12), math.floor(y / 12))
        visits[key].append((x, y))
        xs.append(x)
        ys.append(y)
        if rssi is not None:
            signals[key].append(next(filtered))
    if len(signals) < 3:
        raise ValueError("Need measurements in at least three spatial cells")
    centers = {k: (mean(x for x, _ in v), mean(y for _, y in v)) for k, v in visits.items()}
    seen = {k: sorted(v)[int(0.88 * (len(v) - 1) + 0.5)] for k, v in signals.items()}
    missed = [(k, min(3, len(v)) / 3) for k, v in visits.items() if k not in seen]
    stride = 2 if len(missed) > 60 else 1
    top = sorted(seen, key=seen.get, reverse=True)[:5]
    ax, ay = (mean(centers[k][i] for k in top) for i in (0, 1))
    # Reference RSSI at 50 m, spread, fit bounds, sensitivity, detection rate and range prior.
    if protocol == "ble":
        mu, sd, low, high, threshold, rate, horizon = -83, 7, -98, -58, -97, 0.45, 140
    else:
        mu, sd, low, high, threshold, rate, horizon = -78, 7.5, -96, -54, -95, 0.35, 165
    horizon = max(45, horizon * (1 - 0.45 * max(0, (max(map(max, signals.values())) + 95) / 60)))

    def score(x, y):
        # The 5 m softening term prevents singularities close to a measurement.
        ld = {k: 5 * math.log10(((x - a) ** 2 + (y - b) ** 2 + 25) / 2500)
              for k, (a, b) in centers.items()}
        prior = -0.5 * (max(0, math.hypot(x - ax, y - ay) / horizon - 0.55) / 0.60) ** 2
        scores = []
        for exponent in (1.8, 2.3, 2.8):
            ref = (mu / sd**2 + sum(r + exponent * ld[k] for k, r in seen.items()) / 36)
            ref = min(high, max(low, ref / (1 / sd**2 + len(seen) / 36)))
            lp = prior - 0.5 * (((ref - mu) / sd) ** 2 + ((exponent - 2.3) / 0.55) ** 2)
            for k, r in seen.items():
                residual = r - ref + exponent * ld[k]
                u = abs(residual) / (3.8 if residual >= 0 else 8.2)
                lp -= 0.5 * u**2 if u <= 1.5 else 1.5 * (u - 0.75)
            for k, weight in missed[::stride]:
                margin = ref - exponent * ld[k] - threshold
                if margin > -12:
                    lp += 0.08 * stride * weight * math.log1p(-rate / (1 + math.exp(-margin / 4.5)))
            scores.append(lp)
        best = max(scores)
        return best + math.log(sum(math.exp(v - best) for v in scores))

    def grid(values, n):
        lo, hi = min(values) - 135, max(values) + 135
        return [lo + (hi - lo) * i / (n - 1) for i in range(n)]

    gx, gy = grid(xs, 38), grid(ys, 34)
    scores = [(score(x, y), x, y) for y in gy for x in gx]
    peak = max(scores)[0]
    # Temper the relative likelihoods because adjacent samples are correlated.
    weights = [(math.exp((s - peak) / 2.2), x, y) for s, x, y in scores]
    total = sum(w for w, _, _ in weights)
    mx, my = (sum(w * v[i] for w, *v in weights) / total for i in (0, 1))
    return dict(lat=round(lat0 + my / ky, 7), lon=round(lon0 + mx / kx, 7),
                observations=len(hits), cells=len(seen), protocol=protocol)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("flight", type=Path)
    parser.add_argument("--beacon", required=True, help="Exact name of your test beacon")
    parser.add_argument("--protocol", choices=("ble", "wifi"), required=True)
    parser.add_argument("--session", type=int, help="Boot number in a multi-boot flash export, starting at 1")
    parser.add_argument("--start-s", type=float, default=0, help="Seconds after boot")
    parser.add_argument("--end-s", type=float, default=math.inf)
    args = parser.parse_args()
    if not args.beacon.strip() or not 0 <= args.start_s < args.end_s or (args.session is not None and args.session < 1):
        parser.error("Choose a nonempty beacon name, a valid session and an increasing time range")
    try:
        pts = observations(args.flight, args.beacon, args.protocol, args.start_s, args.end_s, args.session)
        print(json.dumps(estimate(pts, args.protocol)))
    except (ValueError, KeyError, TypeError, OSError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
