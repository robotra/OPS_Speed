"""Speed statistics from the Boron's 5-mph histograms."""
import math

HIST_BIN_MPH = 5
HIST_BINS = 17          # 0-4, 5-9, ... 75-79, 80+

HIST_LABELS = [f"{i * HIST_BIN_MPH}_{i * HIST_BIN_MPH + HIST_BIN_MPH - 1}" for i in range(HIST_BINS - 1)] + [
    f"{(HIST_BINS - 1) * HIST_BIN_MPH}_up"
]


def pad_hist(h):
    """Firmware trims trailing zero bins; give every histogram all 17 bins."""
    if h is None:
        return None
    out = [int(c) for c in h[:HIST_BINS]]
    return out + [0] * (HIST_BINS - len(out))


def estimate_percentile(hist, pct, vmax=None):
    """Percentile (mph, integer) from a 5-mph histogram.

    Uses the same rank as the firmware (ceil(n * pct / 100)) and interpolates
    linearly inside the bin that holds it. Capped at vmax, the true top speed.
    Accurate to about +/-2 mph.
    """
    total = sum(hist)
    if total <= 0:
        return None
    rank = max(1, math.ceil(total * pct / 100))
    cum = 0
    for i, c in enumerate(hist):
        if c > 0 and cum + c >= rank:
            lo = i * HIST_BIN_MPH
            if i == HIST_BINS - 1:                       # open-ended top bin
                hi = max(lo, vmax) if vmax is not None else lo
            else:
                hi = lo + HIST_BIN_MPH - 1
                if vmax is not None:
                    hi = max(lo, min(hi, vmax))
            if rank == total and vmax is not None and lo <= vmax:
                return vmax                              # the fastest vehicle: known exactly
            v = lo - 0.5 + (hi - lo + 1) * (rank - cum - 0.5) / c
            return int(min(max(round(v), lo), hi))
        cum += c
    return None


def exact_percentile(speeds_sorted, pct):
    """Same rank rule as the firmware: the ceil(n * pct / 100)-th slowest."""
    n = len(speeds_sorted)
    return speeds_sorted[max(1, math.ceil(n * pct / 100)) - 1] if n else None


def exact_percentile_counts(counts, pct):
    """exact_percentile for speeds given as {mph: how many}."""
    n = sum(counts.values())
    if not n:
        return None
    rank = max(1, math.ceil(n * pct / 100))
    cum = 0
    for mph in sorted(counts):
        cum += counts[mph]
        if cum >= rank:
            return mph


def _placed_hist(p):
    """The summary's histogram, with vehicles it doesn't place counted in the bin of its median."""
    hist = [0] * HIST_BINS
    placed = 0
    h = p.get("hist")
    if h:
        for i, c in enumerate(h[:HIST_BINS]):
            hist[i] += c
            placed += c
    missing = p["n"] - placed
    if missing > 0:
        m = p.get("p50") if p.get("p50") is not None else (p.get("max") or 0)
        hist[min(HIST_BINS - 1, m // HIST_BIN_MPH)] += missing
    return hist


def fold(acc, part):
    """Add one direction summary to a running one, so that combine([acc]) == combine(every part).

    Keeps memory constant however many summaries are added. acc starts as None.
    """
    if not part or not part.get("n"):
        return acc
    if acc is None:
        return part
    maxes = [m for m in (acc.get("max"), part.get("max")) if m is not None]
    return {"n": acc["n"] + part["n"], "p50": None, "p85": None, "max": max(maxes, default=None),
            "hist": [a + b for a, b in zip(_placed_hist(acc), _placed_hist(part))]}


def combine(parts, listen_s=None, speeds=None):
    """Combine direction summaries ({n, p50, p85, max, hist}) into one.

    `speeds`: every vehicle's speed (mph, unsigned), if the reports listed them all, as a list
    or as {mph: how many}. Then the percentiles are exact. Otherwise, with a single contributing summary the
    device's own (exact) percentiles are kept, and with several the histograms are
    merged and percentiles estimated.
    A summary without a histogram (the device dropped it to fit a small
    publish limit) is counted in the bin of its median.
    """
    parts = [p for p in parts if p and p.get("n")]
    n = sum(p["n"] for p in parts)
    per_hour = round(n * 3600 / listen_s, 1) if listen_s else None
    if n == 0:
        return {"n": 0, "per_hour": per_hour, "p50": None, "p85": None, "max": None,
                "hist": [0] * HIST_BINS, "percentiles": None}

    vmax = max((p["max"] for p in parts if p.get("max") is not None), default=None)
    hist = [0] * HIST_BINS
    for p in parts:
        hist = [a + b for a, b in zip(hist, _placed_hist(p))]

    if isinstance(speeds, dict) and sum(speeds.values()) == n:
        p50, p85, how = exact_percentile_counts(speeds, 50), exact_percentile_counts(speeds, 85), "exact"
    elif speeds is not None and not isinstance(speeds, dict) and len(speeds) == n:
        ss = sorted(speeds)
        p50, p85, how = exact_percentile(ss, 50), exact_percentile(ss, 85), "exact"
    elif len(parts) == 1 and parts[0].get("p50") is not None:
        p50, p85, how = parts[0]["p50"], parts[0]["p85"], "exact"
    else:
        p50, p85, how = estimate_percentile(hist, 50, vmax), estimate_percentile(hist, 85, vmax), "estimated"
    return {"n": n, "per_hour": per_hour, "p50": p50, "p85": p85, "max": vmax, "hist": hist, "percentiles": how}
