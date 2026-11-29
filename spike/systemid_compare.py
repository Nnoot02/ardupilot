#!/usr/bin/env python3
"""Compare ArduPilot SYSTEMID chirp response with a scripted rate step.

SYSTEMID SIDD logs: Target (input rate, deg/s), Gx (measured roll rate, deg/s),
and F (instantaneous chirp frequency, Hz). The script estimates gain and phase
with a windowed sinusoid fit, finds the -3 dB point, and compares it with the
bandwidth implied by the scripted rate-step rise time.

Usage:
    python spike/systemid_compare.py --sidd spike/out/systemid/sidd.csv \
        --step spike/out/sweep/rate_f450/gain0.09/rate_step.csv
"""

import argparse
import csv
import json
import math
import os
import statistics

import numpy as np


def load_sidd(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["time_s"]) for r in rows])
    u = np.array([float(r["target"]) for r in rows])
    y = np.array([float(r["gx_dps"]) for r in rows])
    f = np.array([float(r["freq_hz"]) for r in rows])
    return t, u, y, f


def load_rate(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["time_s"]) for r in rows])
    u = np.array([float(r["r_des"]) for r in rows])
    y = np.array([float(r["r"]) for r in rows])
    return t, u, y


def chirp_response(path, fmin=1.0, fmax=15.0):
    t, u, y, f = load_sidd(path)
    if len(t) < 100:
        raise RuntimeError("too few SIDD rows")
    active = np.abs(u) > 1e-9
    if active.sum() < 100:
        raise RuntimeError("no active chirp samples")
    t_s, f_s = t[active], f[active]
    rate_path = os.path.join(os.path.dirname(path), "rate.csv")
    if os.path.exists(rate_path):
        # RATE.R / RATE.RDes is the inner rate loop; SIDD.Targ is only the
        # injected chirp and still includes the outer attitude loop.
        t, u, y = load_rate(rate_path)
        f = np.interp(t, t_s, f_s, left=np.nan, right=np.nan)
        mask = np.isfinite(f) & (t >= t_s[0]) & (t <= t_s[-1])
        t, u, y, f = t[mask], u[mask], y[mask], f[mask]
        if len(t) < 100:
            raise RuntimeError("too few RATE rows in active chirp window")
    else:
        t, u, y, f = t_s, u[active], y[active], f_s
    dt = float(np.median(np.diff(t)))
    fs = 1.0 / dt
    probe = max(16, int(round(0.25 * fs)))  # estimate local frequency first
    step = max(1, probe)
    curve_bins = {}
    for start in range(0, len(t) - probe, step):
        f0 = float(np.median(f[start:start + probe]))
        if not (fmin <= f0 <= fmax):
            continue
        win_s = max(0.25, 3.0 / max(f0, 0.5))
        win = int(round(win_s * fs))
        if start + win > len(t):
            continue
        sl = slice(start, start + win)
        tw = t[sl] - t[start]
        w = 2 * np.pi * f0
        design = np.column_stack([
            np.sin(w * tw), np.cos(w * tw), np.ones_like(tw)
        ])
        cu, *_ = np.linalg.lstsq(design, u[sl], rcond=None)
        cy, *_ = np.linalg.lstsq(design, y[sl], rcond=None)
        amp_u = float(np.hypot(cu[0], cu[1]))
        amp_y = float(np.hypot(cy[0], cy[1]))
        if amp_u < 1e-6 or amp_y < 1e-6:
            continue
        phase_u = math.atan2(cu[1], cu[0])
        phase_y = math.atan2(cy[1], cy[0])
        lag = math.degrees(math.atan2(
            math.sin(phase_u - phase_y), math.cos(phase_u - phase_y)
        ))
        key = round(f0 * 2) / 2
        curve_bins.setdefault(key, []).append((amp_y / amp_u, lag))
    curve = []
    for freq in sorted(curve_bins):
        g = statistics.median(v[0] for v in curve_bins[freq])
        p = statistics.median(v[1] for v in curve_bins[freq])
        curve.append({"freq_hz": freq, "gain": round(g, 4),
                      "phase_lag_deg": round(p, 2)})
    # -3 dB crossing, linear interpolation on the binned gain.
    f3 = None
    for a, b in zip(curve, curve[1:]):
        if a["gain"] >= 0.707 >= b["gain"]:
            frac = (a["gain"] - 0.707) / (a["gain"] - b["gain"])
            f3 = a["freq_hz"] + frac * (b["freq_hz"] - a["freq_hz"])
            break
    return {"curve": curve, "f3db_hz": round(f3, 3) if f3 else None,
            "samples": len(t)}


def _second_order_rise(zeta):
    """Normalised 10-90% rise time for a unit step at wn=1."""
    if not (0 < zeta < 1):
        return None
    wd = math.sqrt(1 - zeta ** 2)
    ts = np.linspace(0, 30, 30001)
    y = 1 - np.exp(-zeta * ts) / wd * np.sin(wd * ts + math.acos(zeta))
    t10 = t90 = None
    for a, b, ya, yb in zip(ts, ts[1:], y, y[1:]):
        if t10 is None and ya < 0.1 <= yb:
            t10 = a + (0.1 - ya) / (yb - ya) * (b - a)
        if t90 is None and ya < 0.9 <= yb:
            t90 = a + (0.9 - ya) / (yb - ya) * (b - a)
            break
    return (t90 - t10) if (t10 is not None and t90 is not None) else None


def step_metrics(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["t"]) for r in rows])
    rate = np.array([float(r["rate"]) for r in rows])
    cmd = np.array([float(r["cmd"]) for r in rows])
    nz = np.nonzero(np.abs(cmd) > 1e-6)[0]
    if len(nz) == 0:
        raise RuntimeError("no step in cmd")
    start = nz[0]
    target = cmd[start]
    seg_t = t[start:] - t[start]
    seg = rate[start:]
    peak = seg.max() if target > 0 else seg.min()
    overshoot = max(0.0, (peak - target) / abs(target) * 100.0)
    lo = 0.1 * target
    hi = 0.9 * target
    t10 = t90 = None
    for a, b in zip(zip(seg_t, seg), zip(seg_t[1:], seg[1:])):
        (ta, va), (tb, vb) = a, b
        if t10 is None and ((target > 0 and va < lo <= vb) or (target < 0 and va > lo >= vb)):
            frac = (lo - va) / (vb - va) if vb != va else 0.0
            t10 = ta + frac * (tb - ta)
        if t90 is None and ((target > 0 and va < hi <= vb) or (target < 0 and va > hi >= vb)):
            frac = (hi - va) / (vb - va) if vb != va else 0.0
            t90 = ta + frac * (tb - ta)
            break
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else None
    # Underdamped second-order bandwidth from overshoot zeta and 10-90% rise.
    bw = None
    if rise and target:
        mp = overshoot / 100.0
        if mp > 0:
            zeta = -math.log(mp) / math.sqrt(math.pi ** 2 + math.log(mp) ** 2)
            norm_rise = _second_order_rise(zeta)
            if norm_rise:
                wn = norm_rise / rise
                wb = wn * math.sqrt(
                    1 - 2 * zeta ** 2 + math.sqrt(4 * zeta ** 4 - 4 * zeta ** 2 + 2)
                )
                bw = wb / (2 * math.pi)
    return {"target": target, "overshoot_pct": round(overshoot, 3),
            "rise_s": round(rise, 4) if rise else None,
            "bandwidth_hz_est": round(bw, 3) if bw else None,
            "samples": len(rows)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sidd", default="spike/out/systemid/sidd.csv")
    ap.add_argument("--step", default="spike/out/sweep/rate_f450_nl/gain0.09/rate_step.csv")
    ap.add_argument("--out", default="spike/out/systemid/compare.json")
    args = ap.parse_args(argv)
    result = {"sidd": args.sidd, "step": args.step}
    try:
        result["systemid"] = chirp_response(args.sidd)
    except Exception as exc:
        result["systemid_error"] = str(exc)
    try:
        result["step"] = step_metrics(args.step)
    except Exception as exc:
        result["step_error"] = str(exc)
    if "systemid" in result and "step" in result:
        f3 = result["systemid"]["f3db_hz"]
        bw = result["step"]["bandwidth_hz_est"]
        if f3 and bw:
            result["bandwidth_ratio"] = round(f3 / bw, 3)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w") as f:
        json.dump(result, f, indent=2)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
