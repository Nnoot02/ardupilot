#!/usr/bin/env python3
"""Roll-rate step test for ATC_RAT_RLL_P on ArduPilot SITL + PyBullet."""

import argparse
import csv
import json
import math
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pymavlink import mavutil  # noqa: E402

from flight_test import (  # noqa: E402
    arm_and_takeoff,
    connect,
    log,
    request_streams,
    set_mode,
    wait_gps_and_ekf,
)
from sweep import (  # noqa: E402
    CASES,
    OUT,
    connect_retry,
    land_and_disarm,
    set_param,
    start_backend,
    start_sitl,
    stop,
)

MAV = mavutil.mavlink
ATTITUDE_ONLY = 0b00000111      # ignore body rates, use attitude and thrust
RATE_ONLY = 0b10000000          # ignore attitude, use body rates and thrust
THRUST_HOLD = 0.5               # climb rate 0 when GUID_OPTIONS thrust bit clear


def send_attitude(m, q, type_mask):
    m.mav.set_attitude_target_send(
        0, m.target_system, m.target_component,
        type_mask, q, 0, 0, 0, THRUST_HOLD,
    )


def send_roll_rate(m, rate):
    m.mav.set_attitude_target_send(
        0, m.target_system, m.target_component,
        RATE_ONLY, [0.0, 0.0, 0.0, 0.0], rate, 0.0, 0.0, THRUST_HOLD,
    )


def collect_rate(m, rate_cmd, outdir):
    rows = []
    step_start = 1.0
    step_end = 2.0
    total = 4.0
    start_ms = None
    next_send = 0.0
    while True:
        msg = m.recv_match(type=["ATTITUDE", "STATUSTEXT"], blocking=True, timeout=0.2)
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            continue
        if start_ms is None:
            start_ms = msg.time_boot_ms
        t = (msg.time_boot_ms - start_ms) / 1000.0
        if t > total:
            break
        cmd = 0.0 if (t < step_start or t >= step_end) else rate_cmd
        if t >= next_send:
            send_roll_rate(m, cmd)
            next_send = t + 0.02
        rows.append({"t": t, "roll": msg.roll, "rate": msg.rollspeed,
                     "cmd": cmd})
    path = os.path.join(outdir, "rate_step.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["t", "roll", "rate", "cmd"])
        w.writeheader()
        w.writerows(rows)
    return rows


def analyse_rate(rows, cmd):
    pre = [r["rate"] for r in rows if r["t"] < 0.8]
    base = statistics.fmean(pre) if pre else 0.0
    step = [r for r in rows if 1.0 <= r["t"] < 2.0]
    if not step:
        raise RuntimeError("no samples in rate step")
    peak = max(r["rate"] for r in step) - base
    t10 = t90 = None
    for r in step:
        frac = (r["rate"] - base) / cmd
        if t10 is None and frac >= 0.10:
            t10 = r["t"] - 1.0
        if t90 is None and frac >= 0.90:
            t90 = r["t"] - 1.0
    tail = [r["rate"] for r in step if r["t"] >= 1.7]
    ss = statistics.fmean(tail) - cmd if tail else float("nan")
    after = [r for r in rows if r["t"] >= 2.0]
    settle = None
    quiet_since = None
    for r in after:
        if abs(r["rate"] - base) < 0.05:
            if quiet_since is None:
                quiet_since = r["t"]
            elif r["t"] - quiet_since >= 0.2:
                settle = quiet_since - 2.0
                break
        else:
            quiet_since = None
    return {
        "rate_cmd": cmd,
        "rise_s": (t90 - t10) if (t10 is not None and t90 is not None) else None,
        "overshoot_pct": max(0.0, (peak / cmd - 1.0) * 100.0),
        "ss_error_rads": ss,
        "settle_off_s": settle,
        "max_roll_deg": max(abs(math.degrees(r["roll"])) for r in rows),
    }


def level_and_land(m):
    # Level attitude, hold altitude, then land.
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.0:
        send_attitude(m, [1.0, 0.0, 0.0, 0.0], ATTITUDE_ONLY)
        m.recv_match(type="ATTITUDE", blocking=True, timeout=0.05)
    land_and_disarm(m)


def mass_tag(mass_kg):
    if mass_kg <= 0:
        return "rate"
    if abs(mass_kg - 0.981) < 1e-6:
        return "rate_f450"
    return f"rate_m{mass_kg:g}"


def run_gain(gain, rate_cmd, mass_kg=0.0, ixx=0.0, iyy=0.0, izz=0.0,
             speedup=10, tag="", plant="linear", wind_mps=0.0):
    outdir = os.path.join(OUT, "rate", f"gain{gain:g}")
    os.makedirs(outdir, exist_ok=True)
    case = dict(CASES[0])
    if mass_kg > 0:
        case.update(mass_kg=mass_kg, ixx=ixx, iyy=iyy, izz=izz)
    if plant != "linear":
        case.update(plant=plant, wind_mps=wind_mps)
    outdir = os.path.join(OUT, mass_tag(mass_kg) + tag, f"gain{gain:g}")
    os.makedirs(outdir, exist_ok=True)
    backend, blog = start_backend(case, os.path.join(outdir, "backend.log"))
    sitl, slog = start_sitl(os.path.join(outdir, "sitl.log"), speedup=speedup)
    m = None
    try:
        m = connect_retry()
        request_streams(m)
        # ATTITUDE at 100 Hz for rate-loop metrics.
        m.mav.command_long_send(
            m.target_system, m.target_component,
            MAV.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            MAV.MAVLINK_MSG_ID_ATTITUDE, 10000, 0, 0, 0, 0, 0,
        )
        wait_gps_and_ekf(m)
        set_param(m, "ATC_RAT_RLL_P", gain)
        set_mode(m, "GUIDED")
        arm_and_takeoff(m, alt=2.0)
        time.sleep(2.0)
        while m.recv_match(blocking=False):
            pass
        rows = collect_rate(m, rate_cmd, outdir)
        metrics = analyse_rate(rows, rate_cmd)
        metrics["gain"] = gain
        with open(os.path.join(outdir, "summary.json"), "w") as f:
            json.dump(metrics, f, indent=2)
        log(f"gain={gain} rate metrics: {metrics}")
        level_and_land(m)
        return metrics
    finally:
        if m is not None:
            try:
                m.close()
            except Exception:
                pass
        stop(sitl, slog)
        stop(backend, blog)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gains", default="0.09,0.135,0.18")
    ap.add_argument("--rate", type=float, default=0.5)
    ap.add_argument("--mass-kg", type=float, default=0.0)
    ap.add_argument("--ixx", type=float, default=0.0)
    ap.add_argument("--iyy", type=float, default=0.0)
    ap.add_argument("--izz", type=float, default=0.0)
    ap.add_argument("--speedup", type=float, default=10.0)
    ap.add_argument("--tag", default="", help="output-directory suffix")
    ap.add_argument("--plant", choices=["linear", "f450"], default="linear")
    ap.add_argument("--wind-mps", type=float, default=0.0)
    args = ap.parse_args()
    gains = [float(g) for g in args.gains.split(",")]
    results = []
    for gain in gains:
        try:
            results.append(run_gain(gain, args.rate, args.mass_kg,
                                    args.ixx, args.iyy, args.izz,
                                    speedup=args.speedup, tag=args.tag,
                                    plant=args.plant, wind_mps=args.wind_mps))
        except Exception as exc:
            log(f"rate test FAILED gain={gain}: {exc}")
    path = os.path.join(OUT, mass_tag(args.mass_kg) + args.tag, "summary.csv")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        fields = ["gain", "rate_cmd", "rise_s", "overshoot_pct",
                  "ss_error_rads", "settle_off_s", "max_roll_deg"]
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in results:
            w.writerow({k: r.get(k) for k in fields})
    print("\nRATE STEP SUMMARY")
    for r in results:
        print(f"gain={r['gain']:.3f} rise={r['rise_s']} "
              f"over={r['overshoot_pct']:.1f}% ss={r['ss_error_rads']:.3f} "
              f"settle_off={r['settle_off_s']} roll={r['max_roll_deg']:.1f}")
    print(f"\nwrote {path}")


if __name__ == "__main__":
    main()
