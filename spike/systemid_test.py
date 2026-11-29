#!/usr/bin/env python3
"""Run ArduPilot SYSTEMID mode on the F450 plant and dump SIDD data.

The rate-axis modes require a manual-throttle flight mode, so the sequence is:
GUIDED takeoff -> STABILIZE with RC throttle override -> SYSTEMID.

Usage:
    .venv/bin/python spike/systemid_test.py --axis 7 --duration 25
"""

import argparse
import csv
import glob
import os
import sys
import time

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import flight_test  # noqa: E402
import sweep  # noqa: E402

MAV = mavutil.mavlink
SYSTEMID_PARM = os.path.join(HERE, "systemid.parm")


def log(msg):
    print(f"[sid] {msg}", flush=True)


def backend_case():
    return {
        "seed": 1, "wind_n": 0.0, "wind_dir": 0.0, "payload": 0.0,
        "imu_noise": 0.0, "plant": "f450", "mass_kg": 0.981,
        "ixx": 0.013, "iyy": 0.013, "izz": 0.020,
    }


def newest_log(after):
    files = [p for p in glob.glob(os.path.join(REPO, "logs", "*.BIN"))
             if os.path.getmtime(p) >= after - 1]
    return max(files, key=os.path.getmtime) if files else None


def rc_override(m, throttle):
    m.mav.rc_channels_override_send(
        m.target_system, m.target_component,
        1500, 1500, int(throttle), 1500,
        65535, 65535, 65535, 65535,
    )


def dump_sidd(log_path, csv_path, rate_path=None):
    m = mavutil.mavlink_connection(log_path)
    rows = []
    rate_rows = []
    setup = None
    mode_start_us = None
    while True:
        msg = m.recv_match(type=["SIDD", "SIDS", "RATE", "MODE"], blocking=False)
        if msg is None:
            break
        if msg.get_type() == "MODE":
            mode_num = getattr(msg, "ModeNum", getattr(msg, "Mode", None))
            if mode_num == 25 and mode_start_us is None:
                mode_start_us = msg.TimeUS
            continue
        if msg.get_type() == "SIDS":
            setup = {
                "axis": msg.Ax, "magnitude": msg.Mag,
                "f_start": msg.FSt, "f_stop": msg.FSp,
                "t_fade_in": msg.TFin, "t_const": msg.TC,
                "t_record": msg.TR, "t_fade_out": msg.TFout,
            }
            continue
        if msg.get_type() == "RATE":
            rate_rows.append({
                "time_us": msg.TimeUS,
                "r_des": msg.RDes,
                "r": msg.R,
                "p_des": msg.PDes,
                "p": msg.P,
                "y_des": msg.YDes,
                "y": msg.Y,
            })
            continue
        rows.append({
            "time_s": msg.Time,
            "target": msg.Targ,
            "freq_hz": msg.F,
            "gx_dps": msg.Gx,
            "gy_dps": msg.Gy,
            "gz_dps": msg.Gz,
            "ax_mss": msg.Ax,
            "ay_mss": msg.Ay,
            "az_mss": msg.Az,
        })
    with open(csv_path, "w", newline="") as f:
        if not rows:
            raise RuntimeError("no SIDD rows in log")
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    if rate_path and rate_rows:
        for row in rate_rows:
            row["time_s"] = ((row.pop("time_us") - mode_start_us) / 1e6
                             if mode_start_us else row["time_us"] / 1e6)
        with open(rate_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rate_rows[0]))
            writer.writeheader()
            writer.writerows(rate_rows)
    return setup, rows, rate_rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--axis", type=int, default=7)
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--alt", type=float, default=3.0)
    ap.add_argument("--out", default=os.path.join(HERE, "out", "systemid"))
    args = ap.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    start = time.time()
    backend, backend_log = sweep.start_backend(
        backend_case(), os.path.join(args.out, "backend.log")
    )
    sitl = sitl_log = m = None
    try:
        sitl, sitl_log = sweep.start_sitl(
            os.path.join(args.out, "sitl.log"), speedup=1, parm=(SYSTEMID_PARM,)
        )
        m = sweep.connect_retry()
        flight_test.request_streams(m)
        flight_test.wait_gps_and_ekf(m)
        sweep.set_param(m, "SID_AXIS", args.axis)
        flight_test.set_mode(m, "GUIDED")
        flight_test.arm_and_takeoff(m, alt=args.alt)
        time.sleep(1.0)

        rc_override(m, 1450)
        flight_test.set_mode(m, "STABILIZE")
        rc_override(m, 1450)
        time.sleep(0.5)

        # Hold altitude with throttle; the roll chirp does not touch throttle.
        t0 = time.monotonic()
        flight_test.set_mode(m, "SYSTEMID")
        log(f"SYSTEMID axis {args.axis} for {args.duration:g} s")
        while time.monotonic() - t0 < args.duration:
            latest = None
            while True:
                msg = m.recv_match(type=["LOCAL_POSITION_NED", "STATUSTEXT"],
                                   blocking=False)
                if msg is None:
                    break
                if msg.get_type() == "LOCAL_POSITION_NED":
                    latest = msg
                else:
                    log(f"STATUSTEXT: {msg.text}")
            if latest is not None:
                alt = -latest.z
                throttle = max(1300, min(1700, 1500 + 45 * (args.alt - alt)))
                rc_override(m, throttle)
            time.sleep(0.05)

        rc_override(m, 1500)
        flight_test.set_mode(m, "LAND")
        time.sleep(2.0)
        log_path = newest_log(start)
        if log_path is None:
            raise RuntimeError("no new .BIN log found")
        csv_path = os.path.join(args.out, "sidd.csv")
        rate_path = os.path.join(args.out, "rate.csv")
        setup, rows, rate_rows = dump_sidd(log_path, csv_path, rate_path)
        log(f"log {log_path}")
        log(f"setup {setup}")
        log(f"SIDD rows {len(rows)} -> {csv_path}")
        log(f"RATE rows {len(rate_rows)} -> {rate_path}")
        return 0
    finally:
        if m is not None:
            try:
                m.close()
            except Exception:
                pass
        if sitl is not None:
            sweep.stop(sitl, sitl_log)
        sweep.stop(backend, backend_log)


if __name__ == "__main__":
    raise SystemExit(main())
