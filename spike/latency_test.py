#!/usr/bin/env python3
"""Companion-link latency test.

Runs an external PD position controller at 50 Hz through a delayed MAVLink
proxy, steps the position target, and reports rise/overshoot/settling plus a
second-order phase-margin estimate from the closed-loop overshoot.

Usage:
    .venv/bin/python spike/latency_test.py --delays 0,1,5,10
"""

import argparse
import csv
import json
import math
import os
import statistics
import sys
import time

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import flight_test  # noqa: E402
import latency_proxy  # noqa: E402
import sweep  # noqa: E402

MAV = mavutil.mavlink
VELOCITY_ONLY = 0b0000111111000111


def log(msg):
    print(f"[lat] {msg}", flush=True)


def backend_case():
    return {
        "seed": 1, "wind_n": 0.0, "wind_dir": 0.0, "payload": 0.0,
        "imu_noise": 0.0, "plant": "f450", "mass_kg": 0.981,
        "ixx": 0.013, "iyy": 0.013, "izz": 0.020,
    }


def connect_port(port, timeout=60):
    m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{port}", source_system=255)
    hb = m.wait_heartbeat(timeout=timeout)
    if hb is None:
        raise RuntimeError(f"no heartbeat through proxy on 5761 after {timeout}s")
    m.target_system = hb.get_srcSystem()
    m.target_component = hb.get_srcComponent()
    return m


def send_velocity(m, vn, ve, vd):
    m.mav.set_position_target_local_ned_send(
        0, m.target_system, m.target_component,
        MAV.MAV_FRAME_LOCAL_NED, VELOCITY_ONLY,
        0, 0, 0, vn, ve, vd, 0, 0, 0, 0, 0,
    )


def run_case(delay_ms, outdir, kp, kd, duration):
    os.makedirs(outdir, exist_ok=True)
    backend, backend_log = sweep.start_backend(
        backend_case(), os.path.join(outdir, "backend.log")
    )
    sitl = sitl_log = proxy = m = None
    try:
        sitl, sitl_log = sweep.start_sitl(
            os.path.join(outdir, "sitl.log"), speedup=1
        )
        proxy = latency_proxy.DelayedProxy(
            listen_port=5761, upstream_port=5760, delay_ms=delay_ms
        ).start()
        m = connect_port(5761)
        flight_test.request_streams(m)
        for msg_id in (MAV.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
                       MAV.MAVLINK_MSG_ID_ATTITUDE):
            m.mav.command_long_send(
                m.target_system, m.target_component,
                MAV.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 20000,
                0, 0, 0, 0, 0,
            )
        flight_test.wait_gps_and_ekf(m)
        flight_test.set_mode(m, "GUIDED")
        flight_test.arm_and_takeoff(m, alt=2.0)
        time.sleep(1.5)

        # Settle on the takeoff point.
        pos = None
        deadline = time.time() + 3
        while time.time() < deadline:
            msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=True,
                               timeout=0.5)
            if msg is not None:
                pos = msg
        if pos is None:
            raise RuntimeError("no LOCAL_POSITION_NED")
        target_n, target_e, target_d = pos.x, pos.y, pos.z
        t0 = time.monotonic()
        step_at = 2.0
        rows = []
        last_pos = pos
        while True:
            t = time.monotonic() - t0
            if t >= duration:
                break
            while True:
                msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=False)
                if msg is None:
                    break
                last_pos = msg
            tn = target_n + (1.0 if t >= step_at else 0.0)
            err_n = tn - last_pos.x
            err_e = target_e - last_pos.y
            err_d = target_d - last_pos.z
            vn = max(-2.0, min(2.0, kp * err_n - kd * last_pos.vx))
            ve = max(-2.0, min(2.0, kp * err_e - kd * last_pos.vy))
            vd = max(-1.0, min(1.0, kp * err_d - kd * last_pos.vz))
            send_velocity(m, vn, ve, vd)
            rows.append({
                "t": t, "target_n": tn, "pos_n": last_pos.x,
                "vel_n": last_pos.vx, "cmd_vn": vn,
                "pos_e": last_pos.y, "pos_d": last_pos.z,
            })
            time.sleep(0.02)

        csv_path = os.path.join(outdir, "step.csv")
        with open(csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

        flight_test.set_mode(m, "LAND")
        time.sleep(2.0)
        return analyze(rows, step_at, csv_path, kp=kp, kd=kd)
    finally:
        if m is not None:
            try:
                m.close()
            except Exception:
                pass
        if proxy is not None:
            proxy.stop()
        if sitl is not None:
            sweep.stop(sitl, sitl_log)
        sweep.stop(backend, backend_log)


def analyze(rows, step_at, csv_path, kp=None, kd=None):
    pre = [r["pos_n"] for r in rows if step_at - 1.0 <= r["t"] < step_at]
    baseline = statistics.fmean(pre) if pre else statistics.fmean(
        r["pos_n"] for r in rows if r["t"] < step_at
    )
    target = baseline + 1.0
    post = [r for r in rows if r["t"] >= step_at]
    if len(post) < 10:
        raise RuntimeError("not enough post-step samples")
    peak = max(r["pos_n"] for r in post)
    final = statistics.fmean(r["pos_n"] for r in post[-50:])
    overshoot = max(0.0, (peak - target) / 1.0 * 100.0)
    # 10-90% rise time, interpolated between samples.
    t10 = t90 = None
    for a, b in zip(post, post[1:]):
        fa = (a["pos_n"] - baseline) / 1.0
        fb = (b["pos_n"] - baseline) / 1.0
        if t10 is None and fa < 0.1 <= fb:
            frac = (0.1 - fa) / (fb - fa) if fb != fa else 0.0
            t10 = (a["t"] - step_at) + frac * (b["t"] - a["t"])
        if t90 is None and fa < 0.9 <= fb:
            frac = (0.9 - fa) / (fb - fa) if fb != fa else 0.0
            t90 = (a["t"] - step_at) + frac * (b["t"] - a["t"])
            break
    rise = (t90 - t10) if (t10 is not None and t90 is not None) else float("nan")
    # Settling: last time outside +/-2% of the 1 m step.
    settle = 0.0
    for r in post:
        if abs(r["pos_n"] - target) > 0.02:
            settle = r["t"] - step_at
    # Second-order PM estimate from percent overshoot; a proxy, not a delay-
    # inclusive loop measurement.
    pm = None
    if overshoot > 0.5:
        mp = overshoot / 100.0
        zeta = -math.log(mp) / math.sqrt(math.pi ** 2 + math.log(mp) ** 2)
        pm = math.degrees(math.atan2(
            2 * zeta, math.sqrt(math.sqrt(1 + 4 * zeta ** 4) - 2 * zeta ** 2)
        ))
    return {
        "overshoot_pct": round(overshoot, 3),
        "rise_s": round(rise, 4) if math.isfinite(rise) else None,
        "settle_s": round(settle, 4),
        "final_error_m": round(final - target, 4),
        "pm_deg_est": round(pm, 2) if pm is not None else None,
        "kp": kp, "kd": kd,
        "csv": csv_path,
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--delays", default="0,1,5,10")
    ap.add_argument("--kp", type=float, default=0.2)
    ap.add_argument("--kd", type=float, default=1.0)
    ap.add_argument("--duration", type=float, default=14.0)
    ap.add_argument("--out", default=os.path.join(HERE, "out", "latency"))
    args = ap.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    results = []
    for delay in [float(x) for x in args.delays.split(",")]:
        outdir = os.path.join(args.out, f"delay_{delay:g}ms")
        log(f"=== delay {delay:g} ms")
        try:
            metrics = run_case(delay, outdir, args.kp, args.kd, args.duration)
            metrics["delay_ms"] = delay
            results.append(metrics)
            log(json.dumps(metrics, sort_keys=True))
        except Exception as exc:
            log(f"FAIL {delay:g} ms: {exc}")
            results.append({"delay_ms": delay, "error": str(exc)})
    summary = os.path.join(args.out, "summary.json")
    with open(summary, "w") as f:
        json.dump(results, f, indent=2)
    print("\nLATENCY SUMMARY")
    for r in results:
        if "error" in r:
            print(f"{r['delay_ms']:5.1f} ms  FAIL {r['error']}")
        else:
            print(f"{r['delay_ms']:5.1f} ms  over {r['overshoot_pct']:5.1f}%  "
                  f"rise {r['rise_s']} s  settle {r['settle_s']} s  "
                  f"PM~{r['pm_deg_est']} deg")
    print(f"\nwrote {summary}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
