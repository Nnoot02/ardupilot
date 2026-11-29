#!/usr/bin/env python3
"""GUIDED hover + position-step test against ArduPilot SITL + PyBullet."""

import argparse
import csv
import math
import os
import statistics
import sys
import time

from pymavlink import mavutil

MAV = mavutil.mavlink

POSITION_ONLY = 0b0000111111111000


def log(msg):
    print(f"[test] {msg}", flush=True)


def connect(timeout=120):
    log("waiting for SITL heartbeat on tcp:127.0.0.1:5760")
    m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
    hb = m.wait_heartbeat(timeout=timeout)
    m.target_system = hb.get_srcSystem()
    m.target_component = hb.get_srcComponent()
    log(f"heartbeat from system {m.target_system} component {m.target_component}")
    return m


def request_streams(m):
    streams = [
        (MAV.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20),
        (MAV.MAVLINK_MSG_ID_ATTITUDE, 20),
        (MAV.MAVLINK_MSG_ID_ATTITUDE_TARGET, 10),
        (MAV.MAVLINK_MSG_ID_VFR_HUD, 5),
        (MAV.MAVLINK_MSG_ID_GPS_RAW_INT, 1),
        (MAV.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2),
    ]
    for msg_id, hz in streams:
        m.mav.command_long_send(
            m.target_system, m.target_component,
            MAV.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            msg_id, int(1e6 / hz), 0, 0, 0, 0, 0,
        )
    m.mav.request_data_stream_send(
        m.target_system, m.target_component,
        MAV.MAV_DATA_STREAM_ALL, 10, 1,
    )


def wait_gps_and_ekf(m, timeout=90):
    log("waiting for GPS fix and EKF")
    deadline = time.time() + timeout
    fix = 0
    ekf_ok = False
    while time.time() < deadline:
        msg = m.recv_match(
            type=["GPS_RAW_INT", "EKF_STATUS_REPORT", "STATUSTEXT"],
            blocking=True, timeout=1,
        )
        if msg is None:
            continue
        if msg.get_type() == "GPS_RAW_INT":
            fix = msg.fix_type
        elif msg.get_type() == "EKF_STATUS_REPORT":
            flags = msg.flags
            ekf_ok = bool(flags & MAV.EKF_ATTITUDE) and bool(flags & MAV.EKF_POS_HORIZ_ABS)
        elif msg.get_type() == "STATUSTEXT":
            log(f"STATUSTEXT: {msg.text}")
        if fix >= 3 and ekf_ok:
            log(f"GPS fix={fix}, EKF ok")
            return
    raise RuntimeError(f"no GPS/EKF ready after {timeout}s (fix={fix}, ekf={ekf_ok})")


def set_mode(m, name):
    log(f"setting mode {name}")
    mapping = m.mode_mapping() or {}
    if name not in mapping:
        raise RuntimeError(f"mode {name} not in mapping")
    target = mapping[name]
    m.set_mode_apm(name)
    deadline = time.time() + 10
    while time.time() < deadline:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb is not None and hb.custom_mode == target:
            log(f"{name} confirmed")
            return
    raise RuntimeError(f"{name} mode not confirmed")


def arm_and_takeoff(m, alt=2.0):
    log("arming")
    m.arducopter_arm()
    deadline = time.time() + 30
    while time.time() < deadline and not m.motors_armed():
        msg = m.recv_match(type=["HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=1)
        if msg is not None and msg.get_type() == "STATUSTEXT":
            log(f"STATUSTEXT: {msg.text}")
    if not m.motors_armed():
        raise RuntimeError("not armed")
    log("armed")
    log(f"takeoff to {alt} m")
    m.mav.command_long_send(
        m.target_system, m.target_component,
        MAV.MAV_CMD_NAV_TAKEOFF, 0,
        0, 0, 0, 0, 0, 0, alt,
    )
    deadline = time.time() + 60
    while time.time() < deadline:
        msg = m.recv_match(type=["LOCAL_POSITION_NED", "STATUSTEXT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            log(f"STATUSTEXT: {msg.text}")
            continue
        if -msg.z >= alt - 0.25:
            log(f"reached {(-msg.z):.2f} m")
            return
    raise RuntimeError("takeoff did not reach altitude")


def send_position(m, x, y, z):
    m.mav.set_position_target_local_ned_send(
        0, m.target_system, m.target_component,
        MAV.MAV_FRAME_LOCAL_NED, POSITION_ONLY,
        x, y, z,
        0, 0, 0, 0, 0, 0, 0, 0,
    )


def collect(m, duration, target, csv_path, resend_hz=5):
    rows = []
    t0 = time.monotonic()
    last_send = 0.0
    first_boot_ms = None
    last_boot_ms = None
    while time.monotonic() - t0 < duration:
        now = time.monotonic()
        if now - last_send >= 1.0 / resend_hz:
            send_position(m, *target)
            last_send = now
        msg = m.recv_match(
            type=["LOCAL_POSITION_NED", "ATTITUDE", "ATTITUDE_TARGET", "STATUSTEXT"],
            blocking=True, timeout=0.05,
        )
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            log(f"STATUSTEXT: {msg.text}")
            continue
        if msg.get_type() == "LOCAL_POSITION_NED":
            if first_boot_ms is None:
                first_boot_ms = msg.time_boot_ms
            last_boot_ms = msg.time_boot_ms
            t_sim = (msg.time_boot_ms - first_boot_ms) / 1000.0
            rows.append({
                "t": t_sim,
                "x": msg.x, "y": msg.y, "z": msg.z,
                "vx": msg.vx, "vy": msg.vy, "vz": msg.vz,
                "roll": None, "pitch": None, "yaw": None,
            })
        elif msg.get_type() == "ATTITUDE":
            if rows:
                rows[-1]["roll"] = msg.roll
                rows[-1]["pitch"] = msg.pitch
                rows[-1]["yaw"] = msg.yaw
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["t", "x", "y", "z", "vx", "vy", "vz", "roll", "pitch", "yaw"])
        w.writeheader()
        w.writerows(rows)
    sim_s = (last_boot_ms - first_boot_ms) / 1000.0 if first_boot_ms is not None else 0.0
    wall_s = time.monotonic() - t0
    log(f"collected {len(rows)} samples, sim={sim_s:.2f}s wall={wall_s:.2f}s ratio={sim_s/wall_s if wall_s else 0:.2f}x")
    return rows, sim_s, wall_s


def analyse(rows, baseline_x, step_x):
    if len(rows) < 10:
        raise RuntimeError("too few samples")
    delta = step_x - baseline_x
    t10 = t90 = None
    peak = -1e9
    settle_end = None
    for r in rows:
        frac = (r["x"] - baseline_x) / delta
        if t10 is None and frac >= 0.10:
            t10 = r["t"]
        if t90 is None and frac >= 0.90:
            t90 = r["t"]
        peak = max(peak, frac)
        if abs(r["x"] - step_x) > 0.05 * abs(delta):
            settle_end = r["t"]
    tail = [r["x"] for r in rows if r["t"] >= rows[-1]["t"] - 2.0]
    ss = statistics.fmean(tail) if tail else rows[-1]["x"]
    overshoot = max(0.0, (peak - 1.0) * 100.0)
    return {
        "rise_s": (t90 - t10) if (t10 is not None and t90 is not None) else None,
        "overshoot_pct": overshoot,
        "settling_s": settle_end,
        "ss_error_m": ss - step_x,
        "max_roll_deg": max(abs(math.degrees(r["roll"])) for r in rows if r["roll"] is not None),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="spike/out")
    ap.add_argument("--alt", type=float, default=2.0)
    ap.add_argument("--step", type=float, default=1.0)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    m = connect()
    request_streams(m)
    wait_gps_and_ekf(m)
    set_mode(m, "GUIDED")
    arm_and_takeoff(m, args.alt)

    log("hover stabilisation 4 s")
    time.sleep(4)
    while m.recv_match(blocking=False):
        pass

    # Drain and take a baseline hover target from current position.
    send_position(m, 0, 0, -args.alt)
    rows, _, _ = collect(m, 3.0, (0, 0, -args.alt), os.path.join(args.out, "hover.csv"))
    baseline_x = statistics.fmean(r["x"] for r in rows[-20:])
    baseline_y = statistics.fmean(r["y"] for r in rows[-20:])
    baseline_z = statistics.fmean(r["z"] for r in rows[-20:])
    log(f"baseline x={baseline_x:.3f} y={baseline_y:.3f} z={baseline_z:.3f}")

    step_x = baseline_x + args.step
    log(f"position step to x={step_x:.3f} (+{args.step} m)")
    t_step = time.monotonic()
    rows, sim_s, wall_s = collect(
        m, 12.0, (step_x, baseline_y, baseline_z),
        os.path.join(args.out, "step.csv"),
    )
    metrics = analyse(rows, baseline_x, step_x)
    metrics["step_wall_s"] = wall_s
    metrics["step_sim_s"] = sim_s
    metrics["ratio"] = sim_s / wall_s if wall_s else 0.0

    log("step metrics:")
    for k, v in metrics.items():
        log(f"  {k}: {v}")
    with open(os.path.join(args.out, "summary.txt"), "w") as f:
        for k, v in metrics.items():
            f.write(f"{k}: {v}\n")

    log("landing")
    m.mav.command_long_send(
        m.target_system, m.target_component,
        MAV.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0,
    )
    deadline = time.time() + 40
    while time.time() < deadline:
        msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=1)
        if msg is not None and -msg.z < 0.15:
            break
    m.arducopter_disarm()
    log("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
