#!/usr/bin/env python3
"""Sweep PSC_NE_VEL_P across disturbance cases on ArduPilot SITL + PyBullet."""

import argparse
import csv
import json
import os
import signal
import statistics
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from pymavlink import mavutil  # noqa: E402
from flight_test import (  # noqa: E402
    analyse,
    arm_and_takeoff,
    collect,
    connect,
    log,
    request_streams,
    send_position,
    set_mode,
    wait_gps_and_ekf,
)

MAV = mavutil.mavlink

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARM = os.path.join(REPO, "spike", "spike.parm")
OUT = os.path.join(REPO, "spike", "out", "sweep")

CASES = [
    dict(name="calm", seed=1, wind_n=0.0, wind_dir=0.0, payload=0.0, imu_noise=0.003),
    dict(name="wind_light", seed=2, wind_n=0.4, wind_dir=45.0, payload=0.10, imu_noise=0.005),
    dict(name="wind_payload", seed=3, wind_n=0.8, wind_dir=135.0, payload=0.20, imu_noise=0.005),
]
VEL_PS = [1.0, 2.0, 3.0]


def set_param(m, name, value, timeout=10):
    m.mav.param_set_send(
        m.target_system, m.target_component, name.encode(), float(value),
        MAV.PARAM_TYPE_REAL32 if hasattr(MAV, "PARAM_TYPE_REAL32") else MAV.MAV_PARAM_TYPE_REAL32,
    )
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg is None:
            continue
        pid = msg.param_id
        if isinstance(pid, bytes):
            pid = pid.decode(errors="ignore")
        if pid.split("\x00")[0] == name and abs(msg.param_value - value) < 1e-4:
            log(f"{name} = {msg.param_value}")
            return
    raise RuntimeError(f"param {name} not confirmed at {value}")


def land_and_disarm(m, timeout=40):
    m.mav.command_long_send(
        m.target_system, m.target_component,
        MAV.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0,
    )
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = m.recv_match(type=["LOCAL_POSITION_NED", "STATUSTEXT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            continue
        if -msg.z < 0.15:
            break
    m.arducopter_disarm()
    deadline = time.time() + 15
    while time.time() < deadline and m.motors_armed():
        m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
    time.sleep(1.0)


def start_backend(case, log_path):
    cmd = [
        sys.executable, "spike/robot_spike.py",
        "--vehicle", "iris", "--nogui", "--fps", "400",
        "--seed", str(case["seed"]),
        "--wind-n", str(case["wind_n"]),
        "--wind-dir-deg", str(case["wind_dir"]),
        "--payload-kg", str(case["payload"]),
        "--imu-noise", str(case["imu_noise"]),
    ]
    if case.get("mass_kg"):
        cmd += ["--mass-kg", str(case["mass_kg"]),
                "--ixx", str(case["ixx"]),
                "--iyy", str(case["iyy"]),
                "--izz", str(case["izz"])]
    if case.get("plant"):
        cmd += ["--plant", case["plant"]]
    if case.get("wind_mps"):
        cmd += ["--wind-mps", str(case["wind_mps"])]
    logf = open(log_path, "w")
    proc = subprocess.Popen(cmd, cwd=REPO, stdout=logf, stderr=subprocess.STDOUT,
                            start_new_session=True)
    time.sleep(2.0)
    return proc, logf


def start_sitl(log_path, speedup=10, parm=(PARM,)):
    env = os.environ.copy()
    env["PATH"] = os.path.join(REPO, ".venv", "bin") + ":" + env["PATH"]
    if isinstance(parm, str):
        parm = [parm]
    cmd = [
        sys.executable, "Tools/autotest/sim_vehicle.py",
        "-v", "ArduCopter", "-f", "quad",
        "--model", "JSON:127.0.0.1",
        "--no-rebuild", "--no-mavproxy", "--wipe-eeprom",
        f"--speedup={speedup:g}",
    ]
    for p in parm:
        cmd.append(f"--add-param-file={p}")
    logf = open(log_path, "w")
    proc = subprocess.Popen(cmd, cwd=REPO, env=env, stdout=logf,
                            stderr=subprocess.STDOUT, start_new_session=True)
    return proc, logf


def connect_retry(timeout=90):
    deadline = time.time() + timeout
    last = None
    while time.time() < deadline:
        try:
            return connect(timeout=10)
        except Exception as exc:  # connection refused while SITL boots
            last = exc
            time.sleep(1.0)
    raise RuntimeError(f"SITL did not accept TCP 5760: {last}")


def stop(proc, logf):
    for sig in (signal.SIGTERM, signal.SIGKILL):
        if proc.poll() is not None:
            break
        try:
            os.killpg(os.getpgid(proc.pid), sig)
        except ProcessLookupError:
            break
        try:
            proc.wait(timeout=5)
            break
        except subprocess.TimeoutExpired:
            continue
    logf.close()


def fly_one(m, vel_p, outdir):
    os.makedirs(outdir, exist_ok=True)
    set_param(m, "PSC_NE_VEL_P", vel_p)
    set_mode(m, "GUIDED")
    arm_and_takeoff(m, alt=2.0)
    time.sleep(2.0)
    while m.recv_match(blocking=False):
        pass

    send_position(m, 0, 0, -2.0)
    hover, _, _ = collect(m, 2.0, (0, 0, -2.0), os.path.join(outdir, "hover.csv"))
    baseline_x = statistics.fmean(r["x"] for r in hover[-10:])
    baseline_y = statistics.fmean(r["y"] for r in hover[-10:])
    baseline_z = statistics.fmean(r["z"] for r in hover[-10:])
    if abs(baseline_z + 2.0) > 0.3 or abs(baseline_x) > 1.0 or abs(baseline_y) > 1.0:
        raise RuntimeError(
            f"bad hover state x={baseline_x:.2f} y={baseline_y:.2f} z={baseline_z:.2f}"
        )

    step_x = baseline_x + 1.0
    rows, sim_s, wall_s = collect(
        m, 8.0, (step_x, baseline_y, baseline_z),
        os.path.join(outdir, "step.csv"),
    )
    metrics = analyse(rows, baseline_x, step_x)
    metrics.update(vel_p=vel_p, sim_s=sim_s, wall_s=wall_s,
                   ratio=sim_s / wall_s if wall_s else 0.0,
                   baseline_x=baseline_x, baseline_y=baseline_y,
                   baseline_z=baseline_z)
    with open(os.path.join(outdir, "summary.json"), "w") as f:
        json.dump(metrics, f, indent=2)
    land_and_disarm(m)
    return metrics


def run_one(case, vel):
    outdir = os.path.join(OUT, case["name"], f"vel{vel:g}")
    os.makedirs(outdir, exist_ok=True)
    backend, blog = start_backend(case, os.path.join(outdir, "backend.log"))
    sitl, slog = start_sitl(os.path.join(outdir, "sitl.log"))
    m = None
    try:
        m = connect_retry()
        request_streams(m)
        wait_gps_and_ekf(m)
        log(f"case={case['name']} PSC_NE_VEL_P={vel} -> {outdir}")
        metrics = fly_one(m, vel, outdir)
        metrics.update(case=case["name"], seed=case["seed"],
                       wind_n=case["wind_n"], payload=case["payload"])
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
    ap.add_argument("--cases", default=",".join(c["name"] for c in CASES))
    ap.add_argument("--vels", default=",".join(str(v) for v in VEL_PS))
    args = ap.parse_args()
    wanted = set(args.cases.split(","))
    vels = [float(v) for v in args.vels.split(",")]
    cases = [c for c in CASES if c["name"] in wanted]
    if not cases:
        raise SystemExit("no matching cases")

    os.makedirs(OUT, exist_ok=True)
    results = []
    for case in cases:
        for vel in vels:
            try:
                results.append(run_one(case, vel))
            except Exception as exc:
                log(f"flight FAILED case={case['name']} vel={vel}: {exc}")

    path = os.path.join(OUT, "summary.csv")
    fields = ["case", "seed", "wind_n", "payload", "vel_p", "rise_s",
              "overshoot_pct", "settling_s", "ss_error_m", "max_roll_deg", "ratio"]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in results:
            w.writerow({k: r.get(k) for k in fields})
    print("\nSWEEP SUMMARY")
    for r in results:
        rise = r["rise_s"] if r["rise_s"] is not None else float("nan")
        settle = r["settling_s"] if r["settling_s"] is not None else float("nan")
        print(f"{r['case']:12s} vel={r['vel_p']:.1f} "
              f"rise={rise:.3f} over={r['overshoot_pct']:.2f}% "
              f"settle={settle:.3f} ss={r['ss_error_m']:.4f} "
              f"roll={r['max_roll_deg']:.2f} ratio={r['ratio']:.2f}x")
    print(f"\nwrote {path}")


if __name__ == "__main__":
    main()
