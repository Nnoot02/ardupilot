#!/usr/bin/env python3
"""Firmware behaviour regression suite for ArduPilot Copter SITL.

Plant-independent checks that exercise the firmware's own arming, GUIDED,
failsafe and mode-transition paths. Each test boots a fresh SITL so parameter
state cannot leak between cases.

Usage:
    .venv/bin/python spike/firmware_regression.py
    .venv/bin/python spike/firmware_regression.py --only arming,rc_failsafe
"""

import argparse
import csv
import json
import os
import subprocess
import sys
import time

from pymavlink import mavutil

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import flight_test  # noqa: E402
import sweep  # noqa: E402

MAV = mavutil.mavlink
REGRESSION_PARM = os.path.join(HERE, "regression.parm")
EKF_SUITE = os.path.join(HERE, "scenarios", "ekf_failsafe.json")


def log(msg):
    print(f"[reg] {msg}", flush=True)


def backend_case():
    return {
        "seed": 1,
        "wind_n": 0.0,
        "wind_dir": 0.0,
        "payload": 0.0,
        "imu_noise": 0.0,
        "plant": "f450",
        "mass_kg": 0.981,
        "ixx": 0.013,
        "iyy": 0.013,
        "izz": 0.020,
    }


def start_stack(outdir, parm=REGRESSION_PARM):
    backend, backend_log = sweep.start_backend(
        backend_case(), os.path.join(outdir, "backend.log")
    )
    sitl = sitl_log = m = None
    try:
        sitl, sitl_log = sweep.start_sitl(
            os.path.join(outdir, "sitl.log"), speedup=1, parm=(parm,)
        )
        m = sweep.connect_retry()
        flight_test.request_streams(m)
        flight_test.wait_gps_and_ekf(m)
        return backend, backend_log, sitl, sitl_log, m
    except Exception:
        if m is not None:
            m.close()
        if sitl is not None:
            sweep.stop(sitl, sitl_log)
        sweep.stop(backend, backend_log)
        raise


def stop_stack(stack):
    backend, backend_log, sitl, sitl_log, m = stack
    try:
        m.close()
    except Exception:
        pass
    sweep.stop(sitl, sitl_log)
    sweep.stop(backend, backend_log)


def collect_status(m, seconds):
    texts = []
    deadline = time.time() + seconds
    while time.time() < deadline:
        msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=0.5)
        if msg is not None:
            texts.append(msg.text)
    return texts


def wait_mode(m, name, timeout=10.0):
    mapping = m.mode_mapping() or {}
    if name not in mapping:
        raise RuntimeError(f"mode {name} not in mapping")
    target = mapping[name]
    deadline = time.time() + timeout
    while time.time() < deadline:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb is not None and hb.custom_mode == target:
            return True
    return False


def current_mode(m, timeout=2.0):
    hb = None
    msg = m.recv_match(type="HEARTBEAT", blocking=False)
    while msg is not None:
        hb = msg
        msg = m.recv_match(type="HEARTBEAT", blocking=False)
    if hb is None:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=timeout)
    if hb is None:
        return None
    for name, value in (m.mode_mapping() or {}).items():
        if value == hb.custom_mode:
            return name
    return f"mode-{hb.custom_mode}"


def wait_disarmed(m, timeout=10.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb is not None and not (hb.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED):
            return True
    return False


def test_arming(m):
    # Battery below BATT_ARM_VOLT must be rejected, then accepted at 12.6 V.
    flight_test.set_mode(m, "GUIDED")
    sweep.set_param(m, "SIM_BATT_VOLTAGE", 9.0)
    time.sleep(1.0)
    m.arducopter_arm()
    texts = collect_status(m, 3.0)
    armed_bad = bool(m.motors_armed())
    if armed_bad:
        return False, "armed with 9.0 V (BATT_ARM_VOLT 10.5)", texts
    if not any("below minimum arming voltage" in t.lower() for t in texts):
        return False, "9.0 V rejected without the battery voltage reason", texts

    sweep.set_param(m, "SIM_BATT_VOLTAGE", 12.6)
    time.sleep(2.0)
    flight_test.set_mode(m, "GUIDED")
    flight_test.arm_and_takeoff(m, alt=1.0)
    armed_good = bool(m.motors_armed())
    sweep.land_and_disarm(m, timeout=30)
    detail = "rejected at 9.0 V; armed at 12.6 V"
    return armed_good, detail, texts


def test_guided_timeout(m):
    flight_test.set_mode(m, "GUIDED")
    flight_test.arm_and_takeoff(m, alt=2.0)
    type_mask = 0b0000111111000111  # use velocity, ignore position/accel/yaw
    t_end = time.monotonic() + 1.2
    peak = 0.0
    while time.monotonic() < t_end:
        m.mav.set_position_target_local_ned_send(
            0, m.target_system, m.target_component,
            MAV.MAV_FRAME_LOCAL_NED, type_mask,
            0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0,
        )
        msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=False)
        while msg is not None:
            peak = max(peak, (msg.vx ** 2 + msg.vy ** 2) ** 0.5)
            msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=False)
        time.sleep(0.05)
    time.sleep(2.5)
    latest = None
    msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=False)
    while msg is not None:
        latest = msg
        msg = m.recv_match(type="LOCAL_POSITION_NED", blocking=False)
    if latest is None:
        return False, "no LOCAL_POSITION_NED after timeout", []
    speed = (latest.vx ** 2 + latest.vy ** 2) ** 0.5
    mode = current_mode(m)
    passed = mode == "GUIDED" and peak > 0.5 and speed < 0.35
    detail = (f"peak={peak:.2f} m/s, mode={mode}, "
              f"|v|={speed:.3f} m/s after GUID_TIMEOUT=1.0")
    return passed, detail, []


def test_rc_failsafe(m):
    flight_test.set_mode(m, "GUIDED")
    flight_test.arm_and_takeoff(m, alt=2.0)
    sweep.set_param(m, "SIM_RC_FAIL", 1)
    ok = wait_mode(m, "RTL", timeout=10.0)
    texts = collect_status(m, 1.0)
    sweep.set_param(m, "SIM_RC_FAIL", 0)
    if not ok:
        return False, f"mode={current_mode(m)} after RC fail", texts
    flight_test.set_mode(m, "GUIDED")
    return True, "RC fail -> RTL", texts


def test_battery_failsafe(m):
    flight_test.set_mode(m, "GUIDED")
    flight_test.arm_and_takeoff(m, alt=2.0)
    sweep.set_param(m, "SIM_BATT_VOLTAGE", 9.0)
    ok = wait_mode(m, "LAND", timeout=10.0)
    texts = collect_status(m, 1.0)
    if not ok:
        return False, f"mode={current_mode(m)} after 9.0 V", texts
    return True, "low battery -> LAND", texts


def test_mode_transitions(m):
    flight_test.set_mode(m, "GUIDED")
    flight_test.arm_and_takeoff(m, alt=2.0)
    seen = []
    for name in ("LOITER", "GUIDED", "RTL", "LAND"):
        try:
            flight_test.set_mode(m, name)
            ok = True
        except Exception as exc:
            ok = False
            seen.append(f"{name}=False({exc})")
        if ok:
            seen.append(f"{name}=True")
        if not ok:
            return False, "; ".join(seen), []
    return True, "; ".join(seen), []


def test_ekf_failsafe(outdir):
    """Run the no-flow VIO dropout suite; Land is the expected outcome."""
    out = outdir
    cmd = [
        sys.executable, os.path.join(HERE, "scenario_runner.py"),
        "--suite", EKF_SUITE, "--out", out,
    ]
    proc = subprocess.run(cmd, cwd=REPO, capture_output=True, text=True)
    summary = os.path.join(out, "summary.csv")
    if not os.path.exists(summary):
        return False, f"no summary; rc={proc.returncode}: {proc.stdout[-400:]}", []
    with open(summary) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return False, "empty summary", []
    row = rows[0]
    passed = str(row.get("passed")).lower() == "true" and row.get("landed") == "1"
    detail = f"landed={row.get('landed')}, passed={row.get('passed')}"
    return passed, detail, []


TESTS = {
    "arming": test_arming,
    "guided_timeout": test_guided_timeout,
    "rc_failsafe": test_rc_failsafe,
    "battery_failsafe": test_battery_failsafe,
    "mode_transitions": test_mode_transitions,
}
ORDER = ["arming", "guided_timeout", "rc_failsafe", "battery_failsafe",
         "mode_transitions"]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--only", help="comma-separated test names")
    parser.add_argument("--out", default=os.path.join(HERE, "out", "firmware_regression"))
    parser.add_argument("--skip-ekf", action="store_true")
    args = parser.parse_args(argv)

    only = set(args.only.split(",")) if args.only else set(ORDER)
    known = set(ORDER) | {"ekf_failsafe"}
    unknown = only - known
    if unknown:
        parser.error("unknown test(s): " + ", ".join(sorted(unknown)))
    os.makedirs(args.out, exist_ok=True)
    results = []

    for name in ORDER:
        if name not in only:
            continue
        outdir = os.path.join(args.out, name)
        os.makedirs(outdir, exist_ok=True)
        log(f"=== {name}")
        stack = start_stack(outdir)
        try:
            passed, detail, texts = TESTS[name](stack[-1])
        except Exception as exc:
            passed, detail, texts = False, f"ERROR: {exc}", []
        finally:
            stop_stack(stack)
        log(f"{'PASS' if passed else 'FAIL'} {name}: {detail}")
        for text in texts[-8:]:
            log(f"  STATUSTEXT: {text}")
        results.append((name, passed, detail))

    if not args.skip_ekf and (args.only is None or "ekf_failsafe" in only):
        outdir = os.path.join(args.out, "ekf_failsafe")
        os.makedirs(outdir, exist_ok=True)
        log("=== ekf_failsafe")
        passed, detail, texts = test_ekf_failsafe(outdir)
        log(f"{'PASS' if passed else 'FAIL'} ekf_failsafe: {detail}")
        results.append(("ekf_failsafe", passed, detail))

    with open(os.path.join(args.out, "summary.json"), "w") as f:
        json.dump(
            [{"test": name, "passed": passed, "detail": detail}
             for name, passed, detail in results],
            f, indent=2,
        )

    print("\nFIRMWARE REGRESSION SUMMARY")
    for name, passed, detail in results:
        print(f"{'PASS' if passed else 'FAIL'}  {name:18s} {detail}")
    failed = sum(1 for _, ok, _ in results if not ok)
    print(f"\n{len(results) - failed}/{len(results)} passed")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
