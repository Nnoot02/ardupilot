#!/usr/bin/env python3
"""Named-scenario regression runner for the ArduPilot SITL + PyBullet spike.

One backend + SITL is started per run through ``sweep.start_backend`` /
``sweep.start_sitl``; flight helpers come from ``flight_test`` and
``rate_test``.  Each run writes ``<out>/<run_id>/summary.json`` and the
invocation writes a combined ``<out>/summary.csv``.

Scenarios
---------
hover_hold     hold (0, 0, -target) for duration; hover error metrics
position_step  hover, then step distance metres along axis n/e/d (x/y/z)
rate_step      body-rate step on roll/pitch/yaw with a ATC_RAT_*_P gain
wind_hold      hover under constant wind force with optional payload

Examples
--------
    python spike/scenario_runner.py --list
    python spike/scenario_runner.py --scenario wind_hold --dry-run
    python spike/scenario_runner.py --scenario hover_hold --duration 8 \
        --mass 0.981 --ixx 0.013 --iyy 0.013 --izz 0.020 \
        --threshold 'max_horiz_error_m<=0.35'
    python spike/scenario_runner.py --suite spike/scenarios/regression.json

Suite JSON shape (``params``, ``plant`` and ``thresholds`` are optional)::

    {
      "defaults": {
        "plant": {"mass_kg": 0.981, "ixx": 0.013, "iyy": 0.013, "izz": 0.020},
        "thresholds": {"settling_s": 3.0, "max_roll_deg": 25.0}
      },
      "runs": [
        {"name": "hover_calm", "scenario": "hover_hold",
         "params": {"duration": 10, "target": 2.0}},
        {"name": "step_f450", "scenario": "position_step",
         "params": {"distance": 1.0, "axis": "n"}},
        {"name": "rate_roll", "scenario": "rate_step",
         "params": {"axis": "roll", "rate": 0.5, "gain": 0.135}},
        {"name": "wind_payload", "scenario": "wind_hold",
         "plant": {"wind_n": 0.8, "payload_kg": 0.2},
         "thresholds": {"max_horiz_error_m": {"max": 1.0}}}
      ]
    }

Thresholds are ``metric <= value`` (max) or ``metric >= value`` (min).  In JSON
a bare number means max; ``{"min": x}`` / ``{"max": y}`` set either bound.
A missing or null metric fails its check.
"""

import argparse
import csv
import json
import math
import os
import re
import socket
import statistics
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import flight_test  # noqa: E402
import rate_test  # noqa: E402
import sweep  # noqa: E402
from flight_test import log  # noqa: E402

MAV = rate_test.MAV

DEFAULT_OUT = os.path.join(REPO, "spike", "out", "scenarios")
TAKEOFF_ALT = 2.0
POSITION_HOVER_S = 3.0
RATE_STEP_START = 1.0
RATE_STEP_END = 2.0
RATE_STEP_TOTAL = 4.0

POSITION_AXES = {"n": "x", "x": "x", "e": "y", "y": "y", "d": "z", "z": "z"}

# axis -> (ATC_RAT_*_P parameter, body-rate index, ATTITUDE angle, ATTITUDE rate)
RATE_AXES = {
    "roll": ("ATC_RAT_RLL_P", 0, "roll", "rollspeed"),
    "pitch": ("ATC_RAT_PIT_P", 1, "pitch", "pitchspeed"),
    "yaw": ("ATC_RAT_YAW_P", 2, "yaw", "yawspeed"),
}

PLANT_KEYS = ("seed", "mass_kg", "ixx", "iyy", "izz", "wind_n",
              "wind_dir_deg", "payload_kg", "imu_noise", "wind_mps", "plant")
PARAM_KEYS = ("duration", "target", "distance", "axis", "rate", "gain",
              "delay_ms", "dropout_start", "dropout_s", "hold_n", "hold_e")

# dest name -> actual CLI flag, for error messages
FLAG_NAMES: dict[str, str] = {
    "mass_kg": "--mass",
    "wind_n": "--wind",
    "wind_dir_deg": "--wind-dir",
    "payload_kg": "--payload",
    "imu_noise": "--imu-noise",
    "wind_mps": "--wind-mps",
    "plant": "--plant",
    "run_id": "--run-id",
}


def flag_name(key: str) -> str:
    return FLAG_NAMES.get(key, "--" + key.replace("_", "-"))


DEFAULT_PLANT = {
    "seed": 0,
    "mass_kg": 0.981,
    "ixx": 0.013,
    "iyy": 0.013,
    "izz": 0.020,
    "wind_n": 0.0,
    "wind_dir_deg": 0.0,
    "payload_kg": 0.0,
    "imu_noise": 0.0,
    "wind_mps": 0.0,
    "plant": "f450",
}


# --------------------------------------------------------------------------
# Metric helpers
# --------------------------------------------------------------------------

def hover_metrics(rows, target, sim_s, wall_s):
    """Position-hold metrics against a NED target."""
    if len(rows) < 5:
        raise RuntimeError("too few samples")
    ex = [r["x"] - target[0] for r in rows]
    ey = [r["y"] - target[1] for r in rows]
    ez = [r["z"] - target[2] for r in rows]
    horiz = [math.hypot(a, b) for a, b in zip(ex, ey)]
    rolls = [abs(math.degrees(r["roll"])) for r in rows if r["roll"] is not None]
    pitches = [abs(math.degrees(r["pitch"])) for r in rows if r["pitch"] is not None]
    return {
        "samples": len(rows),
        "mean_horiz_error_m": statistics.fmean(horiz),
        "rms_horiz_error_m": math.sqrt(statistics.fmean([e * e for e in horiz])),
        "max_horiz_error_m": max(horiz),
        "mean_vert_error_m": statistics.fmean([abs(e) for e in ez]),
        "max_vert_error_m": max(abs(e) for e in ez),
        "std_x_m": statistics.pstdev(ex),
        "std_y_m": statistics.pstdev(ey),
        "std_z_m": statistics.pstdev(ez),
        "max_roll_deg": max(rolls) if rolls else 0.0,
        "max_pitch_deg": max(pitches) if pitches else 0.0,
        "sim_s": sim_s,
        "wall_s": wall_s,
        "ratio": sim_s / wall_s if wall_s else 0.0,
    }


def clean_metrics(metrics):
    """Make per-run JSON strict: non-finite floats become null."""
    return {
        key: None if isinstance(value, float) and not math.isfinite(value) else value
        for key, value in metrics.items()
    }


# --------------------------------------------------------------------------
# Fly functions (called after GUIDED + takeoff)
# --------------------------------------------------------------------------

def fly_hover_hold(m, params, plant, outdir):
    target = (0.0, 0.0, -float(params["target"]))
    flight_test.send_position(m, *target)
    rows, sim_s, wall_s = flight_test.collect(
        m, float(params["duration"]), target,
        os.path.join(outdir, "hover.csv"),
    )
    metrics = hover_metrics(rows, target, sim_s, wall_s)
    sweep.land_and_disarm(m)
    return metrics


def fly_position_step(m, params, plant, outdir):
    alt = float(params["target"])
    target = (0.0, 0.0, -alt)
    flight_test.send_position(m, *target)
    hover, _, _ = flight_test.collect(
        m, POSITION_HOVER_S, target, os.path.join(outdir, "hover.csv"),
    )
    tail = hover[-20:]
    baseline = {k: statistics.fmean(r[k] for r in tail) for k in ("x", "y", "z")}

    key = POSITION_AXES[params["axis"]]
    step = dict(baseline)
    step[key] = baseline[key] + float(params["distance"])
    rows, sim_s, wall_s = flight_test.collect(
        m, float(params["duration"]), (step["x"], step["y"], step["z"]),
        os.path.join(outdir, "step.csv"),
    )
    # flight_test.analyse works on the "x" field; project the chosen axis into it.
    projected = [dict(r, x=r[key]) for r in rows]
    metrics = flight_test.analyse(projected, baseline[key], step[key])
    metrics.update({
        "axis": params["axis"],
        "distance_m": float(params["distance"]),
        "baseline_x": baseline["x"],
        "baseline_y": baseline["y"],
        "baseline_z": baseline["z"],
        "sim_s": sim_s,
        "wall_s": wall_s,
        "ratio": sim_s / wall_s if wall_s else 0.0,
    })
    sweep.land_and_disarm(m)
    return metrics


def send_body_rate(m, axis, rate):
    """Set a single body-rate component; other axes zero, thrust held."""
    rates = [0.0, 0.0, 0.0]
    rates[RATE_AXES[axis][1]] = rate
    m.mav.set_attitude_target_send(
        0, m.target_system, m.target_component,
        rate_test.RATE_ONLY, [0.0, 0.0, 0.0, 0.0],
        rates[0], rates[1], rates[2], rate_test.THRUST_HOLD,
    )


def collect_rate_axis(m, axis, rate_cmd, outdir):
    """Reuse rate_test.collect_rate for roll; same profile for pitch/yaw."""
    if axis == "roll":
        return rate_test.collect_rate(m, rate_cmd, outdir)

    _, _, angle_attr, rate_attr = RATE_AXES[axis]
    rows = []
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
        if t > RATE_STEP_TOTAL:
            break
        cmd = 0.0 if (t < RATE_STEP_START or t >= RATE_STEP_END) else rate_cmd
        if t >= next_send:
            send_body_rate(m, axis, cmd)
            next_send = t + 0.02
        rows.append({"t": t, "roll": getattr(msg, angle_attr),
                     "rate": getattr(msg, rate_attr), "cmd": cmd})

    path = os.path.join(outdir, "rate_step.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["t", "roll", "rate", "cmd"])
        w.writeheader()
        w.writerows(rows)
    return rows


def fly_rate_step(m, params, plant, outdir):
    axis = params["axis"]
    rate_cmd = float(params["rate"])
    t0 = time.monotonic()
    rows = collect_rate_axis(m, axis, rate_cmd, outdir)
    wall_s = time.monotonic() - t0
    metrics = rate_test.analyse_rate(rows, rate_cmd)
    axis_angle_deg = metrics.pop("max_roll_deg")
    metrics["max_axis_deg"] = axis_angle_deg
    if axis == "roll":
        # Keep the historical name for roll runs so shared thresholds still match.
        metrics["max_roll_deg"] = axis_angle_deg
    sim_s = rows[-1]["t"] if rows else 0.0
    metrics.update({
        "axis": axis,
        "gain": float(params["gain"]),
        "sim_s": sim_s,
        "wall_s": wall_s,
        "ratio": sim_s / wall_s if wall_s else 0.0,
    })
    rate_test.level_and_land(m)
    return metrics


# --------------------------------------------------------------------------
# Scenario registry
# --------------------------------------------------------------------------

SCENARIOS = {
    "hover_hold": {
        "help": "hold 0,0,-target for duration; hover error metrics",
        "params": {"duration": 10.0, "target": 2.0},
        "plant": {},
        "fly": fly_hover_hold,
    },
    "position_step": {
        "help": "hover, then step distance metres along axis",
        "params": {"duration": 12.0, "target": 2.0, "distance": 1.0, "axis": "n"},
        "plant": {},
        "fly": fly_position_step,
    },
    "rate_step": {
        "help": "body-rate step with an ATC_RAT_*_P gain",
        "params": {"axis": "roll", "rate": 0.5, "gain": 0.135},
        "plant": {},
        "fly": fly_rate_step,
    },
    "wind_hold": {
        "help": "hover under constant wind and payload",
        "params": {"duration": 10.0, "target": 2.0},
        "plant": {"wind_mps": 4.0, "payload_kg": 0.2},
        "fly": fly_hover_hold,
    },
    "vio_hold": {
        "help": "GPS-denied hold using injected VIO external nav",
        "params": {"duration": 15.0, "target": 2.0, "delay_ms": 0.0,
                   "dropout_start": 5.0, "dropout_s": 0.0,
                   "hold_n": 0.0, "hold_e": 0.0, "flow_fallback": 0.0},
        "plant": {},
        "fly": None,
    },
}


# --------------------------------------------------------------------------
# Validation / normalisation
# --------------------------------------------------------------------------

def safe_slug(value):
    slug = re.sub(r"[^A-Za-z0-9_.-]+", "-", str(value)).strip("-._")
    return slug or "run"


def coerce_plant(raw, where):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError(f"{where}: plant must be an object")
    out = {}
    for key, value in raw.items():
        if key not in PLANT_KEYS:
            raise ValueError(f"{where}: unknown plant option {key!r}")
        if key == "plant":
            if value not in ("linear", "f450"):
                raise ValueError(f"{where}: plant must be 'linear' or 'f450'")
            out[key] = value
            continue
        try:
            out[key] = int(value) if key == "seed" else float(value)
        except (TypeError, ValueError):
            raise ValueError(f"{where}: plant option {key!r} must be numeric")
        if key != "seed" and out[key] < 0:
            raise ValueError(f"{where}: plant option {key!r} must be >= 0")
    return out


def validate_plant(scenario, plant, where):
    """robot_spike overwrites the inertia diagonal whenever mass is overridden."""
    if plant["mass_kg"] > 0:
        missing = [key for key in ("ixx", "iyy", "izz") if plant[key] <= 0]
        if missing:
            raise ValueError(
                f"{where}: mass override needs positive "
                + ", ".join(flag_name(k) for k in missing)
                + " (robot_spike sets the inertia diagonal from them)"
            )


def validate_params(scenario, params):
    if "duration" in params and params["duration"] <= 0:
        raise ValueError(f"{scenario}: duration must be > 0")
    if "target" in params and params["target"] <= 0.2:
        raise ValueError(f"{scenario}: target altitude must be > 0.2 m")
    if "distance" in params and params["distance"] == 0:
        raise ValueError(f"{scenario}: distance must be non-zero")
    if "rate" in params and params["rate"] == 0:
        raise ValueError(f"{scenario}: rate must be non-zero")
    if "gain" in params and params["gain"] <= 0:
        raise ValueError(f"{scenario}: gain must be > 0")
    if "delay_ms" in params and not 0 <= params["delay_ms"] <= 100:
        raise ValueError(f"{scenario}: delay_ms must be 0..100")
    if "dropout_s" in params and params["dropout_s"] < 0:
        raise ValueError(f"{scenario}: dropout_s must be >= 0")
    if "dropout_start" in params and params["dropout_start"] < 0:
        raise ValueError(f"{scenario}: dropout_start must be >= 0")


def coerce_params(scenario, raw, where):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError(f"{where}: params must be an object")
    spec = SCENARIOS[scenario]["params"]
    params = dict(spec)
    for key, value in raw.items():
        if key not in spec:
            raise ValueError(f"{where}: {key!r} is not a {scenario} parameter")
        if key == "axis":
            allowed = POSITION_AXES if scenario == "position_step" else RATE_AXES
            if value not in allowed:
                raise ValueError(f"{where}: axis must be one of {sorted(allowed)}")
            params[key] = value
        else:
            try:
                params[key] = float(value)
            except (TypeError, ValueError):
                raise ValueError(f"{where}: {key!r} must be numeric")
    validate_params(scenario, params)
    return params


def normalize_thresholds(raw, where):
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError(f"{where}: thresholds must be an object")
    out = {}
    for metric, rule in raw.items():
        if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", str(metric)):
            raise ValueError(f"{where}: bad metric name {metric!r}")
        if isinstance(rule, (int, float)) and not isinstance(rule, bool):
            out[metric] = {"max": float(rule)}
        elif isinstance(rule, dict) and rule and set(rule) <= {"min", "max"}:
            try:
                out[metric] = {k: float(v) for k, v in rule.items()}
            except (TypeError, ValueError):
                raise ValueError(f"{where}: threshold for {metric!r} must be numeric")
        else:
            raise ValueError(
                f"{where}: threshold for {metric!r} must be a number or "
                '{"min": x} / {"max": y}'
            )
    return out


def parse_threshold_flags(entries):
    out = {}
    pattern = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*(<=|>=|=)\s*(\S+)\s*$")
    for entry in entries or []:
        for token in entry.split(","):
            if not token.strip():
                continue
            match = pattern.match(token)
            if not match:
                raise ValueError(f"bad --threshold {token!r}; use metric<=value or metric>=value")
            metric, op, value_text = match.groups()
            try:
                value = float(value_text)
            except ValueError:
                raise ValueError(f"bad --threshold value in {token!r}")
            if op == "<=":
                out[metric] = {"max": value}
            elif op == ">=":
                out[metric] = {"min": value}
            else:
                out[metric] = {"min": value, "max": value}
    return out


def load_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except OSError as exc:
        raise ValueError(f"cannot read {path}: {exc}")
    except json.JSONDecodeError as exc:
        raise ValueError(f"invalid JSON in {path}: {exc}")


def load_threshold_file(path):
    return normalize_thresholds(load_json(path), path)


def merge_thresholds(*dicts):
    out = {}
    for d in dicts:
        out.update(d)
    return out


def evaluate_thresholds(metrics, thresholds):
    checks = []
    for metric in sorted(thresholds):
        rule = thresholds[metric]
        value = metrics.get(metric)
        numeric = (isinstance(value, (int, float)) and not isinstance(value, bool)
                   and math.isfinite(float(value)))
        ok = numeric
        reasons = []
        if not numeric:
            reasons.append("missing or non-numeric")
        else:
            if "min" in rule and value < rule["min"]:
                ok = False
                reasons.append(f"< min {rule['min']:g}")
            if "max" in rule and value > rule["max"]:
                ok = False
                reasons.append(f"> max {rule['max']:g}")
        checks.append({
            "metric": metric,
            "value": value,
            "min": rule.get("min"),
            "max": rule.get("max"),
            "passed": ok,
            "reason": "; ".join(reasons) or None,
        })
    return checks, all(c["passed"] for c in checks)


# --------------------------------------------------------------------------
# Run construction
# --------------------------------------------------------------------------

def plant_case(name, plant):
    case = {
        "name": safe_slug(name),
        "seed": int(plant["seed"]),
        "wind_n": float(plant["wind_n"]),
        "wind_dir": float(plant["wind_dir_deg"]),
        "payload": float(plant["payload_kg"]),
        "imu_noise": float(plant["imu_noise"]),
        "plant": plant.get("plant", "f450"),
        "wind_mps": float(plant.get("wind_mps", 0.0)),
    }
    if plant["mass_kg"] > 0:
        case.update(mass_kg=float(plant["mass_kg"]),
                    ixx=float(plant["ixx"]),
                    iyy=float(plant["iyy"]),
                    izz=float(plant["izz"]))
    return case


def build_single_run(args, global_thresholds):
    scenario = args.scenario
    provided = {key: getattr(args, key) for key in PARAM_KEYS
                if getattr(args, key, None) is not None}
    unknown = set(provided) - set(SCENARIOS[scenario]["params"])
    if unknown:
        raise ValueError(
            f"{scenario}: {', '.join(flag_name(k) for k in sorted(unknown))} "
            "not valid for this scenario"
        )
    params = coerce_params(scenario, provided, f"--scenario {scenario}")

    cli_plant = coerce_plant(
        {key: getattr(args, key) for key in PLANT_KEYS
         if getattr(args, key, None) is not None},
        f"--scenario {scenario}",
    )
    plant = dict(DEFAULT_PLANT)
    plant.update(SCENARIOS[scenario]["plant"])
    plant.update(cli_plant)
    validate_plant(scenario, plant, f"--scenario {scenario}")

    return {
        "name": args.run_id or scenario,
        "scenario": scenario,
        "params": params,
        "plant": plant,
        "thresholds": global_thresholds,
    }


def build_suite_runs(path, global_thresholds):
    data = load_json(path)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: suite must be a JSON object")
    unknown = set(data) - {"description", "defaults", "runs"}
    if unknown:
        raise ValueError(f"{path}: unknown top-level keys {sorted(unknown)}")

    defaults = data.get("defaults") or {}
    if not isinstance(defaults, dict):
        raise ValueError(f"{path}: defaults must be an object")
    unknown = set(defaults) - {"description", "plant", "thresholds"}
    if unknown:
        raise ValueError(f"{path}: unknown defaults keys {sorted(unknown)}")
    default_plant = coerce_plant(defaults.get("plant") or {}, f"{path}: defaults.plant")
    default_thresholds = normalize_thresholds(
        defaults.get("thresholds") or {}, f"{path}: defaults.thresholds"
    )

    raw_runs = data.get("runs")
    if not isinstance(raw_runs, list) or not raw_runs:
        raise ValueError(f"{path}: runs must be a non-empty array")

    runs = []
    seen = set()
    for index, raw in enumerate(raw_runs):
        where = f"{path}: runs[{index}]"
        if not isinstance(raw, dict):
            raise ValueError(f"{where}: run must be an object")
        unknown = set(raw) - {"name", "description", "scenario", "params",
                              "plant", "thresholds"}
        if unknown:
            raise ValueError(f"{where}: unknown keys {sorted(unknown)}")

        scenario = raw.get("scenario")
        if scenario not in SCENARIOS:
            raise ValueError(f"{where}: scenario must be one of {sorted(SCENARIOS)}")
        name = raw.get("name") or f"{scenario}_{index + 1}"
        if name in seen:
            raise ValueError(f"{where}: duplicate run name {name!r}")
        seen.add(name)

        params = coerce_params(scenario, raw.get("params") or {}, f"{where}.params")
        plant = dict(DEFAULT_PLANT)
        plant.update(SCENARIOS[scenario]["plant"])
        plant.update(default_plant)
        plant.update(coerce_plant(raw.get("plant") or {}, f"{where}.plant"))
        validate_plant(scenario, plant, where)
        thresholds = merge_thresholds(
            default_thresholds,
            normalize_thresholds(raw.get("thresholds") or {}, f"{where}.thresholds"),
            global_thresholds,
        )
        runs.append({
            "name": name,
            "scenario": scenario,
            "params": params,
            "plant": plant,
            "thresholds": thresholds,
        })
    return runs


# --------------------------------------------------------------------------
# Execution
# --------------------------------------------------------------------------

def tcp_busy(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(0.25)
    try:
        return sock.connect_ex(("127.0.0.1", port)) == 0
    finally:
        sock.close()


def udp_busy(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("", port))
        return False
    except OSError:
        return True
    finally:
        sock.close()


def assert_ports_free(allow_busy):
    if allow_busy:
        return
    busy = []
    if tcp_busy(5760):
        busy.append("tcp/5760 (SITL MAVLink)")
    if udp_busy(9002):
        busy.append("udp/9002 (PyBullet backend)")
    if busy:
        raise RuntimeError(
            "port(s) already in use: " + ", ".join(busy)
            + "; stop the other SITL/backend or pass --allow-busy"
        )


def drain(m):
    while m.recv_match(blocking=False):
        pass


def vio_param_for(delay_ms, outdir, flow_fallback=False):
    """Copy vio.parm (or vio_flow.parm) and set VISO_DELAY_MS to match."""
    src = os.path.join(HERE, "vio_flow.parm" if flow_fallback else "vio.parm")
    with open(src) as f:
        text = f.read()
    text = re.sub(r"(?m)^VISO_DELAY_MS\s+\d+",
                  f"VISO_DELAY_MS   {int(round(delay_ms))}", text)
    path = os.path.join(outdir, f"vio_{int(round(delay_ms))}ms.parm")
    with open(path, "w") as f:
        f.write(text)
    return path


def fly_vio(spec, outdir):
    """Run vio_inject.py as the sole GCS; return EKF-vs-truth metrics."""
    params = spec["params"]
    delay = float(params["delay_ms"])
    flow_fallback = bool(params.get("flow_fallback", 0))
    parm = vio_param_for(delay, outdir, flow_fallback=flow_fallback)
    sitl = sitl_log = None
    try:
        sitl, sitl_log = sweep.start_sitl(
            os.path.join(outdir, "sitl.log"), speedup=1, parm=[sweep.PARM, parm]
        )
        cmd = [
            sys.executable, os.path.join(HERE, "vio_inject.py"),
            "--delay-ms", str(delay),
            "--duration", str(params["duration"]),
            "--alt", str(params["target"]),
            "--hold-n", str(params["hold_n"]),
            "--hold-e", str(params["hold_e"]),
            "--fallback-source-set", "2" if flow_fallback else "0",
            "--csv", os.path.join(outdir, "vio.csv"),
        ]
        if params["dropout_s"] > 0:
            cmd += ["--dropout", f"{params['dropout_start']:g}:{params['dropout_s']:g}"]
        proc = subprocess.run(cmd, cwd=REPO, capture_output=True, text=True,
                              timeout=float(params["duration"]) + 120)
        with open(os.path.join(outdir, "vio.log"), "w") as f:
            f.write(proc.stdout)
            f.write(proc.stderr)
        if proc.returncode != 0:
            tail = (proc.stderr or proc.stdout or "").strip().splitlines()[-5:]
            raise RuntimeError("vio_inject failed: " + " | ".join(tail))

        match = re.search(
            r"RMS 3D ([\d.]+) m, RMS horiz ([\d.]+) m, max 3D ([\d.]+) m",
            proc.stdout,
        )
        if not match:
            raise RuntimeError("could not parse VIO summary from injector output")
        samples = re.search(r"over (\d+) samples", proc.stdout)
        metrics = {
            "rms_3d_m": float(match.group(1)),
            "rms_horiz_m": float(match.group(2)),
            "max_3d_m": float(match.group(3)),
            "samples": int(samples.group(1)) if samples else 0,
            "landed": 1 if "changed to Land Mode" in proc.stdout else 0,
            "delay_ms": delay,
            "dropout_s": float(params["dropout_s"]),
            "flow_fallback": 1 if flow_fallback else 0,
            "duration_s": float(params["duration"]),
        }

        # Hold-phase metrics from the CSV, excluding the takeoff transient.
        csv_path = os.path.join(outdir, "vio.csv")
        if os.path.exists(csv_path):
            hold = []
            with open(csv_path) as f:
                for row in csv.DictReader(f):
                    if row.get("phase") != "HOLD":
                        continue
                    try:
                        hold.append((float(row["err_3d"]), float(row["err_h"])))
                    except (KeyError, TypeError, ValueError):
                        continue
            if hold:
                metrics["rms_3d_m"] = math.sqrt(
                    statistics.fmean([e * e for e, _ in hold]))
                metrics["rms_horiz_m"] = math.sqrt(
                    statistics.fmean([h * h for _, h in hold]))
                metrics["max_3d_m"] = max(e for e, _ in hold)
                metrics["samples"] = len(hold)
                metrics["metrics_phase"] = "HOLD"
        return metrics
    finally:
        if sitl is not None:
            sweep.stop(sitl, sitl_log)


def fly_run(spec, outdir):
    scenario = spec["scenario"]
    params = spec["params"]
    plant = spec["plant"]
    case = plant_case(spec["name"], plant)

    backend, backend_log = sweep.start_backend(
        case, os.path.join(outdir, "backend.log")
    )
    sitl = sitl_log = m = None
    try:
        if scenario == "vio_hold":
            return fly_vio(spec, outdir)
        sitl, sitl_log = sweep.start_sitl(os.path.join(outdir, "sitl.log"))
        m = sweep.connect_retry()
        flight_test.request_streams(m)
        if scenario == "rate_step":
            # ATTITUDE at 100 Hz for rate-loop metrics (as rate_test.run_gain).
            m.mav.command_long_send(
                m.target_system, m.target_component,
                MAV.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                MAV.MAVLINK_MSG_ID_ATTITUDE, 10000, 0, 0, 0, 0, 0,
            )
        flight_test.wait_gps_and_ekf(m)
        if scenario == "rate_step":
            sweep.set_param(m, RATE_AXES[params["axis"]][0], params["gain"])
        flight_test.set_mode(m, "GUIDED")
        flight_test.arm_and_takeoff(m, alt=float(params.get("target", TAKEOFF_ALT)))
        time.sleep(2.0)
        drain(m)
        return SCENARIOS[scenario]["fly"](m, params, plant, outdir)
    finally:
        if m is not None:
            try:
                m.close()
            except Exception:
                pass
        if sitl is not None:
            sweep.stop(sitl, sitl_log)
        sweep.stop(backend, backend_log)


def unique_run_dir(out_root, name):
    base = safe_slug(name)
    candidate = base
    index = 2
    while os.path.exists(os.path.join(out_root, candidate)):
        candidate = f"{base}-{index}"
        index += 1
    path = os.path.join(out_root, candidate)
    os.makedirs(path)
    return path


def now_iso():
    return time.strftime("%Y-%m-%dT%H:%M:%S%z")


def write_json(path, payload):
    with open(path, "w") as f:
        json.dump(payload, f, indent=2, sort_keys=True)


BASE_CSV_FIELDS = ["run_id", "scenario", "status", "passed",
                   "failed_checks", "error", "run_dir"]


def write_summary_csv(results, path):
    metric_keys = []
    for record in results:
        for key in record["metrics"]:
            if key not in metric_keys:
                metric_keys.append(key)
    metric_keys.sort()
    fields = BASE_CSV_FIELDS + list(PLANT_KEYS) + list(PARAM_KEYS)
    seen = set(fields)
    for key in metric_keys:
        if key not in seen:
            fields.append(key)
            seen.add(key)
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for record in results:
            row: dict[str, object] = {key: None for key in fields}
            row.update({
                "run_id": record["run_id"],
                "scenario": record["scenario"],
                "status": record["status"],
                "passed": record["passed"],
                "failed_checks": ";".join(
                    c["metric"] for c in record["checks"] if not c["passed"]
                ),
                "error": record["error"],
                "run_dir": record["run_dir"],
            })
            for key in PLANT_KEYS:
                row[key] = record["plant"].get(key)
            for key in PARAM_KEYS:
                row[key] = record["params"].get(key)
            for key in metric_keys:
                row[key] = record["metrics"].get(key)
            writer.writerow(row)


def execute_run(spec, out_root, allow_busy):
    outdir = unique_run_dir(out_root, spec["name"])
    run_id = os.path.basename(outdir)
    record = {
        "run_id": run_id,
        "name": spec["name"],
        "scenario": spec["scenario"],
        "started": now_iso(),
        "finished": None,
        "params": spec["params"],
        "plant": spec["plant"],
        "thresholds": spec["thresholds"],
        "status": "ok",
        "error": None,
        "metrics": {},
        "checks": [],
        "passed": False,
        "run_dir": os.path.relpath(outdir, REPO),
    }
    log(f"=== {run_id} scenario={spec['scenario']} -> {outdir}")
    try:
        assert_ports_free(allow_busy)
        last_error = None
        for attempt in range(2):
            try:
                record["metrics"] = clean_metrics(fly_run(spec, outdir))
                last_error = None
                break
            except Exception as exc:
                last_error = exc
                if attempt == 0:
                    log(f"run failed ({type(exc).__name__}: {exc}); retrying once")
                    time.sleep(2.0)
        if last_error is not None:
            raise last_error
    except Exception as exc:
        record["status"] = "error"
        record["error"] = f"{type(exc).__name__}: {exc}"
        log(f"run FAILED: {record['error']}")

    record["finished"] = now_iso()
    checks, checks_ok = evaluate_thresholds(record["metrics"], spec["thresholds"])
    record["checks"] = checks
    record["passed"] = record["status"] == "ok" and checks_ok
    write_json(os.path.join(outdir, "summary.json"), record)

    failed = [c for c in checks if not c["passed"]]
    detail = "ok" if not failed else "failed: " + ", ".join(
        f"{c['metric']} ({c['reason']})" for c in failed
    )
    log(f"{'PASS' if record['passed'] else 'FAIL'} {run_id}: {detail}")
    return record


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------

def build_parser():
    ap = argparse.ArgumentParser(
        description="Named-scenario regression runner over SITL + PyBullet.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "examples:\n"
            "  python spike/scenario_runner.py --list\n"
            "  python spike/scenario_runner.py --scenario hover_hold --dry-run\n"
            "  python spike/scenario_runner.py --scenario position_step "
            "--distance 1.0 --axis n\n"
            "  python spike/scenario_runner.py --suite spike/scenarios/regression.json\n"
        ),
    )
    ap.add_argument("--scenario", choices=sorted(SCENARIOS),
                    help="single scenario to fly")
    ap.add_argument("--suite", metavar="JSON",
                    help="run every scenario in a suite JSON file")
    ap.add_argument("--list", dest="list_scenarios", action="store_true",
                    help="list scenarios and defaults, then exit")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the resolved run plan without starting processes")
    ap.add_argument("--out", default=DEFAULT_OUT,
                    help=f"output root (default: {os.path.relpath(DEFAULT_OUT, REPO)})")
    ap.add_argument("--run-id", default=None,
                    help="single-run directory name (default: scenario name)")
    ap.add_argument("--threshold", action="append", default=[],
                    metavar="METRIC<=VALUE",
                    help="pass/fail bound; repeat or comma-separate")
    ap.add_argument("--thresholds", metavar="JSON",
                    help="threshold JSON mapping metric to number or {min,max}")
    ap.add_argument("--allow-busy", action="store_true",
                    help="skip the tcp/5760 + udp/9002 collision preflight")

    flight = ap.add_argument_group("scenario parameters")
    flight.add_argument("--duration", type=float, default=None,
                        help="hover/wind/position duration, wall seconds")
    flight.add_argument("--target", type=float, default=None,
                        help="hold/takeoff altitude, metres AGL")
    flight.add_argument("--distance", type=float, default=None,
                        help="position step distance, metres")
    flight.add_argument("--axis", default=None,
                        help="position axis n/e/d (or x/y/z); rate axis roll/pitch/yaw")
    flight.add_argument("--rate", type=float, default=None,
                        help="rate step amplitude, rad/s")
    flight.add_argument("--gain", type=float, default=None,
                        help="ATC_RAT_<axis>_P gain for rate_step")

    plant = ap.add_argument_group("plant parameters")
    plant.add_argument("--mass", dest="mass_kg", type=float, default=None,
                       help="total mass override, kg")
    plant.add_argument("--ixx", type=float, default=None, help="Ixx, kg m^2")
    plant.add_argument("--iyy", type=float, default=None, help="Iyy, kg m^2")
    plant.add_argument("--izz", type=float, default=None, help="Izz, kg m^2")
    plant.add_argument("--wind", dest="wind_n", type=float, default=None,
                       help="constant wind force, N (legacy linear plant)")
    plant.add_argument("--wind-mps", dest="wind_mps", type=float, default=None,
                       help="wind speed for the F450 plant model, m/s")
    plant.add_argument("--plant", choices=["linear", "f450"], default=None,
                       help="thrust/drag plant (default: f450)")
    plant.add_argument("--wind-dir", dest="wind_dir_deg", type=float, default=None,
                       help="wind direction, degrees")
    plant.add_argument("--payload", dest="payload_kg", type=float, default=None,
                       help="extra payload mass, kg")
    plant.add_argument("--imu-noise", dest="imu_noise", type=float, default=None,
                       help="gyro noise sigma, rad/s")
    plant.add_argument("--seed", type=int, default=None,
                       help="backend disturbance/noise seed")
    return ap


def print_scenarios():
    print("scenarios:")
    for name in sorted(SCENARIOS):
        spec = SCENARIOS[name]
        print(f"  {name:14s} {spec['help']}")
        defaults = ", ".join(f"{k}={v:g}" if isinstance(v, float) else f"{k}={v}"
                             for k, v in spec["params"].items())
        print(f"  {'':14s} params: {defaults}")
        if spec["plant"]:
            plant = ", ".join(f"{k}={v:g}" for k, v in spec["plant"].items())
            print(f"  {'':14s} plant defaults: {plant}")


def main(argv=None):
    ap = build_parser()
    args = ap.parse_args(argv)

    if args.list_scenarios:
        print_scenarios()
        return 0
    if args.suite and args.scenario:
        ap.error("use --scenario or --suite, not both")
    if not args.suite and not args.scenario:
        ap.error("one of --scenario, --suite or --list is required")

    try:
        global_thresholds = merge_thresholds(
            load_threshold_file(args.thresholds) if args.thresholds else {},
            parse_threshold_flags(args.threshold),
        )
        if args.suite:
            offenders = [key for key in PARAM_KEYS + PLANT_KEYS + ("run_id",)
                         if getattr(args, key, None) is not None]
            if offenders:
                ap.error("--suite defines its own runs; not allowed with --suite: "
                         + ", ".join(flag_name(k) for k in offenders))
            runs = build_suite_runs(args.suite, global_thresholds)
        else:
            runs = [build_single_run(args, global_thresholds)]
    except ValueError as exc:
        ap.error(str(exc))

    if args.dry_run:
        print(json.dumps({
            "dry_run": True,
            "out": args.out,
            "runs": runs,
        }, indent=2, sort_keys=True))
        return 0

    os.makedirs(args.out, exist_ok=True)
    results = []
    for spec in runs:
        results.append(execute_run(spec, args.out, args.allow_busy))
        write_summary_csv(results, os.path.join(args.out, "summary.csv"))

    print("\nSCENARIO SUMMARY")
    for record in results:
        if record["status"] != "ok":
            print(f"ERROR {record['run_id']:24s} {record['scenario']:14s} "
                  f"{record['error']}")
        else:
            print(f"{'PASS' if record['passed'] else 'FAIL'}  "
                  f"{record['run_id']:24s} {record['scenario']:14s} "
                  f"{len(record['checks']) - sum(not c['passed'] for c in record['checks'])}"
                  f"/{len(record['checks'])} checks")
    print(f"\nwrote {os.path.join(args.out, 'summary.csv')}")
    return 0 if all(r["passed"] for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
