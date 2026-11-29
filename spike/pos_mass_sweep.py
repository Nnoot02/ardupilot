#!/usr/bin/env python3
"""PSC_NE_VEL_P position sweep at 0.981 kg and 1.27 kg F450 plants."""

import argparse
import csv
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import sweep  # noqa: E402
from flight_test import log  # noqa: E402

CASES = [
    dict(name="f450_981", seed=1, wind_n=0.0, wind_dir=0.0, payload=0.0,
         imu_noise=0.003, mass_kg=0.981,
         ixx=0.013, iyy=0.013, izz=0.020),
    dict(name="f450_1270", seed=1, wind_n=0.0, wind_dir=0.0, payload=0.0,
         imu_noise=0.003, mass_kg=1.27,
         ixx=0.0168, iyy=0.0168, izz=0.0259),
]
VELS = [1.0, 2.0, 3.0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vels", default=",".join(str(v) for v in VELS))
    args = ap.parse_args()
    vels = [float(v) for v in args.vels.split(",")]
    results = []
    for case in CASES:
        for vel in vels:
            try:
                m = sweep.run_one(case, vel)
            except Exception as exc:
                log(f"position mass sweep FAILED case={case['name']} vel={vel}: {exc}")
                continue
            m["mass_kg"] = case["mass_kg"]
            m["ixx"] = case["ixx"]
            m["iyy"] = case["iyy"]
            m["izz"] = case["izz"]
            results.append(m)

    path = os.path.join(sweep.OUT, "summary_mass.csv")
    fields = ["mass_kg", "vel_p", "rise_s", "overshoot_pct", "settling_s",
              "ss_error_m", "max_roll_deg", "ratio", "case"]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in results:
            w.writerow({k: r.get(k) for k in fields})

    print("\nMASS POSITION SWEEP")
    for r in results:
        rise = r["rise_s"] if r["rise_s"] is not None else float("nan")
        settle = r["settling_s"] if r["settling_s"] is not None else float("nan")
        print(f"mass={r['mass_kg']:.3f} vel={r['vel_p']:.2f} "
              f"rise={rise:.3f} over={r['overshoot_pct']:.2f}% "
              f"settle={settle:.3f} ss={r['ss_error_m']*1000:.1f}mm "
              f"roll={r['max_roll_deg']:.1f} ratio={r['ratio']:.2f}x")
    print(f"\nwrote {path}")


if __name__ == "__main__":
    main()
