#!/usr/bin/env python3
"""Aggregate the PSC_NE_VEL_P sweep into a table and a plot."""

import csv
import os
import statistics
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
SWEEP = os.path.join(HERE, "out", "sweep")
CASES = ["calm", "wind_light", "wind_payload"]


def main():
    rows = list(csv.DictReader(open(os.path.join(SWEEP, "summary.csv"))))
    if not rows:
        raise SystemExit("no sweep rows")
    for r in rows:
        r["vel_p"] = float(r["vel_p"])
        for k in ("rise_s", "overshoot_pct", "settling_s", "ss_error_m",
                  "max_roll_deg", "ratio"):
            r[k] = float(r[k]) if r[k] not in ("", "None") else float("nan")
        r["stable"] = float(r["max_roll_deg"]) < 60.0

    vels = sorted({r["vel_p"] for r in rows})
    print("per-run  (* = unstable, excluded from means)")
    print(f"{'case':14s} {'vel':>4s} {'rise':>6s} {'over%':>7s} "
          f"{'settle':>7s} {'ss_mm':>7s} {'roll':>6s} {'ratio':>6s} flag")
    for r in sorted(rows, key=lambda x: (CASES.index(x["case"]), x["vel_p"])):
        print(f"{r['case']:14s} {r['vel_p']:4.1f} {r['rise_s']:6.3f} "
              f"{r['overshoot_pct']:7.2f} {r['settling_s']:7.3f} "
              f"{r['ss_error_m']*1000:7.1f} {r['max_roll_deg']:6.2f} "
              f"{r['ratio']:6.2f} {'*' if not r['stable'] else ''}")

    print("\nmean across stable cases")
    print(f"{'vel':>4s} {'rise':>6s} {'over%':>7s} {'settle':>7s} "
          f"{'ss_mm':>7s} {'roll':>6s} {'ratio':>6s} {'n':>2s}")
    means = {}
    for v in vels:
        sub = [r for r in rows if r["vel_p"] == v and r["stable"]]
        if not sub:
            means[v] = {"n": 0}
            print(f"{v:4.1f} {'--':>6s} {'--':>7s} {'--':>7s} {'--':>7s} "
                  f"{'--':>6s} {'--':>6s}  0")
            continue
        means[v] = {
            "rise": statistics.fmean([float(r["rise_s"]) for r in sub]),
            "over": statistics.fmean([float(r["overshoot_pct"]) for r in sub]),
            "settle": statistics.fmean([float(r["settling_s"]) for r in sub]),
            "ss": statistics.fmean([float(r["ss_error_m"]) for r in sub]) * 1000,
            "roll": statistics.fmean([float(r["max_roll_deg"]) for r in sub]),
            "ratio": statistics.fmean([float(r["ratio"]) for r in sub]),
            "n": len(sub),
        }
        m = means[v]
        print(f"{v:4.1f} {m['rise']:6.3f} {m['over']:7.2f} {m['settle']:7.3f} "
              f"{m['ss']:7.1f} {m['roll']:6.2f} {m['ratio']:6.2f} {m['n']:2d}")

    fig, ax = plt.subplots(2, 2, figsize=(10, 7), sharex=True)
    metrics = [("overshoot_pct", "overshoot (%)"), ("settling_s", "settling (s)"),
               ("ss_error_m", "steady-state error (m)"), ("max_roll_deg", "max |roll| (deg)")]
    for case in CASES:
        sub = sorted([r for r in rows if r["case"] == case and r["stable"]],
                     key=lambda r: r["vel_p"])
        if not sub:
            continue
        for a, (key, label) in zip(ax.flat, metrics):
            a.plot([r["vel_p"] for r in sub], [r[key] for r in sub], marker="o", label=case)
    for a, (key, label) in zip(ax.flat, metrics):
        key2 = {"overshoot_pct": "over", "settling_s": "settle",
                "ss_error_m": "ss", "max_roll_deg": "roll"}[key]
        xs = [v for v in vels if means[v]["n"] > 0]
        ys = [means[v][key2] / (1000 if key == "ss_error_m" else 1) for v in xs]
        a.plot(xs, ys, color="k", lw=2, ls="--", marker="s", label="mean")
        a.set_xlabel("PSC_NE_VEL_P")
        a.set_ylabel(label)
        a.set_xlim(0.9, 3.3)
        a.axvline(3.0, color="tab:red", ls=":", lw=1)
        a.grid(alpha=0.3)
    ax[0, 0].text(3.03, 0.5, "3.0: 3/3\nunstable", color="tab:red",
                  fontsize=8, transform=ax[0, 0].get_xaxis_transform())
    ax[0, 0].legend(fontsize=8)
    fig.suptitle("PSC_NE_VEL_P sweep: 7 stable of 9 GUIDED step flights, ~10x realtime")
    fig.tight_layout()
    plot = os.path.join(SWEEP, "sweep_metrics.png")
    fig.savefig(plot, dpi=140)
    print(f"\nplot {plot}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
