#!/usr/bin/env python3
"""Aggregate the ATC_RAT_RLL_P rate-step sweep."""

import csv
import glob
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "out", "sweep", "rate")


def main():
    rows = []
    for path in glob.glob(os.path.join(ROOT, "gain*", "summary.json")):
        with open(path) as f:
            r = json.load(f)
        r["gain"] = float(r["gain"])
        rows.append(r)
    rows.sort(key=lambda r: r["gain"])
    if not rows:
        raise SystemExit("no rate runs")

    with open(os.path.join(ROOT, "rate_summary.csv"), "w", newline="") as f:
        fields = ["gain", "rise_s", "overshoot_pct", "ss_error_rads",
                  "settle_off_s", "max_roll_deg"]
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in fields})

    print(f"{'gain':>5s} {'rise_s':>7s} {'over%':>7s} {'ss_r/s':>8s} "
          f"{'settle_off':>10s} {'roll_deg':>8s}")
    for r in rows:
        print(f"{r['gain']:5.2f} {r['rise_s']:7.3f} {r['overshoot_pct']:7.1f} "
              f"{r['ss_error_rads']:8.3f} {r['settle_off_s']:10.3f} "
              f"{r['max_roll_deg']:8.1f}")

    fig, ax = plt.subplots(1, 3, figsize=(12, 3.8))
    gains = [r["gain"] for r in rows]
    panels = [("rise_s", "rise time (s)"), ("overshoot_pct", "overshoot (%)"),
              ("settle_off_s", "rate settle after step (s)")]
    for a, (key, label) in zip(ax, panels):
        a.plot(gains, [r[key] for r in rows], marker="o")
        a.axvline(0.135, color="tab:red", ls=":", label="default 0.135")
        a.set_xlabel("ATC_RAT_RLL_P")
        a.set_ylabel(label)
        a.grid(alpha=0.3)
    ax[0].legend(fontsize=8)
    fig.suptitle("ATC_RAT_RLL_P roll-rate step sweep (0.5 rad/s, uncalibrated plant)")
    fig.tight_layout()
    out = os.path.join(ROOT, "rate_sweep.png")
    fig.savefig(out, dpi=140)
    print(f"\nwrote {out}")


if __name__ == "__main__":
    main()
