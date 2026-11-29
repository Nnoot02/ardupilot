#!/usr/bin/env python3
"""Compare the rate-loop gain sweep on the stock Iris plant vs F450 mass/inertia."""

import csv
import glob
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "out", "sweep")


def load_dir(tag):
    rows = []
    for path in glob.glob(os.path.join(ROOT, tag, "gain*", "summary.json")):
        with open(path) as f:
            r = json.load(f)
        r["gain"] = float(r["gain"])
        rows.append(r)
    return sorted(rows, key=lambda r: r["gain"])


def show(label, rows):
    print(f"\n{label}")
    print(f"{'gain':>5s} {'rise':>6s} {'over%':>7s} {'ss':>7s}")
    for r in rows:
        print(f"{r['gain']:5.2f} {r['rise_s']:6.3f} {r['overshoot_pct']:7.1f} "
              f"{r['ss_error_rads']:7.3f}")


def main():
    stock = load_dir("rate")
    f450 = load_dir("rate_f450")
    f450_1270 = load_dir("rate_m1.27")
    show("stock Iris (1.5 kg URDF, ~2.5 kg total)", stock)
    show("F450 mass/inertia (0.981 kg, I=0.013/0.013/0.020)", f450)
    show("F450 mass/inertia (1.27 kg, I=0.0168/0.0168/0.0259)", f450_1270)

    fig, ax = plt.subplots(1, 2, figsize=(10, 4))
    for rows, label in ((stock, "stock Iris"), (f450, "0.981 kg"),
                        (f450_1270, "1.27 kg")):
        ax[0].plot([r["gain"] for r in rows], [r["overshoot_pct"] for r in rows],
                   marker="o", label=label)
        ax[1].plot([r["gain"] for r in rows], [r["rise_s"] for r in rows],
                   marker="o", label=label)
    for a, label in zip(ax, ("overshoot (%)", "rise time (s)")):
        a.set_xscale("log")
        a.axvline(0.135, color="tab:red", ls=":", label="default 0.135")
        a.set_xlabel("ATC_RAT_RLL_P (log)")
        a.set_ylabel(label)
        a.grid(alpha=0.3, which="both")
    ax[0].legend(fontsize=8)
    fig.suptitle("ATC_RAT_RLL_P: plant mass/inertia changes the optimum")
    fig.tight_layout()
    out = os.path.join(ROOT, "rate_compare.png")
    fig.savefig(out, dpi=140)
    print(f"\nwrote {out}")


if __name__ == "__main__":
    main()
