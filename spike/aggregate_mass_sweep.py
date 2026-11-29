#!/usr/bin/env python3
"""Plot the position-step sweep at 0.981 kg and 1.27 kg."""

import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "out", "sweep", "summary_mass.csv")


def main():
    rows = []
    for r in csv.DictReader(open(PATH)):
        for k in ("mass_kg", "vel_p", "rise_s", "overshoot_pct", "settling_s",
                  "ss_error_m", "max_roll_deg", "ratio"):
            r[k] = float(r[k]) if r[k] not in ("", "None") else float("nan")
        rows.append(r)

    masses = sorted({r["mass_kg"] for r in rows})
    print(f"{'mass':>6s} {'vel':>4s} {'rise':>6s} {'over%':>7s} {'settle':>7s} "
          f"{'ss_mm':>7s} {'roll':>5s} {'ratio':>6s}")
    for r in sorted(rows, key=lambda r: (r["mass_kg"], r["vel_p"])):
        print(f"{r['mass_kg']:6.3f} {r['vel_p']:4.1f} {r['rise_s']:6.3f} "
              f"{r['overshoot_pct']:7.2f} {r['settling_s']:7.3f} "
              f"{r['ss_error_m']*1000:7.1f} {r['max_roll_deg']:5.1f} "
              f"{r['ratio']:6.2f}")

    fig, ax = plt.subplots(1, 3, figsize=(12, 3.8))
    panels = [("overshoot_pct", "overshoot (%)"), ("settling_s", "settling (s)"),
              ("ss_error_m", "steady-state error (m)")]
    for mass in masses:
        sub = sorted([r for r in rows if r["mass_kg"] == mass], key=lambda r: r["vel_p"])
        label = f"{mass:.3f} kg"
        for a, (key, ylabel) in zip(ax, panels):
            a.plot([r["vel_p"] for r in sub], [r[key] for r in sub],
                   marker="o", label=label)
            a.set_xlabel("PSC_NE_VEL_P")
            a.set_ylabel(ylabel)
            a.grid(alpha=0.3)
    ax[0].legend(fontsize=8)
    fig.suptitle("Position step at measured 0.981 kg and 1.27 kg plants")
    fig.tight_layout()
    out = os.path.join(HERE, "out", "sweep", "mass_position.png")
    fig.savefig(out, dpi=140)
    print(f"\nwrote {out}")


if __name__ == "__main__":
    main()
