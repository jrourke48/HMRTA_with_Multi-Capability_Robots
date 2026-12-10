#!/usr/bin/env python3
"""
Makespan against the demand index that scored best of the closed-form candidates.

    I = (C_required / C_fleet) * d * |AP| / |S|

Three terms, each with a reason to be there. The capability ratio is how far the specification
outruns the fleet; d is the mean distance between the regions the propositions occupy, which is
what a travel-dominated schedule is actually paying for; and |AP|/|S| is the proposition density,
the amount of work demanded per unit of automaton structure. Robot speed belongs in the model for
dimensional honesty but is omitted here, because every robot in every experiment moves at one grid
unit per second, so it is a unit conversion and not a predictor.

One caveat belongs on this figure rather than in a footnote. The density term improves the fit but
not the ordering: R^2 rises from 0.359 to 0.530 when |AP|/|S| is included, while Spearman moves
from +0.77 to +0.76. Taken separately both of its factors make the fit worse, at 0.286 for |AP|
and 0.279 for 1/|S|. A term whose numerator and denominator each hurt, but whose quotient helps on
R^2 alone, is compressing the dynamic range rather than describing a mechanism. Both coefficients
are therefore printed, and the rank correlation is the one to quote when the claim is about which
configurations take longer rather than about how long they take.

Writes comparison/demand_index.png. Run from the organizedtests directory:
    python3 scripts/plot_demand_index.py
"""

import csv
import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import stats

import plot_composite_predictor as cp
import thesis_style

# This script lives in scripts/ but addresses the study folders beside it by relative path,
# so it anchors the working directory to organizedtests/ and runs from anywhere.
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

thesis_style.apply()

OUT_DIR = "comparison"
MAKESPAN = "tree_makespan_seconds"

# Proposition counts per automaton. Each sweep numbers its automata independently, so the
# robot-homogeneity study, whose formulas are its own, carries its own table.
LIBRARY = {1: 2, 2: 4, 3: 5, 4: 5, 5: 10, 6: 10, 7: 18, 8: 8,
           9: 10, 10: 11, 11: 13, 12: 14, 13: 7, 14: 7, 15: 8, 16: 8}
SUBSET = {1: 1, 2: 2, 3: 3, 4: 4, 5: 6, 6: 8, 7: 10, 8: 12}
HOMOGENEITY = {1: 2, 2: 4, 3: 5, 4: 7, 5: 10, 6: 10}

SWEEPS = [
    ("automaton_states", "Automaton states, $|S|$ [-]",
     {n: LIBRARY[n] for n in LIBRARY}, None),
    ("number_robots", "Number of robots",
     {k: LIBRARY[v] for k, v in SUBSET.items()}, None),
    ("transition_system_regions", "TS regions",
     {k: LIBRARY[v] for k, v in SUBSET.items()}, 6.0),
    ("average_capabilities", "Average capabilities",
     {n: LIBRARY[n] for n in range(1, 7)}, None),
    ("robot_homogeneity", "Fleet homogeneity", HOMOGENEITY, None),
]
COLOURS = thesis_style.PALETTE[:5]
MARKERS = ["o", "s", "^", "D", "v"]


def load(sweep):
    rows = []
    for path in sorted(glob.glob(os.path.join(sweep, "data", "*.csv"))):
        if os.path.basename(path) in ("statistics.csv", "combined_long.csv"):
            continue
        with open(path, newline="") as f:
            rows.extend(csv.DictReader(f))
    return rows


def gather(geometry):
    out = []
    for sweep, legend, propositions, fixed_regions in SWEEPS:
        for row in load(sweep):
            aps = propositions.get(int(row["automaton_id"]))
            if aps is None:
                continue
            try:
                makespan = float(row[MAKESPAN])
                states = float(row["num_automaton_states"])
                fleet = float(row["total_robot_capabilities"])
                required = float(row["total_required_capabilities"])
                regions = float(row["num_ts_regions"]) if row.get("num_ts_regions") \
                    else fixed_regions
            except (KeyError, TypeError, ValueError):
                continue
            if makespan <= 0 or states <= 0 or fleet <= 0 or regions is None:
                continue
            distance = cp.mean_distance(geometry, sweep, regions, aps)
            if distance != distance:
                continue
            out.append({
                "sweep": sweep, "legend": legend, "makespan": makespan,
                "index": (required / fleet) * distance * aps / states,
                "ratio_distance": (required / fleet) * distance,
            })
    return out


def main():
    records = gather(cp.geometry())
    os.makedirs(OUT_DIR, exist_ok=True)

    xs = np.array([r["index"] for r in records])
    ys = np.array([r["makespan"] for r in records])

    fig, ax = plt.subplots(figsize=(8.4, 5.8))
    for n, (sweep, legend, _, _) in enumerate(SWEEPS):
        chunk = [r for r in records if r["sweep"] == sweep]
        if not chunk:
            continue
        ax.scatter([r["index"] for r in chunk], [r["makespan"] for r in chunk],
                   s=24, color=COLOURS[n], marker=MARKERS[n], alpha=0.65,
                   linewidths=0, label=legend, zorder=2)

    slope, intercept = np.polyfit(xs, ys, 1)
    pearson = float(np.corrcoef(xs, ys)[0, 1])
    spearman = float(stats.spearmanr(xs, ys)[0])
    span = np.linspace(0, xs.max() * 1.03, 100)
    ax.plot(span, slope * span + intercept, linestyle="--", color=thesis_style.INK_MUTED,
            linewidth=1.5, zorder=1,
            label="Least-squares fit, $R^2=%.3f$, $\\rho=%+.2f$" % (pearson ** 2, spearman))

    ax.set_xlim(0, xs.max() * 1.03)
    ax.set_ylim(0, ys.max() * 1.05)
    ax.set_xlabel("Demand index, $\\dfrac{C_{req}}{C_{fleet}}\\,d\\,\\dfrac{|AP|}{|S|}$ "
                  "[grid units]")
    ax.set_ylabel("Makespan, $T$ [s]")
    ax.grid(True, alpha=0.35)
    ax.set_axisbelow(True)
    ax.legend(fontsize=9)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "demand_index.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    print("%d configurations over %d studies\n" % (len(records), len({r["sweep"] for r in records})))
    print("  fit: T = %.3f I %+.1f" % (slope, intercept))
    print("  %-34s %9s %8s" % ("predictor", "Spearman", "R2"))
    for name, values in (
            ("(Creq/Cfleet) x d x |AP|/|S|", xs),
            ("(Creq/Cfleet) x d", np.array([r["ratio_distance"] for r in records]))):
        p = float(np.corrcoef(values, ys)[0, 1])
        print("  %-34s %+9.2f %8.3f" % (name, stats.spearmanr(values, ys)[0], p * p))
    print("\nWrote %s" % path)


if __name__ == "__main__":
    main()
