#!/usr/bin/env python3
"""
A makespan model built on how much concurrency the specification actually permits.

The capability ratio eta_C says how much capability the fleet holds relative to what the
specification demands, but it cannot say how much of that capability the specification will let
the fleet use at once. That is why the measured saturation point ranges from eta_C = 0.49 to 9.60:
two specifications with identical capability demand saturate an order of magnitude apart because
one admits parallel work and the other forces a sequence. The missing quantity is a concurrency
capacity, and it is not |AP|/|S| - automaton states are near-noise for makespan, so dividing by
them injects variance and destroys the ordering that |AP| carries on its own.

It can be measured instead of guessed. Given a fleet large enough that the fleet is not the
binding constraint, the number of robots the planner actually employs stops rising and settles at
a ceiling that belongs to the specification. Taking robots_utilized at the largest tested fleet
gives that ceiling, R_max, one value per automaton. It ranges from 7 to 26 robots over the
sixteen automata, correlates with proposition count at +0.79 and with state count at only +0.32,
so it is a property of the work demanded rather than of the size of the encoding.

The model then follows from the physics of a travel-dominated schedule. Effective concurrency is
whichever of the two constraints binds first, min(n, R_max), so the mission takes

    rounds = |AP| / min(n, R_max)

passes through the workspace, each costing the mean distance d between the regions the
propositions occupy:

    T ~ rounds * d

The pairing is a minimum, not a product. Multiplying by eta_C on top scores worse than the model
alone, because min(n, R_max) already encodes the supply constraint and the ratio double-counts it.

R_max is derived from the automaton_states sweep, so that sweep is in-sample and is drawn hollow.
The other two sweeps never contributed to R_max and are the honest test. Only sweeps whose fleet
variable is the robot count are included: R_max is expressed in robots, so a sweep that varies
capability per robot at a fixed team size is outside what this form of the model describes.

Writes comparison/concurrency_model.png. Run from the organizedtests directory:
    python3 scripts/plot_concurrency_model.py
"""

import csv
import glob
import os
from collections import defaultdict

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
LARGEST_FLEET = "45"

# Proposition counts of the sixteen library automata, keyed by library id
PROPOSITIONS = {1: 2, 2: 4, 3: 5, 4: 5, 5: 10, 6: 10, 7: 18, 8: 8,
                9: 10, 10: 11, 11: 13, 12: 14, 13: 7, 14: 7, 15: 8, 16: 8}

# Each sweep numbers its automata independently. These map the local id onto the library id,
# recovered by matching the LTL formulas in the sweep sources.
IDENTITY = {n: n for n in range(1, 17)}
SUBSET = {1: 1, 2: 2, 3: 3, 4: 4, 5: 6, 6: 8, 7: 10, 8: 12}

SWEEPS = [
    ("automaton_states", IDENTITY, None, "Automaton states (in sample)", True),
    ("number_robots", SUBSET, None, "Number of robots", False),
    ("transition_system_regions", SUBSET, 6.0, "TS regions", False),
]
COLOURS = thesis_style.PALETTE[:3]
MARKERS = ["o", "s", "^"]


def load(sweep):
    rows = []
    for path in sorted(glob.glob(os.path.join(sweep, "data", "*.csv"))):
        if os.path.basename(path) in ("statistics.csv", "combined_long.csv"):
            continue
        with open(path, newline="") as f:
            rows.extend(csv.DictReader(f))
    return rows


def concurrency_ceilings():
    """R_max per library automaton: robots employed once the fleet stops being the constraint."""
    rows = load("automaton_states")
    ceilings = {}
    for automaton in sorted({int(r["automaton_id"]) for r in rows}):
        used = [float(r["robots_utilized"]) for r in rows
                if int(r["automaton_id"]) == automaton
                and r["num_robots"].split(".")[0] == LARGEST_FLEET
                and r.get("robots_utilized") not in (None, "")]
        if used:
            ceilings[automaton] = float(np.median(used))
    return ceilings


def gather(ceilings, geometry):
    """One record per run, carrying the model's two terms."""
    out = []
    for sweep, mapping, fixed_robots, legend, in_sample in SWEEPS:
        for row in load(sweep):
            library = mapping.get(int(row["automaton_id"]))
            if library is None or library not in ceilings:
                continue
            try:
                makespan = float(row[MAKESPAN])
                regions = float(row["num_ts_regions"])
            except (KeyError, TypeError, ValueError):
                continue
            raw = row.get("num_robots", "")
            robots = float(raw.split(".")[0]) if raw else fixed_robots
            if makespan <= 0 or robots is None:
                continue
            propositions = PROPOSITIONS[library]
            distance = cp.mean_distance(geometry, sweep, regions, propositions)
            if distance != distance:
                continue
            rounds = propositions / min(robots, ceilings[library])
            out.append({"sweep": sweep, "legend": legend, "in_sample": in_sample,
                        "index": rounds * distance, "rounds": rounds,
                        "makespan": makespan, "distance": distance,
                        "propositions": propositions, "robots": robots})
    return out


def main():
    ceilings = concurrency_ceilings()
    records = gather(ceilings, cp.geometry())
    os.makedirs(OUT_DIR, exist_ok=True)

    xs = np.array([r["index"] for r in records])
    ys = np.array([r["makespan"] for r in records])

    fig, ax = plt.subplots(figsize=(8.4, 5.8))
    for n, (sweep, _, _, legend, in_sample) in enumerate(SWEEPS):
        chunk = [r for r in records if r["sweep"] == sweep]
        if not chunk:
            continue
        colour = COLOURS[n % len(COLOURS)]
        ax.scatter([r["index"] for r in chunk], [r["makespan"] for r in chunk],
                   s=26, marker=MARKERS[n % len(MARKERS)],
                   facecolors="none" if in_sample else colour, edgecolors=colour,
                   linewidths=1.2 if in_sample else 0, alpha=0.9 if in_sample else 0.6,
                   label=legend, zorder=2)

    slope, intercept = np.polyfit(xs, ys, 1)
    r = float(np.corrcoef(xs, ys)[0, 1])
    span = np.linspace(0, xs.max() * 1.03, 100)
    ax.plot(span, slope * span + intercept, linestyle="--", color=thesis_style.INK_MUTED,
            linewidth=1.5, zorder=1, label="Least-squares fit, $R^2=%.3f$" % (r * r))

    ax.set_xlim(0, xs.max() * 1.03)
    ax.set_ylim(0, ys.max() * 1.05)
    ax.set_xlabel("Concurrency index, $\\dfrac{|AP|}{\\min(n,\\,R_{max})}\\,d$ [grid units]")
    ax.set_ylabel("Makespan, $T$ [s]")
    ax.grid(True, alpha=0.35)
    ax.set_axisbelow(True)
    ax.legend(fontsize=9)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "concurrency_model.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    print("concurrency ceiling R_max, from robots_utilized at %s robots:\n" % LARGEST_FLEET)
    print("  automaton  |AP|  R_max")
    for automaton in sorted(ceilings):
        print("    %-8d %4d  %5.0f" % (automaton, PROPOSITIONS[automaton], ceilings[automaton]))
    keys = sorted(ceilings)
    print("\n  R_max vs |AP| : Spearman %+.2f"
          % stats.spearmanr([PROPOSITIONS[k] for k in keys], [ceilings[k] for k in keys])[0])

    print("\n%d runs over %d sweeps\n" % (len(records), len({r["sweep"] for r in records})))
    print("  fit: T = %.3f X %+.1f   r = %.3f   R2 = %.3f" % (slope, intercept, r, r * r))

    held_out = [r for r in records if not r["in_sample"]]
    hx = np.array([r["index"] for r in held_out])
    hy = np.array([r["makespan"] for r in held_out])
    hr = float(np.corrcoef(hx, hy)[0, 1])
    print("  held out only (%d runs): r = %.3f, R2 = %.3f" % (len(held_out), hr, hr * hr))

    print("\n  %-38s %9s %9s" % ("predictor", "Spearman", "R2"))
    candidates = {
        "|AP|/min(n,R_max) x d  [this figure]": xs,
        "|AP|/min(n,R_max)": np.array([r["rounds"] for r in records]),
        "mean AP distance d": np.array([r["distance"] for r in records]),
        "|AP| x d": np.array([r["propositions"] * r["distance"] for r in records]),
        "n (robots)": np.array([r["robots"] for r in records]),
        "|AP|": np.array([r["propositions"] for r in records]),
    }
    for name, values in sorted(candidates.items(),
                               key=lambda kv: -abs(np.corrcoef(kv[1], ys)[0, 1])):
        pearson = np.corrcoef(values, ys)[0, 1]
        print("  %-38s %+9.2f %9.3f"
              % (name, stats.spearmanr(values, ys)[0], pearson * pearson))
    print("\nWrote %s" % path)


if __name__ == "__main__":
    main()
