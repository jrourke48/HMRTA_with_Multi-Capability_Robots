#!/usr/bin/env python3
"""
A composite demand index plotted against makespan.

The index multiplies the three quantities that a travel-dominated schedule ought to depend on:

    I = (C_required / C_fleet) * |AP| * d

where d is the mean distance between the transition-system regions the propositions map onto.
The first factor is how far the specification outruns the fleet, the second is how many places
must be visited, and the third is how far apart they are. The product carries units of distance,
so under unit travel speed it is a predicted makespan rather than an arbitrary score, and the
slope of a fit through it should be close to constant if the model holds.

Region centres are read from the sweep's own environment builders, including the ring layout the
larger transition systems use, so the distance term is the geometry that was actually simulated.
Four of the five sweeps share one six-region layout, so d varies only across the
transition-system sweep and between the two workspace sizes.

The figure reports the fit and its coefficient of determination. Whether the index improves on
its own factors is a question the console output answers directly, by scoring each factor
separately against the same makespans.

Writes comparison/composite_predictor.png. Run from the organizedtests directory:
    python3 scripts/plot_composite_predictor.py
"""

import io
import math
import os
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import stats

import makespan_drivers as md
import thesis_style

# This script lives in scripts/ but addresses the study folders beside it by relative path,
# so it anchors the working directory to organizedtests/ and runs from anywhere.
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

thesis_style.apply()

OUT_DIR = "comparison"
BUILDERS = os.path.join("..", "budget_study")
MAKESPAN = "tree_makespan_seconds"

CONFIGS = [
    ("configs_automaton_states.cpp", "automaton_states", "Automaton states, $|S|$ [-]"),
    ("configs_average_capabilities.cpp", "average_capabilities", "Average capabilities"),
    ("configs_number_robots.cpp", "number_robots", "Number of robots"),
    ("configs_robot_homogeneity.cpp", "robot_homogeneity", "Robot homogeneity, $h$ [-]"),
    ("configs_transition_system_regions.cpp", "transition_system_regions", "TS regions"),
]
COLOURS = thesis_style.PALETTE[:5]
MARKERS = ["o", "s", "^", "D", "v"]


def geometry():
    """sweep -> {region count: [centres]}, covering the hand-placed and ring layouts."""
    table = {}
    for filename, sweep, _ in CONFIGS:
        source = io.open(os.path.join(BUILDERS, filename),
                         encoding="utf-8", errors="replace").read()
        per_count = {}
        for match in re.finditer(r"^void (createTestEnvironment\w*)\([^)]*\)\s*\{(.*?)^\}",
                                 source, re.M | re.S):
            body = match.group(2)
            points = {}
            for g in re.finditer(
                    r"mapTSStateToGrid\(\s*(\d+)\s*,\s*Point\(\s*(\d+)\s*,\s*(\d+)\s*\)", body):
                points[int(g.group(1))] = (int(g.group(2)), int(g.group(3)))
            ring = re.search(r"int px = (\d+) \+ (\d+) \* cos\(angle\)", body)
            if ring:
                centre, radius = int(ring.group(1)), int(ring.group(2))
                loop = re.search(
                    r"for \(int i = 0; i < (\d+); i\+\+\) \{\s*if \(i == (\d+)\) continue;", body)
                total, hub = (int(loop.group(1)), int(loop.group(2))) if loop else (len(points), 0)
                for i in range(total):
                    if i == hub:
                        continue
                    angle = (i if i < hub else i - 1) * (2 * math.pi / (total - 1))
                    points[i] = (int(centre + radius * math.cos(angle)),
                                 int(centre + radius * math.sin(angle)))
            if points:
                per_count[len(points)] = [points[i] for i in sorted(points)]
        table[sweep] = per_count
    return table


def mean_distance(table, sweep, regions, propositions):
    """Mean pairwise distance over the regions the propositions occupy."""
    per_count = table.get(sweep, {})
    centres = per_count.get(int(regions)) or (list(per_count.values())[0] if per_count else None)
    if not centres:
        return float("nan")
    take = max(2, min(int(propositions), len(centres)))
    points = centres[:take]
    pairs = [math.dist(points[i], points[j])
             for i in range(len(points)) for j in range(i + 1, len(points))]
    return float(np.mean(pairs)) if pairs else float("nan")


def main():
    table = geometry()
    rows = [r for r in md.load()
            if r["num_atomic_propositions"] == r["num_atomic_propositions"]]
    for row in rows:
        row["d"] = mean_distance(table, row["sweep"], row["num_ts_regions"],
                                 row["num_atomic_propositions"])
        row["ratio"] = (row["total_required_capabilities"]
                        / max(row["total_robot_capabilities"], 1e-9))
        row["index"] = row["ratio"] * row["num_atomic_propositions"] * row["d"]
    rows = [r for r in rows if r["d"] == r["d"]]
    os.makedirs(OUT_DIR, exist_ok=True)

    xs = np.array([r["index"] for r in rows])
    ys = np.array([r[MAKESPAN] for r in rows])

    fig, ax = plt.subplots(figsize=(8.4, 5.8))
    for n, (_, sweep, legend) in enumerate(CONFIGS):
        chunk = [r for r in rows if r["sweep"] == sweep]
        if not chunk:
            continue
        ax.scatter([r["index"] for r in chunk], [r[MAKESPAN] for r in chunk],
                   s=22, color=COLOURS[n], marker=MARKERS[n], alpha=0.65,
                   linewidths=0, label=legend)

    slope, intercept = np.polyfit(xs, ys, 1)
    r = float(np.corrcoef(xs, ys)[0, 1])
    span = np.linspace(0, xs.max() * 1.03, 100)
    ax.plot(span, slope * span + intercept, linestyle="--", color=thesis_style.INK_MUTED,
            linewidth=1.5, zorder=1, label="Least-squares fit, $R^2=%.3f$" % (r * r))

    ax.set_xlim(0, xs.max() * 1.03)
    ax.set_ylim(0, ys.max() * 1.05)
    ax.set_xlabel("Demand index, $(C_{req}/C_{fleet})\\,|AP|\\,d$ [grid units]")
    ax.set_ylabel("Makespan, $T$ [s]")
    ax.grid(True, alpha=0.35)
    ax.set_axisbelow(True)
    ax.legend(fontsize=9)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "composite_predictor.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    print("%d configurations\n" % len(rows))
    print("  fit: T = %.3f I %+.1f   r = %.3f   R2 = %.3f\n" % (slope, intercept, r, r * r))

    # Whether the index earns its complexity, measured against each factor on the same data
    candidates = {
        "(C_req/C_fleet) x |AP| x d  [this figure]": xs,
        "(C_req/C_fleet) x d": np.array([r["ratio"] * r["d"] for r in rows]),
        "max(1, C_req/C_fleet) x d": np.array([max(1.0, r["ratio"]) * r["d"] for r in rows]),
        "C_req / C_fleet": np.array([r["ratio"] for r in rows]),
        "|AP|": np.array([r["num_atomic_propositions"] for r in rows]),
        "mean AP distance d": np.array([r["d"] for r in rows]),
    }
    print("  %-44s %9s %9s" % ("predictor", "Spearman", "Pearson"))
    for name, values in sorted(candidates.items(),
                               key=lambda kv: -abs(stats.spearmanr(kv[1], ys)[0])):
        print("  %-44s %+9.2f %+9.2f"
              % (name, stats.spearmanr(values, ys)[0], np.corrcoef(values, ys)[0, 1]))
    print("\nWrote %s" % path)


if __name__ == "__main__":
    main()
