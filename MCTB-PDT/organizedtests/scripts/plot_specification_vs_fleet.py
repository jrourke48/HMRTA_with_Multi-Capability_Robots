#!/usr/bin/env python3
"""
Makespan against three measures of specification complexity, separated by fleet capability.

The earlier sensitivity figures separate their series by robot count or by capabilities per
robot. Neither is the quantity that governs makespan: Section 4.3.6 of the results shows that
both act through the total capability the fleet carries, and that expressing them as that total
collapses two apparently separate saturations into one. These figures therefore band the data by
total fleet capability directly, so that each line holds the supply side roughly fixed while the
demand side varies along the x axis.

Three measures of demand are plotted, one per figure:

  propositions            how many distinct conditions the mission must satisfy
  required capabilities   how much capability the specification asks for in total
  their product           a composite that scales with both, used to test whether the two
                          measures carry independent information or the same information twice

Bands are the quartiles of fleet capability across the 384 evaluated configurations. Each line
is the median makespan at each x within its band; the faint points behind it are the individual
configurations, so the reader can see the spread the median is drawn from.

Writes three files to comparison/. Run from the organizedtests directory:
    python3 scripts/plot_specification_vs_fleet.py
"""

import os
from collections import defaultdict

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
MAKESPAN = "tree_makespan_seconds"
FLEET = "total_robot_capabilities"

# Quartiles of fleet capability, so each band holds a comparable number of configurations
BANDS = [
    (0, 6, "Fleet capability $\\leq 6$"),
    (6, 18, "Fleet capability 7 to 18"),
    (18, 40, "Fleet capability 19 to 40"),
    (40, float("inf"), "Fleet capability $> 40$"),
]
TREND_BINS = 6
COLOURS = thesis_style.PALETTE[:4]
MARKERS = ["o", "s", "^", "D"]

MEASURES = [
    ("propositions", "Atomic propositions, $|AP|$ [-]", "makespan_vs_propositions.png",
     lambda r: r["num_atomic_propositions"]),
    ("required", "Required capability, $C_{req}$ [-]", "makespan_vs_required_capabilities.png",
     lambda r: r["total_required_capabilities"]),
    ("product", "Atomic propositions $\\times$ required capabilities",
     "makespan_vs_complexity_product.png",
     lambda r: r["num_atomic_propositions"] * r["total_required_capabilities"]),
]


def in_band(row, low, high):
    return low < row[FLEET] <= high if low else row[FLEET] <= high


def figure(rows, label, xlabel, filename, measure):
    fig, ax = plt.subplots(figsize=(8.2, 5.6))
    peak = 0.0
    summary = []

    for n, (low, high, legend) in enumerate(BANDS):
        chunk = [r for r in rows if in_band(r, low, high)]
        if len(chunk) < 8:
            continue
        colour = COLOURS[n % len(COLOURS)]

        xs_raw = [measure(r) for r in chunk]
        ys_raw = [r[MAKESPAN] for r in chunk]
        ax.scatter(xs_raw, ys_raw, s=11, color=colour, alpha=0.22, linewidths=0, zorder=1)

        # Binned trend rather than a median per distinct x. Each x value here is a different
        # automaton, so joining consecutive x values draws a trajectory through specifications
        # that have nothing to do with one another and produces a spurious zig-zag. Quantile
        # bins average several automata per point and leave the actual trend visible.
        order = np.argsort(xs_raw)
        xs_sorted = np.array(xs_raw, dtype=float)[order]
        ys_sorted = np.array(ys_raw, dtype=float)[order]
        edges = np.unique(np.quantile(xs_sorted, np.linspace(0, 1, TREND_BINS + 1)))
        xs, ys = [], []
        for low_edge, high_edge in zip(edges[:-1], edges[1:]):
            last = high_edge == edges[-1]
            mask = ((xs_sorted >= low_edge) & (xs_sorted <= high_edge)) if last \
                else ((xs_sorted >= low_edge) & (xs_sorted < high_edge))
            if mask.sum() < 3:
                continue
            xs.append(float(np.median(xs_sorted[mask])))
            ys.append(float(np.median(ys_sorted[mask])))
        ax.plot(xs, ys, marker=MARKERS[n % len(MARKERS)], color=colour, linewidth=2.0,
                markersize=6.5, label=legend, zorder=3)
        peak = max(peak, max(ys_raw))

        rho = stats.spearmanr(xs_raw, ys_raw)[0] if len(set(xs_raw)) > 1 else float("nan")
        summary.append((legend, len(chunk), rho))

    ax.set_ylim(0, peak * 1.05)
    ax.set_xlabel(xlabel)
    ax.set_ylabel("Makespan, $T$ [s]")
    ax.grid(True, alpha=0.35)
    ax.set_axisbelow(True)
    ax.legend(fontsize=9)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, filename)
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path, summary


def main():
    rows = [r for r in md.load()
            if r["num_atomic_propositions"] == r["num_atomic_propositions"]]
    os.makedirs(OUT_DIR, exist_ok=True)
    print("%d configurations\n" % len(rows))

    for label, xlabel, filename, measure in MEASURES:
        path, summary = figure(rows, label, xlabel, filename, measure)
        print("%s" % path)
        for legend, n, rho in summary:
            plain = legend.replace("$", "").replace("\\leq", "<=").replace("--", "-")
            print("    %-30s n=%3d   rho = %+.2f" % (plain, n, rho))

        # Whether the composite carries more information than either measure alone
        xs = [measure(r) for r in rows]
        print("    %-30s      pooled rho = %+.2f\n"
              % ("all configurations", stats.spearmanr(xs, [r[MAKESPAN] for r in rows])[0]))


if __name__ == "__main__":
    main()
