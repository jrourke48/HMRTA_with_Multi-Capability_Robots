#!/usr/bin/env python3
"""
The automaton_states combined makespan figure, re-plotted against two semantic complexity axes.

The sweep's own figure plots makespan against the number of Buchi states, which measures the size
of the encoding rather than the amount of work the mission asks for. Two automata with the same
state count can require very different numbers of visits and capabilities, and the controlled
analysis finds proposition count the better predictor of the two. These figures keep that sweep's
structure, one series per robot count with both planners, and replace the abscissa:

  propositions            how many distinct conditions the mission must satisfy
  required capabilities   how much capability the specification asks for in total

Several automata can share the same abscissa value, so each point is the median makespan over the
automata at that value for that robot count.

Writes two files to comparison/. Run from the organizedtests directory:
    python3 scripts/plot_automaton_states_alt_axes.py
"""

import csv
import glob
import os
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import makespan_drivers as md
import thesis_style

# This script lives in scripts/ but addresses the study folders beside it by relative path,
# so it anchors the working directory to organizedtests/ and runs from anywhere.
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

thesis_style.apply()

OUT_DIR = "comparison"
SWEEP = "automaton_states"
TREE = "tree_makespan_seconds"
SAMPLER = "random_sampling_makespan_seconds"

ROBOT_COUNTS = ["3", "6", "15", "45"]
COLOURS = thesis_style.PALETTE[:4]
MARKERS = ["o", "s", "^", "D"]

AXES = [
    ("Atomic propositions, $|AP|$ [-]", "makespan_vs_aps_automaton_states.png",
     lambda row, aps: aps.get(row["automaton_id"])),
    ("Required capability, $C_{req}$ [-]", "makespan_vs_required_automaton_states.png",
     lambda row, aps: float(row["total_required_capabilities"])),
]


def load():
    rows = []
    for path in sorted(glob.glob(os.path.join(SWEEP, "data", "*.csv"))):
        if os.path.basename(path) in ("statistics.csv", "combined_long.csv"):
            continue
        with open(path, newline="") as f:
            rows.extend(csv.DictReader(f))
    return rows


def series(rows, robots, measure, aps, column):
    """Median makespan per abscissa value, for one robot count and one planner."""
    grouped = defaultdict(list)
    for row in rows:
        if str(row.get("num_robots", "")).split(".")[0] != robots:
            continue
        x = measure(row, aps)
        try:
            y = float(row[column])
        except (KeyError, TypeError, ValueError):
            continue
        if x is None or x != x or y <= 0:
            continue
        grouped[float(x)].append(y)
    xs = sorted(grouped)
    return xs, [float(np.median(grouped[x])) for x in xs]


def main():
    rows = load()
    aps = md.atomic_propositions().get(SWEEP, {})
    os.makedirs(OUT_DIR, exist_ok=True)
    print("%d configurations, %d automata with a proposition count\n" % (len(rows), len(aps)))

    for xlabel, filename, measure in AXES:
        fig, ax = plt.subplots(figsize=(8.4, 5.8))
        peak = 0.0

        for n, robots in enumerate(ROBOT_COUNTS):
            colour = COLOURS[n % len(COLOURS)]
            marker = MARKERS[n % len(MARKERS)]
            # Colour carries the robot count, line style the planner, as in the other
            # makespan figures, so a dotted line is the sampler of the solid line beside it
            for column, style, fill, tag in ((TREE, "-", colour, None),
                                             (SAMPLER, ":", "none", "sampler")):
                xs, ys = series(rows, robots, measure, aps, column)
                if len(xs) < 2:
                    continue
                ax.plot(xs, ys, linestyle=style, marker=marker, color=colour,
                        markerfacecolor=fill, markeredgecolor=colour, linewidth=1.7,
                        markersize=5.5,
                        label=("%s robots" % robots) if tag is None else None)
                peak = max(peak, max(ys))

        ax.set_ylim(0, peak * 1.12)
        ax.set_xlabel(xlabel)
        ax.set_ylabel("Makespan, $T$ [s]")
        ax.grid(True, alpha=0.35)
        ax.set_axisbelow(True)

        robot_legend = ax.legend(fontsize=9.5, loc="upper left")
        ax.add_artist(robot_legend)
        planner_keys = [
            matplotlib.lines.Line2D([], [], color=thesis_style.INK_MUTED, linestyle="-",
                                    label="C-IIRTS"),
            matplotlib.lines.Line2D([], [], color=thesis_style.INK_MUTED, linestyle=":",
                                    label="PRRAH"),
        ]
        ax.legend(handles=planner_keys, fontsize=9.5, loc="upper center")

        fig.tight_layout()
        path = os.path.join(OUT_DIR, filename)
        fig.savefig(path, dpi=300, bbox_inches="tight")
        plt.close(fig)

        values = sorted({measure(r, aps) for r in rows if measure(r, aps) is not None})
        print("  %-24s -> %s" % (xlabel, path))
        print("     %d distinct values: %s" % (len(values), [int(v) for v in values]))


if __name__ == "__main__":
    main()
