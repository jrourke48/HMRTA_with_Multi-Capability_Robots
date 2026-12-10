#!/usr/bin/env python3
"""
Makespan against proposition density, |AP| / |S|.

The idea being tested: automaton states measure the size of the encoding while propositions
measure the work the mission actually demands, so their ratio should separate specifications that
are logically elaborate but physically cheap from those that are compact but demanding. A low
ratio is a large automaton encoding few visits, mostly ordering bookkeeping; a high ratio is a
small automaton that asks for a lot.

The figure keeps the structure of makespan_vs_aps_automaton_states.png so the two can be read
side by side: the automaton_states sweep, one colour per robot count, C-IIRTS solid and PRRAH
dotted, each point the median over the automata sharing that abscissa.

Whether the ratio earns its place is a question the console output answers rather than the
figure. Within each robot count it scores the ratio against its own two factors on the same
makespans, so a ratio that merely inherits the trend of |AP| is visible as such.

Writes comparison/makespan_vs_ap_per_state.png. Run from the organizedtests directory:
    python3 scripts/plot_ap_per_state.py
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


def load():
    rows = []
    for path in sorted(glob.glob(os.path.join(SWEEP, "data", "*.csv"))):
        if os.path.basename(path) in ("statistics.csv", "combined_long.csv"):
            continue
        with open(path, newline="") as f:
            rows.extend(csv.DictReader(f))
    return rows


def density(row, aps):
    """|AP| / |S| for the automaton this row was solved against."""
    propositions = aps.get(row["automaton_id"])
    try:
        states = float(row["num_automaton_states"])
    except (KeyError, TypeError, ValueError):
        return None
    if propositions is None or states <= 0:
        return None
    return float(propositions) / states


def series(rows, robots, aps, column):
    """Median makespan per density value, for one robot count and one planner."""
    grouped = defaultdict(list)
    for row in rows:
        if str(row.get("num_robots", "")).split(".")[0] != robots:
            continue
        x = density(row, aps)
        try:
            y = float(row[column])
        except (KeyError, TypeError, ValueError):
            continue
        if x is None or y <= 0:
            continue
        grouped[round(x, 6)].append(y)
    xs = sorted(grouped)
    return xs, [float(np.median(grouped[x])) for x in xs]


def score(rows, robots, aps):
    """Spearman of the ratio and of each of its factors, against the same makespans."""
    xs_ratio, xs_aps, xs_states, ys = [], [], [], []
    for row in rows:
        if str(row.get("num_robots", "")).split(".")[0] != robots:
            continue
        x = density(row, aps)
        try:
            y = float(row[TREE])
            states = float(row["num_automaton_states"])
        except (KeyError, TypeError, ValueError):
            continue
        if x is None or y <= 0:
            continue
        xs_ratio.append(x)
        xs_aps.append(float(aps[row["automaton_id"]]))
        xs_states.append(states)
        ys.append(y)
    if len(set(ys)) < 2:
        return None
    return (len(ys),
            stats.spearmanr(xs_ratio, ys)[0],
            stats.spearmanr(xs_aps, ys)[0],
            stats.spearmanr(xs_states, ys)[0])


def main():
    rows = load()
    aps = md.atomic_propositions().get(SWEEP, {})
    os.makedirs(OUT_DIR, exist_ok=True)

    fig, ax = plt.subplots(figsize=(8.4, 5.8))
    peak = 0.0
    for n, robots in enumerate(ROBOT_COUNTS):
        colour, marker = COLOURS[n % len(COLOURS)], MARKERS[n % len(MARKERS)]
        for column, style, fill, tag in ((TREE, "-", colour, None),
                                         (SAMPLER, ":", "none", "sampler")):
            xs, ys = series(rows, robots, aps, column)
            if len(xs) < 2:
                continue
            ax.plot(xs, ys, linestyle=style, marker=marker, color=colour,
                    markerfacecolor=fill, markeredgecolor=colour, linewidth=1.7,
                    markersize=5.5, label=("%s robots" % robots) if tag is None else None)
            peak = max(peak, max(ys))

    ax.set_ylim(0, peak * 1.12)
    ax.set_xlabel("Proposition density, $|AP|/|S|$ [-]")
    ax.set_ylabel("Makespan, $T$ [s]")
    ax.grid(True, alpha=0.35)
    ax.set_axisbelow(True)

    robot_legend = ax.legend(fontsize=9.5, loc="upper left")
    ax.add_artist(robot_legend)
    ax.legend(handles=[
        matplotlib.lines.Line2D([], [], color=thesis_style.INK_MUTED, linestyle="-",
                                label="C-IIRTS"),
        matplotlib.lines.Line2D([], [], color=thesis_style.INK_MUTED, linestyle=":",
                                label="PRRAH")], fontsize=9.5, loc="upper center")

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "makespan_vs_ap_per_state.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    print("automaton  |S|  |AP|   |AP|/|S|")
    seen = {}
    for row in rows:
        a = row["automaton_id"]
        if a not in seen and density(row, aps) is not None:
            seen[a] = (float(row["num_automaton_states"]), float(aps[a]), density(row, aps))
    for a in sorted(seen, key=lambda v: int(v)):
        s, p, d = seen[a]
        print("   %-6s %4d  %4d   %7.3f" % (a, s, p, d))

    print("\nSpearman against C-IIRTS makespan, within each robot count:\n")
    print("  robots      n   |AP|/|S|      |AP|       |S|")
    for robots in ROBOT_COUNTS:
        result = score(rows, robots, aps)
        if result:
            n, ratio, propositions, states = result
            print("  %-6s %6d   %+8.2f  %+8.2f  %+8.2f" % (robots, n, ratio, propositions, states))
    print("\nWrote %s" % path)


if __name__ == "__main__":
    main()
