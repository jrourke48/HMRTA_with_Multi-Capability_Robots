#!/usr/bin/env python3
"""
Makespan against total fleet capability, one panel per sweep with the automaton held fixed.

Total fleet capability, C_fleet = n * cbar, is the one fleet-level quantity that survives every
control applied in the sensitivity analysis, with a controlled correlation near -0.95. No study
sweeps it directly: the robot-count study moves it through n, the average-capabilities study
through cbar, the homogeneity study through both, and the automaton-states study through its four
robot counts. The transition-system study holds the fleet fixed and is therefore absent here.

Pooling the studies into a single scatter was the obvious first attempt and it is the wrong
figure: pooled, the correlation falls to -0.52, not because the effect is weak but because the
vertical spread at any capability is mostly which automaton the point came from. Each panel below
instead draws one line per automaton, so the specification is fixed along a line and the
remaining movement is capability doing the work. The per-panel correlations printed to the console
are the controlled ones, and they are what the results chapter quotes.

C-IIRTS is drawn solid and PRRAH dotted in the same colour, as in the other makespan figures.

Writes comparison/fleet_capability.png. Run from the organizedtests directory:
    python3 scripts/plot_fleet_capability.py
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
FLEET = "total_robot_capabilities"
TREE = "tree_makespan_seconds"
SAMPLER = "random_sampling_makespan_seconds"
CONFIGS_PER_PANEL = 4

COLOURS = thesis_style.PALETTE[:4]
MARKERS = ["o", "s", "^", "D"]

# The transition-system sweep is omitted: it holds the fleet constant, so it has no abscissa here
PANELS = [
    ("number_robots", "Number of robots"),
    ("average_capabilities", "Average capabilities"),
    ("robot_homogeneity", "Robot homogeneity, $h$ [-]"),
    ("automaton_states", "Automaton states, $|S|$ [-]"),
]


def pick(rows, count=CONFIGS_PER_PANEL):
    """Automata spread across the available range rather than the first few."""
    ids = sorted({r["automaton_id"] for r in rows}, key=lambda v: int(v))
    if len(ids) <= count:
        return ids
    step = (len(ids) - 1) / float(count - 1)
    return [ids[int(round(n * step))] for n in range(count)]


def series(rows, column):
    """Median makespan per fleet-capability value."""
    grouped = defaultdict(list)
    for row in rows:
        try:
            x, y = float(row[FLEET]), float(row[column])
        except (KeyError, TypeError, ValueError):
            continue
        if y > 0:
            grouped[x].append(y)
    xs = sorted(grouped)
    return xs, [float(np.median(grouped[x])) for x in xs]


def main():
    rows = md.load()
    os.makedirs(OUT_DIR, exist_ok=True)

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 9))
    report = []

    for ax, (sweep, title) in zip(axes.flat, PANELS):
        chunk = [r for r in rows if r["sweep"] == sweep]
        peak = 0.0
        for n, automaton in enumerate(pick(chunk)):
            subset = [r for r in chunk if r["automaton_id"] == automaton]
            colour, marker = COLOURS[n % 4], MARKERS[n % 4]
            for column, style, fill in ((TREE, "-", colour), (SAMPLER, ":", "none")):
                xs, ys = series(subset, column)
                if len(xs) < 2:
                    continue
                ax.plot(xs, ys, linestyle=style, marker=marker, color=colour,
                        markerfacecolor=fill, markeredgecolor=colour, linewidth=1.7,
                        markersize=5.5,
                        label="Automaton %s" % automaton if style == "-" else None)
                peak = max(peak, max(ys))

            # The controlled correlation: automaton fixed, capability varying along the line
            pairs = [(r[FLEET], r[TREE]) for r in subset if r[TREE] > 0]
            # Both sides must vary: a slice whose makespan never moves has no correlation to
            # report, and including its NaN would silently destroy the median below
            if len({p[0] for p in pairs}) > 2 and len({p[1] for p in pairs}) > 1:
                rho = stats.spearmanr([p[0] for p in pairs], [p[1] for p in pairs])[0]
                if rho == rho:
                    report.append((sweep, automaton, len(pairs), rho))

        ax.set_ylim(0, peak * 1.12 if peak else 1.0)
        ax.set_xlabel("Total fleet capability, $C_{fleet}$ [-]")
        ax.set_ylabel("Makespan, $T$ [s]")
        ax.set_title(title)
        ax.grid(True, alpha=0.35)
        ax.set_axisbelow(True)

        automata_legend = ax.legend(fontsize=9, loc="upper right")
        ax.add_artist(automata_legend)
        ax.legend(handles=[
            matplotlib.lines.Line2D([], [], color=thesis_style.INK_MUTED, linestyle="-",
                                    label="C-IIRTS"),
            matplotlib.lines.Line2D([], [], color=thesis_style.INK_MUTED, linestyle=":",
                                    label="PRRAH")], fontsize=9, loc="upper center")

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "fleet_capability.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    print("controlled Spearman within each (sweep, automaton) slice:\n")
    print("  %-26s %-10s %5s %8s" % ("sweep", "automaton", "n", "rho"))
    for sweep, automaton, n, rho in report:
        print("  %-26s %-10s %5d %+8.2f" % (sweep, automaton, n, rho))
    values = [r[3] for r in report]
    print("\n  median controlled rho = %+.2f over %d slices" % (np.median(values), len(values)))

    pooled = [r for r in rows if r[TREE] > 0]
    print("  pooled rho (for contrast)  = %+.2f over %d configurations"
          % (stats.spearmanr([r[FLEET] for r in pooled], [r[TREE] for r in pooled])[0],
             len(pooled)))
    print("\nWrote %s" % path)


if __name__ == "__main__":
    main()
