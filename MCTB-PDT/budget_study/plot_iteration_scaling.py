#!/usr/bin/env python3
"""
How many allocations PRRAH evaluates, against each independent variable.

Two questions are easy to confuse here, so they get a figure each.

  iterations    how many samples PRRAH actually completed. This is not a free parameter: the
                budget is a multiple of the C-IIRTS runtime for the same configuration, so a
                specification that is slow to plan also buys the sampler more time. The counts
                therefore mix how fast a sample is with how much time was granted.

  throughput    samples per second. Dividing out the granted time leaves the cost of a single
                sample, which is the quantity that says how the sampler itself scales.

A caveat the first figure has to carry: the iteration counter is a 16-bit field, so it saturates
at 65535. That affects 1.4% of runs, all of them in the automaton_states sweep at the larger
budgets, and those points are drawn hollow because they are lower bounds rather than counts.

Writes comparison/iteration_scaling.png and comparison/iteration_throughput.png.
Run from the budget_study directory:  python3 plot_iteration_scaling.py
"""

import csv
import glob
import os
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import plot_budget_study as study

OUT_DIR = "comparison"
CEILING = 65535

# Budget is ordered, so one hue light to dark
BUDGET_COLOURS = ["#b7d3f6", "#86b6ef", "#3987e5", "#1c5cab", "#104281"]
MARKERS = ["o", "s", "^", "D", "v"]
INK_MUTED = "#444444"

# panel -> (sweep it comes from, column, axis label)
#
# Only the two variables that move the sample count. Transition-system resolution, capabilities
# per robot and homogeneity each produced five flat lines stacked by budget, which says only that
# a larger multiplier buys more samples - already visible in every other panel and in the budget
# legend itself. Leaving them in spent half the figure restating the axis.
PANELS = [
    ("automaton_states", "num_automaton_states", "Automaton states, $|S|$ [-]"),
    ("number_robots", "num_robots", "Robots, $n$ [-]"),
]


def automaton_states():
    """sweep -> {automaton id: state count}, read from the organizedtests CSVs."""
    table = defaultdict(dict)
    for path in glob.glob(os.path.join("..", "organizedtests", "*", "data", "*.csv")):
        sweep = path.split(os.sep)[-3]
        if os.path.basename(path) in ("statistics.csv", "combined_long.csv"):
            continue
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                try:
                    table[sweep][row["automaton_id"]] = float(row["num_automaton_states"])
                except (KeyError, TypeError, ValueError):
                    continue
    return table


def abscissa(row, column, states):
    if column == "num_automaton_states":
        return states.get(row["sweep"], {}).get(row["automaton_id"])
    try:
        return float(row[column])
    except (KeyError, TypeError, ValueError):
        return None


def panel(ax, rows, sweep, column, xlabel, states, value, logy):
    budgets = study.budgets_of(rows)
    chunk = [r for r in rows if r["sweep"] == sweep]

    for n, budget in enumerate(budgets):
        grouped, censored = defaultdict(list), defaultdict(bool)
        for row in chunk:
            if row["budget_multiplier"] != budget:
                continue
            x = abscissa(row, column, states)
            if x is None:
                continue
            grouped[x].append(value(row))
            if row["sampler_iterations"] >= CEILING:
                censored[x] = True
        if not grouped:
            continue
        xs = sorted(grouped)
        ys = [float(np.median(grouped[x])) for x in xs]
        colour = BUDGET_COLOURS[n % len(BUDGET_COLOURS)]
        ax.plot(xs, ys, marker=MARKERS[n % len(MARKERS)], color=colour, linewidth=1.7,
                markersize=5.5, label="$%g\\times$" % budget)
        # Saturated counters are lower bounds, so they are drawn hollow
        hollow = [(x, y) for x, y in zip(xs, ys) if censored[x]]
        if hollow:
            ax.scatter([h[0] for h in hollow], [h[1] for h in hollow], s=58,
                       facecolors="none", edgecolors=colour, linewidths=1.4, zorder=4)

    if logy:
        ax.set_yscale("log")
    else:
        ax.set_ylim(bottom=0)
    ax.set_xlabel(xlabel)
    ax.grid(True, which="both", alpha=0.35)
    ax.set_axisbelow(True)


def figure(rows, states, value, ylabel, filename, logy):
    # Two panels and a slot for the legend, which needs the room: five budgets sitting inside
    # either panel would land on the data
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.2),
                             gridspec_kw={"width_ratios": [1, 1, 0.42]})
    for ax, (sweep, column, xlabel) in zip(axes.flat, PANELS):
        panel(ax, rows, sweep, column, xlabel, states, value, logy)
        ax.set_ylabel(ylabel)

    spare = axes.flat[len(PANELS)]
    handles, labels = axes.flat[0].get_legend_handles_labels()
    spare.axis("off")
    spare.legend(handles, labels, loc="center", title="Sampler budget, $b$ [-]", fontsize=11)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, filename)
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


def main():
    rows = study.load()
    states = automaton_states()
    os.makedirs(OUT_DIR, exist_ok=True)

    censored = sum(1 for r in rows if r["sampler_iterations"] >= CEILING)
    print("%d runs, %d at the 16-bit iteration ceiling (%.2f%%)\n"
          % (len(rows), censored, 100.0 * censored / len(rows)))

    print("Wrote %s" % figure(rows, states, lambda r: r["sampler_iterations"],
                              "Iterations, $N$ [-]", "iteration_scaling.png", True))
    print("Wrote %s" % figure(
        rows, states,
        lambda r: r["sampler_iterations"] / r["sampler_time_s"] if r["sampler_time_s"] > 0 else 0,
        "Throughput [samples/s]", "iteration_throughput.png", True))

    print("\nmedian throughput by sweep (100x budget):")
    for sweep, _, _ in PANELS:
        chunk = [r for r in rows if r["sweep"] == sweep and r["budget_multiplier"] == 100
                 and r["sampler_time_s"] > 0]
        if chunk:
            tp = [r["sampler_iterations"] / r["sampler_time_s"] for r in chunk]
            print("  %-28s %8.0f samples/s" % (sweep, np.median(tp)))


if __name__ == "__main__":
    main()
