#!/usr/bin/env python3
"""
Where each planner wins, across the whole study.

This is the aggregate view: the two planners occupy different regimes, and which one wins is
largely decided before either of them starts searching.

  robot count     the discriminator. The sampler takes about a third of the small-team runs and
                  effectively none of the large-team ones
  automaton       the second axis: some specifications the sampler never loses, others it never
                  wins, independent of team size

Styling matches the other report figures: Times New Roman, no figure title, print palette.

Run from the budget_study directory:  python3 plot_win_regimes.py
"""

import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import plot_budget_study as study

PLOTS_DIR = "plots"
OUTCOME_COLORS = {"sampler": "#256abf", "tie": "#b5b4ae", "tree": "#c2501f"}
OUTCOME_LABELS = {"sampler": "Sampler better", "tie": "Tie", "tree": "Tree planner better"}
INK, INK_MUTED, SURFACE = "#000000", "#444444", "#ffffff"

plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "Nimbus Roman No9 L", "Liberation Serif", "DejaVu Serif"],
    "mathtext.fontset": "stix",
    "font.size": 11,
    "axes.labelsize": 12,
    "legend.fontsize": 9.5,
    "figure.facecolor": SURFACE,
    "axes.facecolor": SURFACE,
    "savefig.facecolor": SURFACE,
    "axes.edgecolor": INK,
    "axes.linewidth": 0.8,
    "text.color": INK,
    "axes.labelcolor": INK,
    "xtick.color": INK,
    "ytick.color": INK,
    "xtick.direction": "in",
    "ytick.direction": "in",
    "grid.color": "#cccccc",
    "grid.linewidth": 0.5,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "legend.frameon": True,
    "legend.edgecolor": "#000000",
    "legend.facecolor": "#ffffff",
    "legend.framealpha": 1.0,
    "legend.fancybox": False,
})


def stacked_shares(ax, groups, labels, xlabel):
    """One stacked bar per group: the share of its runs each outcome took."""
    bottoms = np.zeros(len(groups))
    positions = np.arange(len(groups))
    for outcome in ("sampler", "tie", "tree"):
        values = np.array([
            100.0 * sum(1 for r in rows if r["outcome"] == outcome) / len(rows)
            for rows in groups])
        ax.bar(positions, values, bottom=bottoms, width=0.78,
               color=OUTCOME_COLORS[outcome], label=OUTCOME_LABELS[outcome],
               edgecolor=SURFACE, linewidth=1.5)
        bottoms += values
    ax.set_xticks(positions)
    # Fleet homogeneity reaches fourteen levels with two decimals each, which collide flat
    ax.set_xticklabels(labels, rotation=45 if len(labels) > 10 else 0,
                       ha="right" if len(labels) > 10 else "center",
                       fontsize=9 if len(labels) > 10 else 10)
    ax.set_xlim(-0.65, len(groups) - 0.35)
    ax.set_ylim(0, 100)
    ax.set_xlabel(xlabel)
    ax.set_ylabel("Share of runs [%]")
    ax.grid(True, axis="y", alpha=0.35)
    ax.set_axisbelow(True)


# Each sweep against the variable it actually varies, so a panel reads as that experiment did
SWEEP_PANELS = [
    ("automaton_states", "automaton_id", "Automaton"),
    ("number_robots", "num_robots", "Robots, $n$ [-]"),
    ("transition_system_regions", "num_ts_regions", "Transition-system regions, $|Q|$ [-]"),
    ("average_capabilities", "average_capabilities", "Capabilities per robot, $\\bar{c}$ [-]"),
]

# Left out of this figure entirely, panels and scatter alike. Its variable is distinct
# capabilities divided by team size, so its levels are an inverse proxy for the robot count
# rather than an independent axis, and it moves the makespan by one to three percent.
EXCLUDED_SWEEPS = {"robot_homogeneity"}


def tick_label(value):
    """Drop the trailing zeros the CSVs carry on their float parameters."""
    return ("%g" % value) if value % 1 else "%d" % value


def panel_for_sweep(ax, rows, sweep, column, xlabel):
    """Outcome share against one sweep's own independent variable."""
    chunk = [r for r in rows if r["sweep"] == sweep and column in r]
    levels = sorted({float(r[column]) for r in chunk})
    groups = [[r for r in chunk if float(r[column]) == level] for level in levels]
    stacked_shares(ax, groups, [tick_label(v) for v in levels], xlabel)
    ax.set_title(study.PRETTY.get(sweep, sweep))


def main():
    rows = [r for r in study.load() if r["sweep"] not in EXCLUDED_SWEEPS]
    os.makedirs(PLOTS_DIR, exist_ok=True)

    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9))
    for ax, (sweep, column, xlabel) in zip(axes.flat, SWEEP_PANELS):
        panel_for_sweep(ax, rows, sweep, column, xlabel)

    axes.flat[0].legend(loc="lower left", bbox_to_anchor=(0.0, 1.10), ncol=3)
    fig.tight_layout()

    path = os.path.join(PLOTS_DIR, "win_regimes.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    # The readings the figure is there to support, printed so they can be quoted directly
    counted = [r for r in rows if "num_robots" in r]
    print("%d runs; %d carry a robot count (transition_system_regions does not vary it)\n"
          % (len(rows), len(counted)))
    small = [r for r in counted if int(r["num_robots"]) <= 6]
    large = [r for r in counted if int(r["num_robots"]) >= 12]
    for label, chunk in (("teams of 3-6", small), ("teams of 12+", large)):
        share = study.shares(chunk)
        print("  %-14s sampler %5.1f%%  tie %5.1f%%  tree %5.1f%%  (n=%d)"
              % (label, share["sampler"], share["tie"], share["tree"], len(chunk)))
    print("\nWrote %s" % path)


if __name__ == "__main__":
    main()
