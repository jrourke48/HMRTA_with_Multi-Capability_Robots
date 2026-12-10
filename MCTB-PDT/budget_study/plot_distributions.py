#!/usr/bin/env python3
"""
Three views of the model-gap distribution that a box plot cannot give.

  ecdf          every percentile at once - read off "what fraction of runs were within x%"
  ridgeline     the shape of the distribution, including the tie spike and the long tail that
                a box plot collapses into a median line and a whisker
  tie corridor  the raw pairing of the two planners, with the tie rule drawn as the region it
                actually is rather than a line at zero

Styling matches the other report figures: Times New Roman, no figure title, print palette.

Run from the budget_study directory:  python3 plot_distributions.py
"""

import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import plot_budget_study as study

PLOTS_DIR = "plots"

# Budget is ordered, so one hue light-to-dark
BUDGET_COLORS = ["#b7d3f6", "#86b6ef", "#3987e5", "#1c5cab", "#104281"]
OUTCOME_COLORS = {"sampler": "#256abf", "tie": "#b5b4ae", "tree": "#c2501f"}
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


# --------------------------------------------------------------------------- 1
def plot_ecdf(rows, budgets):
    """Cumulative distribution: the whole curve, so any percentile can be read directly."""
    fig, ax = plt.subplots(figsize=(9.5, 6))
    ax.axvspan(-study.TIE_PERCENT, study.TIE_PERCENT, color="#d6d5d0", alpha=0.9, zorder=0)
    ax.axvline(0.0, color=INK_MUTED, linestyle="--", linewidth=0.8, zorder=1)

    for n, b in enumerate(budgets):
        values = np.sort(np.array(study.gaps(rows, budget=b)))
        fraction = np.arange(1, values.size + 1) / values.size
        ax.step(values, 100.0 * fraction, where="post", linewidth=1.8,
                color=BUDGET_COLORS[n % len(BUDGET_COLORS)], label="$%g\\times$" % b)

    ax.axhline(50.0, color=INK_MUTED, linewidth=0.6, linestyle=":")
    ax.text(ax.get_xlim()[0], 50.5, " median", fontsize=8.5, color=INK_MUTED, va="bottom")

    ax.set_xlim(-50, 120)
    ax.set_ylim(0, 100)
    ax.set_xlabel("Model gap, $g$ [%]")
    ax.set_ylabel("Runs at or below this gap [%]")
    ax.grid(True, alpha=0.4)
    ax.legend(title="Budget", loc="lower right")

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "gap_ecdf.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


# --------------------------------------------------------------------------- 2
def density(values, grid, bandwidth):
    """Gaussian kernel density on a fixed grid.

    Written out rather than taken from scipy, which is not a dependency of this project, and
    rather than matplotlib's violinplot, whose automatic bandwidth oversmooths the spike at zero
    into nothing - and that spike is the point of the figure.
    """
    values = np.asarray(values, dtype=float)
    diff = (grid[:, None] - values[None, :]) / bandwidth
    return np.exp(-0.5 * diff * diff).sum(axis=1) / (values.size * bandwidth * np.sqrt(2 * np.pi))


def plot_ridgeline(rows, budgets):
    """One density per budget: shows the tie spike and the long positive tail together."""
    fig, ax = plt.subplots(figsize=(9.5, 6.5))
    grid = np.linspace(-45, 110, 600)
    spacing = 1.0

    for n, b in enumerate(reversed(budgets)):
        values = [v for v in study.gaps(rows, budget=b) if -45 <= v <= 110]
        curve = density(values, grid, bandwidth=2.0)
        curve = curve / curve.max()          # each row scaled to its own peak
        base = n * spacing
        color = BUDGET_COLORS[(len(budgets) - 1 - n) % len(BUDGET_COLORS)]
        ax.fill_between(grid, base, base + curve, color=color, alpha=0.9, zorder=n * 2)
        ax.plot(grid, base + curve, color=INK, linewidth=0.7, zorder=n * 2 + 1)
        ax.text(-47, base + 0.12, "$%g\\times$" % b, ha="right", va="bottom", fontsize=11)

    ax.axvspan(-study.TIE_PERCENT, study.TIE_PERCENT, color="#555555", alpha=0.18,
               zorder=len(budgets) * 2 + 1)
    ax.axvline(0.0, color=INK_MUTED, linestyle="--", linewidth=0.8,
               zorder=len(budgets) * 2 + 2)

    ax.set_xlim(-52, 110)
    ax.set_ylim(-0.1, len(budgets) * spacing + 1.15)
    ax.set_yticks([])
    ax.set_xlabel("Model gap, $g$ [%]")
    ax.set_ylabel("Sampler budget, $b$ [-]")
    ax.spines["left"].set_visible(False)
    ax.grid(True, axis="x", alpha=0.4)

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "gap_ridgeline.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


# --------------------------------------------------------------------------- 3
def plot_tie_corridor(rows, budgets):
    """The raw pairing, with the tie rule drawn as the corridor it actually is.

    A tie is any difference under 1% OR under 10 seconds, so on a makespan-vs-makespan plot it
    is a band whose half-width is max(10 s, 1% of the tree's makespan) - wide in absolute terms
    for short plans, narrow in relative terms for long ones. Drawing it as a line at y = x would
    misrepresent every point near the diagonal.
    """
    shown = [budgets[0], budgets[-1]]
    fig, axes = plt.subplots(1, 2, figsize=(13, 6), sharex=True, sharey=True)

    everything = [r for r in rows]
    limit = max(max(r["tree_makespan"] for r in everything),
                max(r["sampler_makespan"] for r in everything)) * 1.05
    span = np.linspace(1.0, limit, 400)
    half = np.maximum(study.TIE_SECONDS, span * study.TIE_PERCENT / 100.0)

    for ax, b in zip(axes, shown):
        chunk = study.subset(rows, budget=b)
        ax.fill_between(span, span - half, span + half, color="#d6d5d0", alpha=0.95, zorder=0,
                        label="Tie corridor")
        ax.plot(span, span, color=INK_MUTED, linewidth=0.8, linestyle="--", zorder=1)

        for outcome, label in (("tie", "Tie"), ("sampler", "Sampler better"),
                               ("tree", "Tree better")):
            points = [r for r in chunk if r["outcome"] == outcome]
            if not points:
                continue
            ax.scatter([r["tree_makespan"] for r in points],
                       [r["sampler_makespan"] for r in points],
                       s=11, alpha=0.5, linewidths=0, zorder=2,
                       color=OUTCOME_COLORS[outcome], label="%s (%d)" % (label, len(points)))

        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xlim(8, limit)
        ax.set_ylim(8, limit)
        ax.set_aspect("equal")
        ax.set_xlabel("C-IIRTS makespan, $T_{tree}$ [s]")
        ax.text(0.04, 0.95, "$%g\\times$ budget" % b, transform=ax.transAxes,
                fontsize=12, va="top")
        ax.grid(True, which="both", alpha=0.3)

    axes[0].set_ylabel("PRRAH makespan, $T_{PRRAH}$ [s]")
    axes[0].legend(loc="lower right", markerscale=2.0)

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "tie_corridor.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


def main():
    rows = study.load()
    budgets = study.budgets_of(rows)
    os.makedirs(PLOTS_DIR, exist_ok=True)

    print("%d runs, budgets %s\n" % (len(rows), ", ".join("%gx" % b for b in budgets)))

    # A couple of readings the ECDF is there to support, printed so they can be quoted
    for b in budgets:
        values = np.array(study.gaps(rows, budget=b))
        within = 100.0 * np.mean(np.abs(values) <= 10.0)
        print("  %-6s %5.1f%% of runs land within +/-10%% of the tree planner" % ("%gx" % b, within))

    print()
    for path in (plot_ecdf(rows, budgets),
                 plot_ridgeline(rows, budgets),
                 plot_tie_corridor(rows, budgets)):
        print("Wrote %s" % path)


if __name__ == "__main__":
    main()
