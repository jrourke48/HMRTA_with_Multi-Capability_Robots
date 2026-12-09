#!/usr/bin/env python3
"""
How the product automaton scales with the size of the robot team.

The product automaton is the exact baseline: it composes the Buchi automaton with the joint
state space of every robot, so its size is |Q| * |S|^n for n robots over |S| transition-system
regions. That exponent is the whole argument for not building it, and these two figures are the
evidence - one for the size of the structure, one for the time it costs to build and search.

Reads output/product_automaton_scaling.csv (written by TestingAutomaton) and writes
    output/product_scaling_size.png   nodes and edges against team size
    output/product_scaling_time.png   construction and search time against team size

Run from the Automatons directory:  python3 plot_scaling.py
"""

import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

CSV_PATH = os.path.join("output", "product_automaton_scaling.csv")
OUT_DIR = "output"

# Restrained academic hues for print. Validated colourblind-safe on all pairs: worst case
# dE 9.4 (deutan). Matplotlib's defaults were not an option - their green and orange sit
# dE 0.7 apart under protanopia, indistinguishable to a red-green colourblind reader.
BLUE, ORANGE, AQUA = "#256abf", "#c2501f", "#178a60"
SURFACE, INK, INK_MUTED = "#ffffff", "#000000", "#444444"

# The product's state ids are uint16, so the construction cannot represent more states than this
STATE_ID_LIMIT = 65536

plt.rcParams.update({
    # Times New Roman to match the thesis body text; stix is the serif math set, so an
    # exponent in a legend entry does not fall back to a sans-serif face
    "font.family": "serif",
    "font.serif": ["Times New Roman", "Nimbus Roman No9 L", "Liberation Serif", "DejaVu Serif"],
    "mathtext.fontset": "stix",
    "font.size": 12,
    "axes.labelsize": 13,
    "legend.fontsize": 11,
    "xtick.labelsize": 11,
    "ytick.labelsize": 11,
    "figure.facecolor": SURFACE,
    "axes.facecolor": SURFACE,
    "savefig.facecolor": SURFACE,
    "axes.edgecolor": "#000000",
    "axes.linewidth": 0.8,
    "axes.labelcolor": INK,
    "text.color": INK,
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


def load():
    if not os.path.exists(CSV_PATH):
        sys.exit("%s not found - run output/TestingAutomaton.exe first." % CSV_PATH)
    with open(CSV_PATH, newline="") as f:
        rows = [r for r in csv.DictReader(f) if (r.get("num_robots") or "").strip()]
    if not rows:
        sys.exit("%s has no data rows." % CSV_PATH)
    return rows


def column(rows, name, cast=float):
    """A column, or None when this CSV predates it."""
    if name not in rows[0]:
        return None
    try:
        return [cast(r[name]) for r in rows]
    except (TypeError, ValueError):
        return None


def plot_size(rows):
    robots = column(rows, "num_robots", int)
    states = column(rows, "product_states", int)
    edges = column(rows, "product_edges", int)
    nba = column(rows, "nba_states", int)
    ts = column(rows, "ts_states", int)

    fig, ax = plt.subplots(figsize=(9, 6))

    ax.plot(robots, states, "o-", color=BLUE, linewidth=2, markersize=9, label="Product states")
    ax.plot(robots, edges, "s-", color=ORANGE, linewidth=2, markersize=8, label="Product edges")

    # The theoretical size, taken from the automata actually used rather than assumed
    # constants. S is the Buchi automaton's state set and Q the transition system's regions:
    # each robot contributes an independent factor of |Q|, so the exponent sits on Q.
    if nba and ts:
        bound = [nba[0] * ts[0] ** n for n in robots]
        ax.plot(robots, bound, "^--", color=AQUA, linewidth=1.8, markersize=8,
                label="$|S|\\,|Q|^{\\,n} = %d \\cdot %d^{\\,n}$" % (nba[0], ts[0]))

    ax.set_yscale("log")
    ax.set_xticks(robots)
    ax.set_xlabel("Robots, $n$ [-]")
    ax.set_ylabel("State and edge count [-]")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(loc="upper left")

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "product_scaling_size.png")
    fig.savefig(path, dpi=200)
    plt.close(fig)
    return path


def plot_linear(rows):
    """The same growth on linear axes, where the explosion looks like one.

    A log axis is the right choice for reading the growth rate off a straight line, but it also
    flattens the thing being described: four orders of magnitude of edge growth become a gentle
    slope. On linear axes the first three team sizes sit almost on the baseline and the fourth
    leaves the panel, which is what the state-space explosion actually does and what makes
    explicit product construction unusable past a handful of robots.

    Three panels because the quantities differ by two orders of magnitude at the largest team,
    and a single linear axis would pin states and the bound to zero against the edge count.
    """
    robots = column(rows, "num_robots", int)
    states = column(rows, "product_states", int)
    edges = column(rows, "product_edges", int)
    nba = column(rows, "nba_states", int)
    ts = column(rows, "ts_states", int)
    times_ms = column(rows, "product_time_ms")

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.8))

    ax = axes[0]
    ax.plot(robots, states, "o-", color=BLUE, linewidth=2, markersize=8, label="Product states")
    if nba and ts:
        bound = [nba[0] * ts[0] ** n for n in robots]
        ax.plot(robots, bound, "^--", color=AQUA, linewidth=1.8, markersize=8,
                label="$|S|\\,|Q|^{\\,n} = %d \\cdot %d^{\\,n}$" % (nba[0], ts[0]))
    ax.set_ylabel("Product states [-]")
    ax.legend(loc="upper left")

    axes[1].plot(robots, edges, "s-", color=ORANGE, linewidth=2, markersize=8)
    axes[1].set_ylabel("Product edges [-]")

    if times_ms is not None:
        axes[2].plot(robots, [t / 1000.0 for t in times_ms], "o-", color=BLUE,
                     linewidth=2, markersize=8)
    axes[2].set_ylabel("Construction and search time, $t$ [s]")

    for ax in axes:
        ax.set_xticks(robots)
        ax.set_xlabel("Robots, $n$ [-]")
        ax.set_ylim(bottom=0)
        ax.grid(True, alpha=0.3)
        ax.set_axisbelow(True)
        # Thousands separators, since the counts run to six figures and a bare 689503 is
        # hard to read off an axis
        ax.get_yaxis().set_major_formatter(
            matplotlib.ticker.FuncFormatter(lambda v, _: format(int(v), ",")))

    axes[2].get_yaxis().set_major_formatter(
        matplotlib.ticker.FuncFormatter(lambda v, _: ("%g" % v)))

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "product_scaling_linear.png")
    fig.savefig(path, dpi=200, bbox_inches="tight")
    plt.close(fig)
    return path


def exponential_fit(xs, ys):
    """Least squares on log y, which is the straight line a log axis is drawing anyway.

    Returns the coefficients of t = a * b^n together with the coefficient of determination,
    computed in log space because that is the space the fit was performed in. Quoting an R^2
    from the linear residuals instead would be dominated by the largest point and say nothing
    about the three smaller ones. Plain Python rather than numpy, to keep this script's
    dependencies to matplotlib alone.
    """
    n = len(xs)
    logs = [math.log(y) for y in ys]
    sum_x, sum_y = sum(xs), sum(logs)
    sum_xx = sum(x * x for x in xs)
    sum_xy = sum(x * y for x, y in zip(xs, logs))
    slope = (n * sum_xy - sum_x * sum_y) / (n * sum_xx - sum_x * sum_x)
    intercept = (sum_y - slope * sum_x) / n

    mean = sum_y / n
    predicted = [intercept + slope * x for x in xs]
    residual = sum((y - p) ** 2 for y, p in zip(logs, predicted))
    total = sum((y - mean) ** 2 for y in logs)
    return math.exp(intercept), math.exp(slope), 1.0 - residual / total


def plot_time(rows):
    robots = column(rows, "num_robots", int)
    times_ms = column(rows, "product_time_ms")

    if times_ms is None:
        print("  No product_time_ms column - re-run TestingAutomaton to record timings.")
        return None

    seconds = [t / 1000.0 for t in times_ms]

    fig, ax = plt.subplots(figsize=(9, 6))
    # Log scale because the time spans five orders of magnitude, where exponential growth reads
    # as a straight line - and where the fitted line can be drawn as one.
    ax.plot(robots, seconds, "o-", color=BLUE, linewidth=2, markersize=9, zorder=3,
            label="Measured")

    # The fitted growth rate is the number the figure exists to report: each added robot costs
    # a constant multiple of the last one, and that multiple is far larger than the |Q| = 6
    # branching of the state space alone, because the search cost follows the edge count.
    scale, base, r_squared = exponential_fit(robots, seconds)
    span = [robots[0] + 0.06 * i * (robots[-1] - robots[0]) for i in range(17)]
    ax.plot(span, [scale * base ** x for x in span], "--", color=ORANGE, linewidth=1.6, zorder=2,
            label="$t = %.2f\\times10^{%d}\\,\\cdot\\,%.1f^{\\,n}$,   $R^2 = %.3f$"
                  % (scale / 10 ** math.floor(math.log10(scale)),
                     math.floor(math.log10(scale)), base, r_squared))

    ax.set_yscale("log")
    ax.set_xticks(robots)
    ax.set_xlabel("Robots, $n$ [-]")
    ax.set_ylabel("Construction and search time, $t$ [s]")
    ax.grid(True, which="both", alpha=0.3)
    ax.set_axisbelow(True)
    ax.legend(loc="upper left")

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "product_scaling_time.png")
    fig.savefig(path, dpi=200)
    plt.close(fig)
    return path


def report(rows):
    robots = column(rows, "num_robots", int)
    states = column(rows, "product_states", int)
    edges = column(rows, "product_edges", int)
    times_ms = column(rows, "product_time_ms")

    header = "%-8s %12s %14s %12s" % ("robots", "states", "edges", "time (s)")
    print("\n" + header)
    print("-" * len(header))
    for n, row in enumerate(rows):
        time_text = "%12.2f" % (times_ms[n] / 1000.0) if times_ms else "%12s" % "-"
        print("%-8d %12s %14s %s" % (
            robots[n], "{:,}".format(states[n]), "{:,}".format(edges[n]), time_text))

    print("\nGrowth per added robot:")
    for n in range(1, len(robots)):
        parts = ["states x%.1f" % (states[n] / states[n - 1]),
                 "edges x%.1f" % (edges[n] / edges[n - 1])]
        if times_ms and times_ms[n - 1] > 0:
            parts.append("time x%.1f" % (times_ms[n] / times_ms[n - 1]))
        print("  %d -> %d robots:  %s" % (robots[n - 1], robots[n], ",  ".join(parts)))


def main():
    rows = load()
    os.makedirs(OUT_DIR, exist_ok=True)
    report(rows)

    print()
    for path in (plot_size(rows), plot_time(rows), plot_linear(rows)):
        if path:
            print("Wrote %s" % path)


if __name__ == "__main__":
    main()
