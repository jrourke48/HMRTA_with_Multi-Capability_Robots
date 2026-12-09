#!/usr/bin/env python3
"""
The robot configuration space on its own, before any automaton is composed with it.

A team of n robots over a transition system of |S| task regions has |S|^n joint configurations.
Nothing about the specification is involved yet - this is the state space the planner must search
one million joint configurations.
between four and five robots.

This is the counting argument for not building the product explicitly, stated independently of the
measurements in product_automaton_scaling.csv: those timings show what the explosion costs on this
machine, while this figure shows that the explosion is a property of the problem.

No input data. Writes
    output/robot_config_space.png

Run from the Automatons directory:  python3 plot_config_space.py
"""

import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT_DIR = "output"

TASK_REGIONS = 10
ROBOTS = list(range(1, 7))

# Cal Poly Mustang green, the official brand colour. One series, so colourblind separation is
# not in question; it carries 13.6:1 contrast against the white surface, well past the 4.5:1 floor.
GREEN = "#154734"
SURFACE, INK, INK_MUTED = "#ffffff", "#000000", "#444444"

plt.rcParams.update({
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


def plot(counts):
    """Log axis, because six bars spanning five decades cannot share a linear one.

    On a linear axis the first five bars are drawn flat against the baseline and only the
    six-robot bar is visible, which is dramatic but unreadable. The log axis keeps every bar
    legible and turns the constant factor of ten per added robot into a constant bar height
    increment, so the exponential growth reads straight off the figure. Each bar carries its
    count as a direct label, since reading an exact value off a log axis is guesswork.
    """
    fig, ax = plt.subplots(figsize=(8, 5.4))

    ax.bar(ROBOTS, counts, width=0.62, color=GREEN, edgecolor=INK, linewidth=0.6, zorder=3)

    for n, value in zip(ROBOTS, counts):
        ax.annotate(format(value, ","), xy=(n, value), xytext=(0, 5),
                    textcoords="offset points", ha="center", va="bottom",
                    fontsize=10.5, color=INK, zorder=4)

    ax.set_yscale("log")
    ax.set_ylim(top=counts[-1] * 2.5)
    ax.set_xticks(ROBOTS)
    ax.set_xlabel("Robots, $n$ [-]")
    ax.set_ylabel("Joint robot configurations, $|S|^{\\,n}$ [-]")
    ax.grid(True, axis="y", which="both", alpha=0.3)
    ax.set_axisbelow(True)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "robot_config_space.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


def report(counts):
    header = "%-8s %16s %12s" % ("robots", "configurations", "growth")
    print("\n%d task regions\n" % TASK_REGIONS)
    print(header)
    print("-" * len(header))
    for n, value in zip(ROBOTS, counts):
        growth = "-" if n == 1 else "x%d" % TASK_REGIONS
        print("%-8d %16s %12s" % (n, format(value, ","), growth))


def main():
    counts = [TASK_REGIONS ** n for n in ROBOTS]
    os.makedirs(OUT_DIR, exist_ok=True)
    report(counts)
    print("\nWrote %s" % plot(counts))


if __name__ == "__main__":
    main()
