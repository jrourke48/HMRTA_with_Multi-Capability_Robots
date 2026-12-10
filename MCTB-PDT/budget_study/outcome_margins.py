#!/usr/bin/env python3
"""
Not just how often each planner wins, but by how much.

The win/tie/lose tables answer frequency. They say nothing about stakes: a study where the
sampler loses 58% of the time by 2% is a very different result from one where it loses 58% of
the time by 40%. This reports the margin conditional on the outcome - the distribution of the
gap among the runs the sampler won, and separately among the runs it lost.

Outputs
    comparison/outcome_margins.csv   per budget and per study
    comparison/outcome_margins.tex   the per-budget table as booktabs LaTeX
    plots/outcome_bands.png          frequency and magnitude in one diverging chart

Run from the budget_study directory:  python3 outcome_margins.py
"""

import csv
import os
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Reuse the loader and the tie rule so this can never disagree with the other figures
import plot_budget_study as study

OUT_DIR = "comparison"
PLOTS_DIR = "plots"

# Magnitude bands, in percent. The tie band is whatever classify() calls a tie, so these only
# ever apply to runs that already cleared both tie thresholds.
BANDS = [25.0, 10.0]

SAMPLER_SHADES = ["#104281", "#3987e5", "#9ec5f4"]   # big win -> small win
TIE_SHADE = "#d6d5d0"
TREE_SHADES = ["#f3c0a6", "#d4703f", "#8c3410"]      # small loss -> big loss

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


def band_of(row):
    """Which magnitude band a run falls in, as a signed index from -3 (big loss) to +3 (big win)."""
    if row["outcome"] == "tie":
        return 0
    size = abs(row["model_gap"])
    rank = 3 if size >= BANDS[0] else (2 if size >= BANDS[1] else 1)
    return rank if row["outcome"] == "sampler" else -rank


def margins(rows, outcome):
    """Distribution of the margin among runs with this outcome, as positive percentages."""
    values = sorted(abs(r["model_gap"]) for r in rows if r["outcome"] == outcome)
    seconds = sorted(abs(r["delta"]) for r in rows if r["outcome"] == outcome)
    if not values:
        return None
    quartiles = statistics.quantiles(values, n=4) if len(values) >= 4 else [values[0]] * 3
    return {
        "n": len(values),
        "share": 100.0 * len(values) / len(rows),
        "median": statistics.median(values),
        "mean": statistics.mean(values),
        "p25": quartiles[0],
        "p75": quartiles[2],
        "max": values[-1],
        "median_seconds": statistics.median(seconds),
    }


def row_for(label, rows):
    won, lost = margins(rows, "sampler"), margins(rows, "tree")
    tie_share = study.shares(rows)["tie"]
    return {
        "group": label,
        "runs": len(rows),
        "win_pct": "" if not won else "%.1f" % won["share"],
        "win_median_gap": "" if not won else "%.1f" % won["median"],
        "win_p75_gap": "" if not won else "%.1f" % won["p75"],
        "win_max_gap": "" if not won else "%.1f" % won["max"],
        "win_median_seconds": "" if not won else "%.0f" % won["median_seconds"],
        "tie_pct": "%.1f" % tie_share,
        "lose_pct": "" if not lost else "%.1f" % lost["share"],
        "lose_median_gap": "" if not lost else "%.1f" % lost["median"],
        "lose_p75_gap": "" if not lost else "%.1f" % lost["p75"],
        "lose_max_gap": "" if not lost else "%.1f" % lost["max"],
        "lose_median_seconds": "" if not lost else "%.0f" % lost["median_seconds"],
    }


def print_table(title, records):
    print("\n%s\n" % title)
    head = ("%-26s %6s | %6s %8s %8s %8s | %6s | %6s %8s %8s %8s"
            % ("", "runs", "win %", "median", "p75", "worst",
               "tie %", "lose %", "median", "p75", "worst"))
    print(head)
    print("-" * len(head))
    for r in records:
        print("%-26s %6s | %6s %7s%% %7s%% %7s%% | %6s | %6s %7s%% %7s%% %7s%%" % (
            r["group"], r["runs"],
            r["win_pct"], r["win_median_gap"], r["win_p75_gap"], r["win_max_gap"],
            r["tie_pct"],
            r["lose_pct"], r["lose_median_gap"], r["lose_p75_gap"], r["lose_max_gap"]))


def write_csv(records):
    path = os.path.join(OUT_DIR, "outcome_margins.csv")
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0].keys()))
        writer.writeheader()
        writer.writerows(records)
    return path


def write_latex(records):
    path = os.path.join(OUT_DIR, "outcome_margins.tex")
    lines = [
        "% Generated by budget_study/outcome_margins.py - do not edit by hand.",
        "% Requires: \\usepackage{booktabs}",
        "\\begin{table}[t]",
        "\\centering",
        "\\caption{How often each planner wins, and by how much when it does. A run counts as a",
        "win only if the two makespans differ by at least 1\\% \\emph{and} by at least 10 seconds;",
        "failing either threshold makes the run a tie. Margins are the absolute model gap among",
        "that outcome's own",
        "runs, so the win and loss columns are conditional distributions, not shares of the whole.}",
        "\\label{tab:outcome_margins}",
        "\\small",
        "\\begin{tabular}{@{}lrrrrrrrr@{}}",
        "\\toprule",
        "& & \\multicolumn{3}{c}{\\textbf{Sampler wins}} & & "
        "\\multicolumn{3}{c}{\\textbf{Tree planner wins}} \\\\",
        "\\cmidrule(lr){3-5}\\cmidrule(lr){7-9}",
        "\\textbf{Budget} & $n$ & share & median & worst & \\textbf{Tie} & share & median & worst \\\\",
        "\\midrule",
    ]
    for r in records:
        lines.append("$%s\\times$ & %s & %s\\%% & %s\\%% & %s\\%% & %s\\%% & %s\\%% & %s\\%% & %s\\%% \\\\"
                     % (r["group"].replace("x", ""), r["runs"],
                        r["win_pct"], r["win_median_gap"], r["win_max_gap"],
                        r["tie_pct"],
                        r["lose_pct"], r["lose_median_gap"], r["lose_max_gap"]))
    lines += ["\\bottomrule", "\\end{tabular}", "\\end{table}", ""]
    with open(path, "w") as f:
        f.write("\n".join(lines))
    return path


def plot_bands(rows, budgets):
    """Frequency and magnitude together: a diverging bar split by how large the margin was."""
    fig, ax = plt.subplots(figsize=(10, 6))

    labels = {
        3: "Sampler better by >25%", 2: "Sampler better 10-25%", 1: "Sampler better 1-10%",
        0: "Tie",
        -1: "Tree better 1-10%", -2: "Tree better 10-25%", -3: "Tree better by >25%",
    }
    colors = {3: SAMPLER_SHADES[0], 2: SAMPLER_SHADES[1], 1: SAMPLER_SHADES[2],
              0: TIE_SHADE,
              -1: TREE_SHADES[0], -2: TREE_SHADES[1], -3: TREE_SHADES[2]}

    positions = range(len(budgets))
    # Ties straddle zero so the two arms diverge from the middle of the tie block
    shares = {}
    for b in budgets:
        chunk = study.subset(rows, budget=b)
        shares[b] = {band: 100.0 * sum(1 for r in chunk if band_of(r) == band) / len(chunk)
                     for band in labels}

    for band in (1, 2, 3):
        left = [shares[b][0] / 2.0 + sum(shares[b][k] for k in range(1, band)) for b in budgets]
        ax.barh(positions, [shares[b][band] for b in budgets], left=left, height=0.62,
                color=colors[band], label=labels[band], edgecolor=SURFACE, linewidth=1.1)
    ax.barh(positions, [shares[b][0] for b in budgets],
            left=[-shares[b][0] / 2.0 for b in budgets], height=0.62,
            color=colors[0], label=labels[0], edgecolor=SURFACE, linewidth=1.1)
    for band in (-1, -2, -3):
        width = [-shares[b][band] for b in budgets]
        left = [-shares[b][0] / 2.0 - sum(shares[b][-k] for k in range(1, -band)) for b in budgets]
        ax.barh(positions, width, left=left, height=0.62,
                color=colors[band], label=labels[band], edgecolor=SURFACE, linewidth=1.1)

    ax.axvline(0.0, color=INK_MUTED, linewidth=0.8)
    ax.set_yticks(list(positions))
    ax.set_yticklabels(["$%g\\times$" % b for b in budgets])
    ax.invert_yaxis()
    ax.set_xlabel("Share of runs [%]")
    ax.set_ylabel("Sampler budget, $b$ [-]")
    ax.xaxis.set_major_formatter(lambda v, _: "%g" % abs(v))
    ax.grid(True, axis="x", alpha=0.4)
    handles, names = ax.get_legend_handles_labels()
    order = [names.index(labels[k]) for k in (3, 2, 1, 0, -1, -2, -3) if labels[k] in names]
    ax.legend([handles[i] for i in order], [names[i] for i in order],
              loc="upper center", bbox_to_anchor=(0.5, -0.13), ncol=4, columnspacing=1.1)

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "outcome_bands.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


def main():
    rows = study.load()
    budgets = study.budgets_of(rows)
    sweeps = study.sweeps_of(rows)
    os.makedirs(OUT_DIR, exist_ok=True)
    os.makedirs(PLOTS_DIR, exist_ok=True)

    by_budget = [row_for("%gx" % b, study.subset(rows, budget=b)) for b in budgets]
    by_study = [row_for(study.PRETTY.get(s, s), study.subset(rows, sweep=s)) for s in sweeps]

    print_table("Margin by budget (percentages are the gap among that outcome's own runs)",
                by_budget)
    print_table("Margin by study (all budgets pooled)", by_study)

    print("\nMedian margin in seconds, for scale:")
    for r in by_budget:
        print("  %-6s sampler wins by %ss   |   tree wins by %ss"
              % (r["group"], r["win_median_seconds"], r["lose_median_seconds"]))

    print("\nWrote %s" % write_csv(by_budget + by_study))
    print("Wrote %s" % write_latex(by_budget))
    print("Wrote %s" % plot_bands(rows, budgets))


if __name__ == "__main__":
    main()
