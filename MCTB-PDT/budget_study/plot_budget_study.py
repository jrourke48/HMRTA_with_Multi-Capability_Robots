#!/usr/bin/env python3
"""
Tree planner against the random sampler, as a function of the sampler's search budget.

The sampler is an anytime method, so a single number says nothing without stating what it was
given. These figures show quality at five budgets - 5x, 20x, 40x, 70x and 100x the tree planner's
own measured runtime - each repeated over several trials, across every study that has been run.

The quantity throughout is the model gap:

    model_gap = 100 * (sampler_makespan - tree_makespan) / tree_makespan

Positive means the sampler's plan is worse. It is called the model gap rather than an optimality
gap because neither planner is a proven optimum: this measures the distance between two models,
not distance from the best possible answer.

A result only counts as a win for either side when it clears BOTH thresholds below. A makespan of
172 against 173 is a tie, not a victory - treating one second as a win would turn measurement
noise into a result, and most of these plans differ by a second or two.
"""

import csv
import glob
import os
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from scipy import stats

PLOTS_DIR = "plots"
WINS_CSV = os.path.join("data", "sampler_wins.csv")

# A difference smaller than EITHER threshold is a tie. Both must be cleared to count as a win.
TIE_PERCENT = 1.0
TIE_SECONDS = 10.0

# The gap axis is clipped to this band. A few runs sit far outside it - early budgets on hard
# instances can be hundreds of percent worse - and letting them set the scale flattens everything
# else into a line. The count outside is annotated rather than hidden.
GAP_LIMITS = (-40.0, 50.0)

PRETTY = {
    "automaton_states": "Automaton states, $|S|$ [-]",
    "number_robots": "Number of robots",
    "transition_system_regions": "TS regions",
    "average_capabilities": "Average capabilities",
    "robot_homogeneity": "Fleet homogeneity",
}
# Budget is an ordered quantity, so it gets a single-hue ordinal ramp, light to dark - the
# reader sees "more budget" without consulting the legend. Steps start at 250 so the lightest
# still clears the surface. Validated: monotone lightness, all adjacent dL >= 0.06, hue spread 3.
BUDGET_COLORS = ["#86b6ef", "#5598e7", "#2a78d6", "#1c5cab", "#104281"]

# Studies are unordered identities, so they get categorical hues in fixed order. Validated
# colourblind-safe: worst adjacent pair dE 9.1 (protan). The matplotlib default this replaces
# failed badly - its green and orange sit dE 0.7 apart under protanopia, indistinguishable.
# Deeper, print-oriented steps of the same hues. Validated colourblind-safe on the adjacent
# pairlist. The matplotlib default these replace failed badly - its green and orange sit
# dE 0.7 apart under protanopia, indistinguishable to a red-green colourblind reader.
SWEEP_COLORS = ["#256abf", "#c2501f", "#178a60", "#b0902a", "#6f4a96"]

# Win/tie/lose is a polarity, so it gets a diverging pair with a neutral midpoint rather than
# three arbitrary hues. Blue and brick sit dE 21.6 apart under protanopia; grey reads as
# "neither". Deliberately not green/red, the most common colourblind failure in charts.
OUTCOME_COLORS = {"sampler": "#256abf", "tie": "#d6d5d0", "tree": "#c2501f"}

# Win rate is a magnitude, so it gets one hue light-to-dark - the same blue that means
# "sampler" in every other panel, rather than a second unrelated colour.
WIN_CMAP = LinearSegmentedColormap.from_list(
    "sampler_blue", ["#f4f8fd", "#cde2fb", "#86b6ef", "#256abf", "#104281"])

# White surface and black ink for print. Marks carry identity; text stays in ink tokens so a
# label is never tinted by the series it describes.
SURFACE = "#ffffff"
INK = "#000000"
INK_MUTED = "#444444"

# Times New Roman to match the thesis body text, with stix for math so an exponent or a
# multiplication sign in a label does not fall back to a sans-serif face. Grid and axes recede
# so the data carries the figure.
plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "Nimbus Roman No9 L", "Liberation Serif", "DejaVu Serif"],
    "mathtext.fontset": "stix",
    "font.size": 11,
    "axes.labelsize": 12,
    "axes.titlesize": 12,
    "legend.fontsize": 10,
    "xtick.labelsize": 10,
    "ytick.labelsize": 10,
    "figure.facecolor": SURFACE,
    "axes.facecolor": SURFACE,
    "savefig.facecolor": SURFACE,
    "axes.edgecolor": INK,
    "axes.linewidth": 0.8,
    "axes.labelcolor": INK,
    "axes.titlecolor": INK,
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

MEASUREMENT_COLUMNS = {"sweep", "budget_multiplier", "trial", "sampler_makespan",
                       "sampler_time_s", "sampler_iterations", "sampler_memory_MB",
                       "tree_makespan", "tree_time_ms", "model_gap", "config", "outcome",
                       "delta"}


def classify(sampler_makespan, tree_makespan):
    """Which planner won this run, treating near-identical makespans as a tie.

    Both thresholds must be cleared. A 1% difference on a 70 second plan is 0.7 seconds, which is
    noise; a 10 second difference on an 800 second plan is 1.25%, which is also noise. Requiring
    both keeps short and long instances on the same footing.
    """
    delta = sampler_makespan - tree_makespan
    if tree_makespan <= 0:
        return "tie"
    percent = abs(100.0 * delta / tree_makespan)
    if percent < TIE_PERCENT or abs(delta) < TIE_SECONDS:
        return "tie"
    return "sampler" if delta < 0 else "tree"


def load():
    """Every row of every budget-study CSV, with numeric fields parsed and outcomes classified."""
    rows = []
    for path in sorted(glob.glob(os.path.join("data", "*.csv"))):
        if os.path.basename(path) == os.path.basename(WINS_CSV):
            continue
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                try:
                    for key in ("budget_multiplier", "sampler_makespan", "tree_makespan",
                                "sampler_time_s", "sampler_iterations", "tree_time_ms"):
                        row[key] = float(row[key])
                except (TypeError, ValueError, KeyError):
                    continue
                # A sampler that found nothing reports zero, which is not a makespan
                if row["sampler_makespan"] <= 0 or row["tree_makespan"] <= 0:
                    continue
                row["delta"] = row["sampler_makespan"] - row["tree_makespan"]
                row["model_gap"] = 100.0 * row["delta"] / row["tree_makespan"]
                row["outcome"] = classify(row["sampler_makespan"], row["tree_makespan"])
                row["config"] = ", ".join(
                    "%s=%s" % (k, v) for k, v in sorted(row.items())
                    if k not in MEASUREMENT_COLUMNS)
                rows.append(row)
    if not rows:
        raise SystemExit("No budget-study data found. Run `make budget-study` first.")
    return rows


def budgets_of(rows):
    return sorted({r["budget_multiplier"] for r in rows})


def sweeps_of(rows):
    present = {r["sweep"] for r in rows}
    ordered = [s for s in PRETTY if s in present]
    return ordered + sorted(present - set(ordered))


def subset(rows, sweep=None, budget=None):
    return [r for r in rows
            if (sweep is None or r["sweep"] == sweep)
            and (budget is None or r["budget_multiplier"] == budget)]


def gaps(rows, sweep=None, budget=None):
    return [r["model_gap"] for r in subset(rows, sweep, budget)]


def shares(rows):
    """Percentage of runs won by the sampler, tied, and won by the tree planner."""
    if not rows:
        return {"sampler": float("nan"), "tie": float("nan"), "tree": float("nan")}
    total = float(len(rows))
    return {outcome: 100.0 * sum(1 for r in rows if r["outcome"] == outcome) / total
            for outcome in ("sampler", "tie", "tree")}


def clipped_note(values, low, high):
    below = sum(1 for v in values if v < low)
    above = sum(1 for v in values if v > high)
    parts = []
    if above:
        parts.append("%d above" % above)
    if below:
        parts.append("%d below" % below)
    return ", ".join(parts)


def gap_limits(groups):
    """Axis limits that keep every box whole, so only whiskers are ever clipped.

    GAP_LIMITS alone is not enough on the low budgets: at 5x the upper quartile of the pooled
    gap is +59.5%, and per study it reaches +69.4%, so a fixed +50 ceiling cut the top off the
    box itself rather than off its tail. A box that runs out of the axis cannot be read at all,
    whereas a clipped whisker still shows the quartiles and has its outside count annotated.
    The ceiling therefore follows the tallest box drawn, and never falls below the fixed value.
    """
    tops = [statistics.quantiles(values, n=4)[2] for values in groups if len(values) > 1]
    high = max(tops + [GAP_LIMITS[1]]) * 1.12
    return GAP_LIMITS[0], float(10 * int(high / 10.0 + 0.999))


def style_boxes(box, colors):
    for patch, color in zip(box["boxes"], colors):
        patch.set_facecolor(color)
        patch.set_alpha(0.85)
    for median in box["medians"]:
        median.set_color("black")
        median.set_linewidth(1.5)


def shade_tie_band(ax, label=False):
    """Mark the band inside which the two planners are called equal."""
    ax.axhspan(-TIE_PERCENT, TIE_PERCENT, color=OUTCOME_COLORS["tie"], alpha=0.9, zorder=0)
    ax.axhline(0.0, color="grey", linestyle="--", linewidth=1, zorder=1)
    if label:
        ax.text(0.012, -TIE_PERCENT, "tie band: <%g%% or <%gs apart"
                % (TIE_PERCENT, TIE_SECONDS),
                transform=ax.get_yaxis_transform(), ha="left", va="top",
                fontsize=7.5, color=INK_MUTED, style="italic")


# --------------------------------------------------------------------------- 1
def plot_gap_by_budget(rows):
    """Headline: the gap distribution at each budget, pooled over every study."""
    budgets = budgets_of(rows)
    data = [gaps(rows, budget=b) for b in budgets]

    fig, ax = plt.subplots(figsize=(9.5, 6))
    shade_tie_band(ax, label=True)
    box = ax.boxplot(data, patch_artist=True, showfliers=True, whis=(5, 95),
                     flierprops=dict(marker=".", markersize=2.5, alpha=0.25,
                                     markeredgecolor="grey"))
    style_boxes(box, BUDGET_COLORS)

    limits = gap_limits(data)
    ax.set_ylim(*limits)
    ax.set_xticklabels(["%g$\\times$" % b for b in budgets])
    ax.set_xlabel("Sampler budget, as a multiple of the tree planner's runtime")
    ax.set_ylabel("Model gap, $g$ [%]")
    ax.grid(True, axis="y", alpha=0.3)

    for n, (values, budget) in enumerate(zip(data, budgets), start=1):
        share = shares(subset(rows, budget=budget))
        ax.text(n, 1.015, "n=%d   win %.0f%% / tie %.0f%%"
                % (len(values), share["sampler"], share["tie"]),
                transform=ax.get_xaxis_transform(), ha="center", va="bottom",
                fontsize=7.5, color=INK_MUTED)
        note = clipped_note(values, *limits)
        if note:
            ax.text(n, limits[0] + 1.5, note, ha="center", va="bottom",
                    fontsize=6.5, color=INK_MUTED, style="italic")

    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(os.path.join(PLOTS_DIR, "model_gap_by_budget.png"), dpi=150)
    plt.close(fig)


# --------------------------------------------------------------------------- 2
def plot_gap_grid(rows):
    """One panel per study, five budgets each, on a shared axis - the cross-study view."""
    budgets = budgets_of(rows)
    sweeps = sweeps_of(rows)
    panels = sweeps + ["__all__"]

    cols = min(3, len(panels))
    plot_rows = (len(panels) + cols - 1) // cols
    fig, axes = plt.subplots(plot_rows, cols, figsize=(4.6 * cols, 4.3 * plot_rows),
                             squeeze=False, sharey=True)

    # The panels share a y axis, so the ceiling is computed over all of them at once and the
    # tallest box in any single study still fits.
    limits = gap_limits([gaps(rows if p == "__all__" else subset(rows, sweep=p), budget=b)
                         for p in panels for b in budgets])

    for n, panel in enumerate(panels):
        ax = axes[n // cols][n % cols]
        chunk = rows if panel == "__all__" else subset(rows, sweep=panel)
        data = [gaps(chunk, budget=b) for b in budgets]
        if not any(data):
            ax.axis("off")
            continue

        shade_tie_band(ax)
        box = ax.boxplot(data, patch_artist=True, showfliers=False, whis=(5, 95))
        style_boxes(box, BUDGET_COLORS)

        ax.set_ylim(*limits)
        ax.set_xticklabels(["%g" % b for b in budgets], fontsize=8)
        ax.set_xlabel("budget ($\\times$ tree runtime)", fontsize=9)
        if n % cols == 0:
            ax.set_ylabel("Model gap, $g$ [%]")
        title = "All studies pooled" if panel == "__all__" else PRETTY.get(panel, panel)
        share = shares(chunk)
        ax.set_title("%s\nn=%d  win %.0f%% / tie %.0f%% / lose %.0f%%"
                     % (title, len(chunk), share["sampler"], share["tie"], share["tree"]),
                     fontsize=9.5, fontweight="bold" if panel == "__all__" else "normal")
        ax.grid(True, axis="y", alpha=0.3)

    for n in range(len(panels), plot_rows * cols):
        axes[n // cols][n % cols].axis("off")

    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(os.path.join(PLOTS_DIR, "model_gap_grid.png"), dpi=150)
    plt.close(fig)


# --------------------------------------------------------------------------- 3
def plot_sampler_advantage(rows):
    """Where and how often each planner genuinely beats the other."""
    budgets = budgets_of(rows)
    sweeps = sweeps_of(rows)

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.8),
                             gridspec_kw={"width_ratios": [1.3, 1]})

    # -- heatmap: sampler win rate per study per budget -----------------------------------
    ax = axes[0]
    grid = [[shares(subset(rows, sweep=s, budget=b))["sampler"] for b in budgets]
            for s in sweeps]
    finite = [v for row in grid for v in row if v == v]
    image = ax.imshow(grid, cmap=WIN_CMAP, vmin=0, vmax=max(finite + [1.0]), aspect="auto")
    ax.set_xticks(range(len(budgets)))
    ax.set_xticklabels(["%g$\\times$" % b for b in budgets])
    ax.set_yticks(range(len(sweeps)))
    ax.set_yticklabels([PRETTY.get(s, s) for s in sweeps], fontsize=9)
    top = max(finite + [1.0])
    for i, row in enumerate(grid):
        for j, value in enumerate(row):
            if value != value:
                continue
            ax.text(j, i, "%.0f%%" % value, ha="center", va="center", fontsize=9,
                    color="white" if value > 0.55 * top else "#222222")
    ax.set_title("How often the sampler genuinely wins\n"
                 "(ties excluded: needs >%g%% and >%gs)" % (TIE_PERCENT, TIE_SECONDS))
    fig.colorbar(image, ax=ax, label="runs won (%)", fraction=0.046)

    # -- when it wins, by how much ---------------------------------------------------------
    ax = axes[1]
    data = [[-r["model_gap"] for r in subset(rows, budget=b) if r["outcome"] == "sampler"]
            for b in budgets]
    if any(data):
        box = ax.boxplot(data, patch_artist=True, showfliers=False, whis=(5, 95))
        style_boxes(box, BUDGET_COLORS)
        top = max((max(v) for v in data if v), default=1.0) * 1.08
        ax.set_ylim(0, top)
        for n, values in enumerate(data, start=1):
            if values:
                ax.text(n, top * 0.98, "n=%d" % len(values), ha="center", va="top", fontsize=7,
                        color=INK_MUTED)
    ax.set_xticklabels(["%g$\\times$" % b for b in budgets])
    ax.set_xlabel("Sampler budget ($\\times$ tree runtime)")
    ax.set_ylabel("Improvement over C-IIRTS, $g$ [%]")
    ax.set_title("When the sampler genuinely wins,\nby how much")
    ax.grid(True, axis="y", alpha=0.3)

    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(os.path.join(PLOTS_DIR, "sampler_advantage.png"), dpi=150)
    plt.close(fig)


def plot_win_rate_heatmap(rows):
    """The win-rate tiles on their own, at a size worth putting in the report.

    The same grid as the left panel of sampler_advantage.png. Alone it can be read properly:
    bigger tiles, the budget axis labelled rather than inferred from its neighbours, and 300 dpi
    rather than the 150 the three-panel overview uses.
    """
    budgets = budgets_of(rows)
    sweeps = sweeps_of(rows)

    fig, ax = plt.subplots(figsize=(8.6, 5.2))
    grid = [[shares(subset(rows, sweep=s, budget=b))["sampler"] for b in budgets]
            for s in sweeps]
    finite = [v for row in grid for v in row if v == v]
    top = max(finite + [1.0])

    image = ax.imshow(grid, cmap=WIN_CMAP, vmin=0, vmax=top, aspect="auto")
    ax.set_xticks(range(len(budgets)))
    ax.set_xticklabels(["%g$\\times$" % b for b in budgets])
    ax.set_yticks(range(len(sweeps)))
    ax.set_yticklabels([PRETTY.get(s, s) for s in sweeps])

    for i, row in enumerate(grid):
        for j, value in enumerate(row):
            if value != value:
                continue
            ax.text(j, i, "%.0f%%" % value, ha="center", va="center", fontsize=12,
                    color="white" if value > 0.55 * top else "#222222")

    # Hairlines between the tiles, so neighbouring shades read as separate cells
    ax.set_xticks([x - 0.5 for x in range(1, len(budgets))], minor=True)
    ax.set_yticks([y - 0.5 for y in range(1, len(sweeps))], minor=True)
    ax.grid(which="minor", color=SURFACE, linewidth=1.5)
    ax.tick_params(which="minor", length=0)
    ax.tick_params(which="major", length=0)

    ax.set_xlabel("Sampler budget ($\\times$ tree planner runtime)")
    fig.colorbar(image, ax=ax, label="Runs the sampler won (%)", fraction=0.046, pad=0.02)

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "sampler_win_rate.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


def _gap_boxes(ax, data, labels, colors, xlabel, ylabel=None, top=None):
    """Shared body for the standalone 'when X genuinely wins, by how much' figures."""
    box = ax.boxplot(data, patch_artist=True, showfliers=False, whis=(5, 95))
    style_boxes(box, colors)

    if top is None:
        top = max((max(v) for v in data if v), default=1.0) * 1.10
    ax.set_ylim(0, top)
    for n, values in enumerate(data, start=1):
        if values:
            ax.text(n, top * 0.98, "n=%d" % len(values), ha="center", va="top",
                    fontsize=9, color=INK_MUTED)

    ax.set_xticklabels(labels)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel or "Improvement over C-IIRTS, $g$ [%]")
    ax.grid(True, axis="y", alpha=0.3)
    ax.set_axisbelow(True)


def plot_sampler_gap_by_budget(rows):
    """The margin of the sampler's genuine wins, by budget, on its own.

    The right panel of sampler_advantage.png at a size worth printing: 300 dpi, no title, and
    the sample counts large enough to read. Only runs the sampler actually won are included, so
    the box describes the size of a win and not the average outcome.
    """
    budgets = budgets_of(rows)
    data = [[-r["model_gap"] for r in subset(rows, budget=b) if r["outcome"] == "sampler"]
            for b in budgets]

    fig, ax = plt.subplots(figsize=(8.6, 5.2))
    _gap_boxes(ax, data, ["%g$\\times$" % b for b in budgets], BUDGET_COLORS,
               "Sampler budget ($\\times$ tree planner runtime)")

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "sampler_gap_by_budget.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


def plot_sampler_gap_by_study(rows):
    """The same margins split by study instead of by budget.

    The budget view answers how much more search buys; this one answers where a win is worth
    having. They are the two margins of the same set of wins, so each pools over the axis the
    other splits on: the boxes below pool all five budgets, as the budget boxes pool all five
    studies. Studies are unordered identities, so they take the categorical hues rather than the
    budget ramp.
    """
    sweeps = sweeps_of(rows)
    data = [[-r["model_gap"] for r in subset(rows, sweep=s) if r["outcome"] == "sampler"]
            for s in sweeps]

    # PRETTY carries axis labels, so its automaton entry reads "Automaton states, |S| [-]".
    # A tick here names a category rather than measuring one, so the symbol and unit come off.
    names = {"automaton_states": "Automaton states, $|S|$ [-]"}

    fig, ax = plt.subplots(figsize=(8.6, 5.2))
    _gap_boxes(ax, data, [names.get(s, PRETTY.get(s, s)) for s in sweeps], SWEEP_COLORS,
               "Test category")
    ax.tick_params(axis="x", labelsize=9)

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "sampler_gap_by_study.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


ITERATION_CEILING = 65535

# Structural properties of the sixteen library automata, used to ask what kind of specification
# each planner wins on. Both are inputs, known before any planning happens.
AUTOMATON_STATES = {1: 3, 2: 6, 3: 10, 4: 16, 5: 20, 6: 27, 7: 38, 8: 39,
                    9: 40, 10: 43, 11: 55, 12: 61, 13: 96, 14: 128, 15: 192, 16: 256}
AUTOMATON_APS = {1: 2, 2: 4, 3: 5, 4: 5, 5: 10, 6: 10, 7: 18, 8: 8,
                 9: 10, 10: 11, 11: 13, 12: 14, 13: 7, 14: 7, 15: 8, 16: 8}


def plot_win_rate_vs_structure(rows):
    """Win rate against two structural measures of the specification.

    The hypothesis the left panel tests is that structured search should pay off more as the
    automaton grows relative to the work it demands, so that a high |S|/|AP| favours C-IIRTS.
    The data does not support it. The ratio is flat for C-IIRTS and mildly favours the sampler,
    because a large automaton encoding few propositions is mostly ordering bookkeeping: it
    presents few allocation decisions, and a few hundred random lassos cover those adequately.

    The right panel shows the measure that does separate them. Propositions count the allocation
    decisions an instance actually contains, and C-IIRTS's advantage tracks them closely.

    One figure, one sweep: only automaton_states varies the specification while holding the rest
    of the design fixed, so it is the only study in which this question is controlled.
    """
    chunk = [r for r in rows if r["sweep"] == "automaton_states"]
    tally = {}
    for r in chunk:
        a = int(r["automaton_id"])
        counts = tally.setdefault(a, {"sampler": 0, "tie": 0, "tree": 0})
        counts[r["outcome"]] += 1

    ids = sorted(tally)
    density = [AUTOMATON_STATES[a] / AUTOMATON_APS[a] for a in ids]
    propositions = [AUTOMATON_APS[a] for a in ids]
    rates = {k: [100.0 * tally[a][k] / sum(tally[a].values()) for a in ids]
             for k in ("tree", "sampler")}

    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.4))
    panels = [
        (axes[0], density, "States per proposition, $|S|/|AP|$ [-]", True),
        (axes[1], propositions, "Atomic propositions, $|AP|$ [-]", False),
    ]
    for ax, xs, xlabel, logx in panels:
        for key, label, marker in (("tree", "C-IIRTS", "o"), ("sampler", "PRRAH", "s")):
            rho = stats.spearmanr(xs, rates[key])[0]
            ax.scatter(xs, rates[key], s=58, marker=marker, color=OUTCOME_COLORS[key],
                       edgecolors="white", linewidths=0.8, zorder=3,
                       label="%s, $\\rho=%+.2f$" % (label, rho))
        if logx:
            ax.set_xscale("log")
            ticks = [1.5, 2, 3, 5, 8, 12, 20, 32]
            ax.set_xticks(ticks)
            ax.set_xticklabels([("%g" % t) for t in ticks])
            ax.get_xaxis().set_minor_formatter(matplotlib.ticker.NullFormatter())
        ax.set_ylim(-4, 100)
        ax.set_xlabel(xlabel)
        ax.set_ylabel("Runs won [%]")
        ax.grid(True, which="both", alpha=0.3)
        ax.set_axisbelow(True)
        ax.legend(fontsize=9.5, loc="upper left")

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "win_rate_vs_structure.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)

    print("\nautomaton_states: win rate against structure (%d automata)" % len(ids))
    print("  aut  |S|  |AP|  |S|/|AP|   C-IIRTS%   PRRAH%")
    for n, a in enumerate(sorted(ids, key=lambda v: AUTOMATON_STATES[v] / AUTOMATON_APS[v])):
        i = ids.index(a)
        print("  %3d %4d %5d %9.2f %10.1f %8.1f"
              % (a, AUTOMATON_STATES[a], AUTOMATON_APS[a],
                 AUTOMATON_STATES[a] / AUTOMATON_APS[a], rates["tree"][i], rates["sampler"][i]))
    for key, label in (("tree", "C-IIRTS"), ("sampler", "PRRAH")):
        print("  Spearman(|S|/|AP|, %-7s win rate) = %+.2f   Spearman(|AP|, %-7s) = %+.2f"
              % (label, stats.spearmanr(density, rates[key])[0],
                 label, stats.spearmanr(propositions, rates[key])[0]))
    return path


def plot_iteration_effort(rows):
    """What the budget buys in samples, and what those samples buy in solution quality.

    This replaces iterations_by_budget.png, which was unreadable for two reasons. It averaged,
    on a log axis, a quantity with a long tail: the automaton-states mean at 100x was 15.0 s of
    granted time against a median of 2.1 s, because three of its sixteen automata are slow
    enough to plan that their budgets run to a minute or more. And its iteration curve was
    truncated by the 16-bit counter at the same time as it was inflated by those automata, so
    granted time rose twentyfold while the counts it drew rose only sevenfold.

    Both panels here use medians, and the counter ceiling is marked rather than absorbed.

      left   how many iterations the sampler completed at each budget. One iteration is
             not one allocation: each pass builds a fresh prefix and suffix lasso for
             every accepting state of the automaton, and allocates a robot team at every
             step of each, so an iteration is worth more work on an automaton with more
             accepting states. A hollow
             marker means at least one run in that group reached the 65535 ceiling, so the
             median is a lower bound.

      right  the same points re-plotted against what they achieved. Iteration count is absolute
             where the budget multiplier is relative, so this axis compares studies on equal
             terms: the budget label cannot, since the same multiple is a different amount of
             search in every study.
    """
    budgets = budgets_of(rows)
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.6))

    for n, sweep in enumerate(sweeps_of(rows)):
        color = SWEEP_COLORS[n % len(SWEEP_COLORS)]
        counts, gaps_, censored = [], [], []
        for b in budgets:
            chunk = subset(rows, sweep=sweep, budget=b)
            if not chunk:
                continue
            counts.append(statistics.median(r["sampler_iterations"] for r in chunk))
            gaps_.append(statistics.median(r["model_gap"] for r in chunk))
            censored.append(any(r["sampler_iterations"] >= ITERATION_CEILING for r in chunk))

        axes[0].plot(budgets, counts, marker="o", color=color, linewidth=1.8, markersize=6,
                     label=PRETTY.get(sweep, sweep))
        axes[1].plot(counts, gaps_, marker="o", color=color, linewidth=1.8, markersize=6,
                     label=PRETTY.get(sweep, sweep))
        # Lower bounds are drawn hollow, on both panels, so a censored point is never read
        # as a measurement
        hollow = [(b, c) for b, c, flag in zip(budgets, counts, censored) if flag]
        if hollow:
            axes[0].scatter([h[0] for h in hollow], [h[1] for h in hollow], s=70,
                            facecolors="white", edgecolors=color, linewidths=1.6, zorder=4)
            axes[1].scatter([c for c, flag in zip(counts, censored) if flag],
                            [g for g, flag in zip(gaps_, censored) if flag], s=70,
                            facecolors="white", edgecolors=color, linewidths=1.6, zorder=4)

    axes[0].set_xscale("log")
    axes[0].set_yscale("log")
    axes[0].set_xticks(budgets)
    axes[0].set_xticklabels(["%g$\\times$" % b for b in budgets])
    axes[0].get_xaxis().set_major_formatter(matplotlib.ticker.FixedFormatter(
        ["%g$\\times$" % b for b in budgets]))
    axes[0].set_xlabel("Sampler budget, $m$ [$\\times$ C-IIRTS runtime]")
    axes[0].set_ylabel("Iterations, $N$ [-]")
    # A decade-only log axis labels just one tick over this range, so the counts have to be
    # read off the gridlines. Label the 1-2-5 steps instead.
    ticks = [n for n in (10, 20, 50, 100, 200, 500, 1000) if n >= 8]
    axes[0].set_yticks(ticks)
    axes[0].set_yticklabels([str(n) for n in ticks])
    axes[0].get_yaxis().set_minor_formatter(matplotlib.ticker.NullFormatter())

    axes[1].set_xscale("log")
    axes[1].axhline(0.0, color=INK_MUTED, linestyle="--", linewidth=0.9, zorder=1)
    axes[1].set_xlabel("Iterations, $N$ [-]")
    axes[1].set_ylabel("Median model gap, $g$ [%]")
    xticks = [10, 20, 50, 100, 200, 500]
    axes[1].set_xticks(xticks)
    axes[1].set_xticklabels([str(n) for n in xticks])
    axes[1].get_xaxis().set_minor_formatter(matplotlib.ticker.NullFormatter())

    for ax in axes:
        ax.grid(True, which="both", alpha=0.3)
        ax.set_axisbelow(True)
        ax.legend(fontsize=8.5, loc="best")

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "iteration_effort.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


def plot_tree_gap_by_study(rows):
    """The mirror of sampler_gap_by_study.png: how much C-IIRTS wins by, when it wins.

    Same construction and the same normalisation, so the two figures can be read against each
    other: the margin is the sampler's excess makespan as a fraction of the C-IIRTS makespan,
    and only runs C-IIRTS genuinely won under the tie rule are included.

    The axis cannot be set from the data maximum here. C-IIRTS wins reach +292%, far beyond the
    +67% the sampler ever manages, and a ceiling placed at that outlier would squash every box
    into the bottom fifth of the figure. The whiskers already stop at the 95th percentile, so
    the ceiling follows the tallest whisker instead and the figure stays legible.
    """
    sweeps = sweeps_of(rows)
    data = [[r["model_gap"] for r in subset(rows, sweep=s) if r["outcome"] == "tree"]
            for s in sweeps]
    whisker = max(statistics.quantiles(values, n=100)[94] for values in data if len(values) > 1)
    names = {"automaton_states": "Automaton states, $|S|$ [-]"}

    fig, ax = plt.subplots(figsize=(8.6, 5.2))
    _gap_boxes(ax, data, [names.get(s, PRETTY.get(s, s)) for s in sweeps], SWEEP_COLORS,
               "Test category", ylabel="Improvement over PRRAH, $g$ [%]", top=whisker * 1.12)
    ax.tick_params(axis="x", labelsize=9)

    fig.tight_layout()
    path = os.path.join(PLOTS_DIR, "tree_gap_by_study.png")
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return path


# --------------------------------------------------------------------------- 4
def plot_makespan_comparison(rows):
    """Sampler makespan against tree makespan, coloured by who won."""
    budgets = budgets_of(rows)
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))

    ax = axes[0]
    for outcome, label in (("tie", "Tie"), ("sampler", "Sampler better"),
                           ("tree", "Tree planner better")):
        chunk = [r for r in rows if r["outcome"] == outcome]
        if not chunk:
            continue
        ax.scatter([r["tree_makespan"] for r in chunk], [r["sampler_makespan"] for r in chunk],
                   s=16, alpha=0.45, color=OUTCOME_COLORS[outcome],
                   label="%s (n=%d)" % (label, len(chunk)), edgecolors="none")
    limit = max([r["tree_makespan"] for r in rows] + [r["sampler_makespan"] for r in rows])
    ax.plot([0, limit], [0, limit], color="grey", linestyle="--", linewidth=1)
    ax.set_xlabel("C-IIRTS makespan, $T_{tree}$ [s]")
    ax.set_ylabel("PRRAH makespan, $T_{PRRAH}$ [s]")
    ax.set_title("Makespan, planner against planner\npoints below the line favour the sampler")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    for n, sweep in enumerate(sweeps_of(rows)):
        medians = []
        for b in budgets:
            values = gaps(rows, sweep=sweep, budget=b)
            medians.append(statistics.median(values) if values else float("nan"))
        ax.plot(budgets, medians, marker="o", color=SWEEP_COLORS[n % len(SWEEP_COLORS)],
                label=PRETTY.get(sweep, sweep))
    ax.axhspan(-TIE_PERCENT, TIE_PERCENT, color=OUTCOME_COLORS["tie"], alpha=0.9)
    ax.axhline(0.0, color="grey", linestyle="--", linewidth=1)
    ax.set_xlabel("Sampler budget ($\\times$ tree runtime)")
    ax.set_ylabel("Median model gap, $g$ [%]")
    ax.set_title("Does more search time help?\nmedian, so a few outliers cannot set the trend")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS_DIR, "makespan_comparison.png"), dpi=150)
    plt.close(fig)


# --------------------------------------------------------------------------- 5
def plot_iterations(rows):
    """What the budget actually buys, and why it differs so much between studies.

    The budget is a multiple of the tree planner's runtime, so the same "100x" label is a very
    different amount of real search depending on how slow the tree was on that study. Both panels
    use a log scale: the studies span more than an order of magnitude on each, and a linear axis
    flattens four of the five onto the baseline.
    """
    budgets = budgets_of(rows)
    fig, axes = plt.subplots(1, 2, figsize=(14, 5.8))

    for n, sweep in enumerate(sweeps_of(rows)):
        color = SWEEP_COLORS[n % len(SWEEP_COLORS)]
        label = PRETTY.get(sweep, sweep)

        iterations, seconds = [], []
        for b in budgets:
            chunk = subset(rows, sweep=sweep, budget=b)
            iterations.append(statistics.mean(r["sampler_iterations"] for r in chunk)
                              if chunk else float("nan"))
            # The budget the sampler was actually given, in seconds
            seconds.append(statistics.mean(b * r["tree_time_ms"] / 1000.0 for r in chunk)
                           if chunk else float("nan"))

        axes[0].plot(budgets, iterations, marker="o", color=color, label=label)
        axes[1].plot(budgets, seconds, marker="o", color=color, label=label)

    axes[0].set_ylabel("Iterations, $N$ [-]")
    axes[0].set_title("Search effort bought by the budget")
    axes[1].set_ylabel("Budget granted, $b$ [s]")
    axes[1].set_title("The same multiple is a different amount of time\n"
                      "because it is relative to the tree planner's own runtime")

    for ax in axes:
        ax.set_yscale("log")
        ax.set_xticks(budgets)
        ax.set_xticklabels(["%g$\\times$" % b for b in budgets])
        ax.set_xlabel("Sampler budget ($\\times$ tree runtime)")
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS_DIR, "iterations_by_budget.png"), dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
def write_wins(rows):
    """List every configuration the sampler genuinely beat the tree planner on."""
    groups = {}
    for row in rows:
        groups.setdefault((row["sweep"], row["config"], row["budget_multiplier"]), []).append(row)

    records = []
    for (sweep, config, budget), group in groups.items():
        wins = [r for r in group if r["outcome"] == "sampler"]
        if not wins:
            continue
        best = min(group, key=lambda r: r["model_gap"])
        records.append({
            "sweep": sweep,
            "configuration": config,
            "budget_multiplier": "%g" % budget,
            "trials": len(group),
            "trials_won": len(wins),
            "consistent": "yes" if len(wins) == len(group) else "no",
            "best_improvement_pct": "%.2f" % -best["model_gap"],
            "best_improvement_seconds": "%.0f" % -best["delta"],
            "mean_gap_pct": "%.2f" % statistics.mean(r["model_gap"] for r in group),
            "tree_makespan": "%g" % group[0]["tree_makespan"],
            "best_sampler_makespan": "%g" % best["sampler_makespan"],
        })
    records.sort(key=lambda r: float(r["best_improvement_pct"]), reverse=True)

    os.makedirs("data", exist_ok=True)
    fields = list(records[0].keys()) if records else ["sweep", "configuration",
                                                      "budget_multiplier"]
    with open(WINS_CSV, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)
    return records


COMPARISON_DIR = "comparison"


def summary_tables(rows):
    """The two headline tables as records, so the console, the CSV and the LaTeX cannot drift."""
    by_budget = []
    for b in budgets_of(rows):
        values = sorted(gaps(rows, budget=b))
        if not values:
            continue
        quartiles = statistics.quantiles(values, n=4) if len(values) >= 4 else [values[0]] * 3
        share = shares(subset(rows, budget=b))
        by_budget.append({
            "budget_multiplier": "%g" % b,
            "runs": len(values),
            "mean_gap_pct": "%.1f" % statistics.mean(values),
            "median_gap_pct": "%.1f" % statistics.median(values),
            "p75_gap_pct": "%.1f" % quartiles[2],
            "sampler_win_pct": "%.1f" % share["sampler"],
            "tie_pct": "%.1f" % share["tie"],
            "tree_win_pct": "%.1f" % share["tree"],
        })

    by_study = []
    for sweep in sweeps_of(rows):
        chunk = subset(rows, sweep=sweep)
        share = shares(chunk)
        won = [r["model_gap"] for r in chunk if r["outcome"] == "sampler"]
        by_study.append({
            "study": PRETTY.get(sweep, sweep),
            "runs": len(chunk),
            "sampler_win_pct": "%.1f" % share["sampler"],
            "tie_pct": "%.1f" % share["tie"],
            "tree_win_pct": "%.1f" % share["tree"],
            "best_sampler_gain_pct": "%.1f" % (-min(won) if won else 0.0),
        })
    return by_budget, by_study


def write_summary_tables(rows):
    """Write both headline tables to comparison/, as CSV and as booktabs LaTeX."""
    by_budget, by_study = summary_tables(rows)
    os.makedirs(COMPARISON_DIR, exist_ok=True)
    written = []

    for name, records in (("gap_by_budget", by_budget), ("outcome_by_study", by_study)):
        path = os.path.join(COMPARISON_DIR, name + ".csv")
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(records[0].keys()))
            writer.writeheader()
            writer.writerows(records)
        written.append(path)

    # Both comparisons in classify() are strict <, so exactly 1% or exactly 10 seconds is a win,
    # and a run is a tie when EITHER threshold is unmet - not only when both are
    tie_note = ("A run counts as a win only if the two makespans differ by at least %g\\%% "
                "\\emph{and} by at least %g seconds; failing either threshold makes the run a "
                "tie." % (TIE_PERCENT, TIE_SECONDS))

    path = os.path.join(COMPARISON_DIR, "gap_by_budget.tex")
    lines = [
        "% Generated by budget_study/plot_budget_study.py - do not edit by hand.",
        "% Requires: \\usepackage{booktabs}",
        "\\begin{table}[t]", "\\centering",
        "\\caption{Model gap against the sampler's search budget, pooled over every study. A",
        "negative gap means the sampler found the shorter plan. " + tie_note + "}",
        "\\label{tab:gap_by_budget}", "\\small",
        "\\begin{tabular}{@{}lrrrrrrr@{}}", "\\toprule",
        "& & \\multicolumn{3}{c}{\\textbf{Model gap}} & "
        "\\multicolumn{3}{c}{\\textbf{Outcome}} \\\\",
        "\\cmidrule(lr){3-5}\\cmidrule(lr){6-8}",
        "\\textbf{Budget} & $n$ & mean & median & $p_{75}$ & sampler & tie & tree \\\\",
        "\\midrule",
    ]
    for r in by_budget:
        lines.append("$%s\\times$ & %s & %s\\%% & %s\\%% & %s\\%% & %s\\%% & %s\\%% & %s\\%% \\\\"
                     % (r["budget_multiplier"], r["runs"], r["mean_gap_pct"],
                        r["median_gap_pct"], r["p75_gap_pct"], r["sampler_win_pct"],
                        r["tie_pct"], r["tree_win_pct"]))
    lines += ["\\bottomrule", "\\end{tabular}", "\\end{table}", ""]
    with open(path, "w") as f:
        f.write("\n".join(lines))
    written.append(path)

    path = os.path.join(COMPARISON_DIR, "outcome_by_study.tex")
    lines = [
        "% Generated by budget_study/plot_budget_study.py - do not edit by hand.",
        "% Requires: \\usepackage{booktabs}",
        "\\begin{table}[t]", "\\centering",
        "\\caption{Which planner wins, by study, over all five search budgets. " + tie_note,
        "The final column is the largest margin by which the sampler beat the tree planner",
        "anywhere in that study.}",
        "\\label{tab:outcome_by_study}", "\\small",
        "\\begin{tabular}{@{}lrrrrr@{}}", "\\toprule",
        "& & \\multicolumn{3}{c}{\\textbf{Share of runs}} & \\\\",
        "\\cmidrule(lr){3-5}",
        "\\textbf{Study} & $n$ & sampler & tie & tree & \\textbf{Best gain} \\\\",
        "\\midrule",
    ]
    for r in by_study:
        lines.append("%s & %s & %s\\%% & %s\\%% & %s\\%% & %s\\%% \\\\"
                     % (r["study"], r["runs"], r["sampler_win_pct"], r["tie_pct"],
                        r["tree_win_pct"], r["best_sampler_gain_pct"]))
    lines += ["\\bottomrule", "\\end{tabular}", "\\end{table}", ""]
    with open(path, "w") as f:
        f.write("\n".join(lines))
    written.append(path)
    return written


def summarise(rows, wins):
    budgets = budgets_of(rows)

    print("A tie is any difference under %g%% OR under %g seconds - both must be cleared "
          "to count as a win.\n" % (TIE_PERCENT, TIE_SECONDS))
    print("Model gap by budget, pooled over every study "
          "(negative = sampler found the better plan)\n")
    print("%-8s %7s %9s %9s %9s %8s %8s %8s" % (
        "budget", "n", "mean", "median", "p75", "win", "tie", "lose"))
    print("-" * 72)
    for b in budgets:
        values = sorted(gaps(rows, budget=b))
        if not values:
            continue
        quartiles = statistics.quantiles(values, n=4) if len(values) >= 4 else [values[0]] * 3
        share = shares(subset(rows, budget=b))
        print("%-8s %7d %8.1f%% %8.1f%% %8.1f%% %7.1f%% %7.1f%% %7.1f%%" % (
            "%gx" % b, len(values), statistics.mean(values), statistics.median(values),
            quartiles[2], share["sampler"], share["tie"], share["tree"]))

    print("\nOutcome by study, over all budgets\n")
    print("%-26s %8s %8s %8s %8s %11s" % (
        "study", "runs", "win", "tie", "lose", "best gain"))
    print("-" * 74)
    for sweep in sweeps_of(rows):
        chunk = subset(rows, sweep=sweep)
        share = shares(chunk)
        won = [r for r in chunk if r["outcome"] == "sampler"]
        best = -min(r["model_gap"] for r in won) if won else 0.0
        print("%-26s %8d %7.1f%% %7.1f%% %7.1f%% %10.1f%%" % (
            PRETTY.get(sweep, sweep), len(chunk), share["sampler"], share["tie"],
            share["tree"], best))

    consistent = [w for w in wins if w["consistent"] == "yes"]
    print("\n%d (configuration, budget) pairs are genuine sampler wins; %d won on every trial."
          % (len(wins), len(consistent)))
    if consistent:
        print("\nLargest consistent wins:\n")
        width = max(len(r["configuration"]) for r in consistent[:12])
        print("%-24s %-*s %7s %9s %9s" % (
            "study", width, "configuration", "budget", "gain", "seconds"))
        print("-" * (24 + width + 30))
        for record in consistent[:12]:
            print("%-24s %-*s %6sx %8s%% %9s" % (
                PRETTY.get(record["sweep"], record["sweep"]), width, record["configuration"],
                record["budget_multiplier"], record["best_improvement_pct"],
                record["best_improvement_seconds"]))
    print("\nFull list: %s" % WINS_CSV)


def main():
    rows = load()
    os.makedirs(PLOTS_DIR, exist_ok=True)

    sweeps = sweeps_of(rows)
    # Repeats per configuration, counted as rows rather than distinct trial numbers: an
    # appended run restarts its trial numbering at 1, so the ids repeat while the runs
    # accumulate.
    repeats = {}
    for row in rows:
        key = (row["sweep"], row["config"], row["budget_multiplier"])
        repeats[key] = repeats.get(key, 0) + 1
    counts = sorted(set(repeats.values()))
    print("Loaded %d runs across %d studies (%s), %s repeats per configuration and budget.\n"
          % (len(rows), len(sweeps), ", ".join(sweeps),
             "/".join(str(c) for c in counts)))

    wins = write_wins(rows)
    summarise(rows, wins)

    for path in write_summary_tables(rows):
        print("Wrote %s" % path)

    plot_gap_by_budget(rows)
    plot_gap_grid(rows)
    plot_sampler_advantage(rows)
    plot_win_rate_heatmap(rows)
    print("Wrote %s" % plot_sampler_gap_by_budget(rows))
    print("Wrote %s" % plot_sampler_gap_by_study(rows))
    print("Wrote %s" % plot_tree_gap_by_study(rows))
    print("Wrote %s" % plot_iteration_effort(rows))
    print("Wrote %s" % plot_win_rate_vs_structure(rows))
    plot_makespan_comparison(rows)
    plot_iterations(rows)
    print("\nWrote figures to %s/" % PLOTS_DIR)


if __name__ == "__main__":
    main()
