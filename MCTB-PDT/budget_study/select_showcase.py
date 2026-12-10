#!/usr/bin/env python3
"""
Pick the configurations worth drawing: the 20 most lopsided wins for each planner.

The aggregate tables say how often each planner wins. They cannot say why. This script selects
the cases where the margin is large enough that a mechanism should be visible in the plans
themselves, and writes them out for the replay binaries to rebuild and render.

Two rules matter here, and both are deliberate:

  deduplicate by (sweep, configuration)
      A configuration that wins usually wins at several budgets, and each budget is its own row.
      Ranking raw rows would pick a handful of configurations over and over - and the tree plan
      does not depend on the sampler's budget at all, so it would be drawn five times identically.

  rank at the top budget only
      Ranking by the best margin at any budget puts almost every large tree win at 5x, which only
      says the sampler lost when given almost no time. At 100x the sampler has had every chance,
      so a margin there is the claim actually worth making. There are 154 tree-win and 89
      sampler-win configurations at 100x, so twenty of each is comfortable.

Writes data/showcase_targets.csv (what to render) and data/tree_wins.csv (the mirror of the
sampler_wins.csv listing plot_budget_study.py already produces).

Run from the budget_study directory:  python3 select_showcase.py
"""

import csv
import os
import statistics

import plot_budget_study as study

TARGETS_CSV = os.path.join("data", "showcase_targets.csv")
TREE_WINS_CSV = os.path.join("data", "tree_wins.csv")
SHOWCASE_COUNT = 20
# A tree search too fast to measure would leave the sampler with a zero budget, which it reads as
# "no limit". Same floor budget_common.cpp applies, so a replay gets the budget the study gave.
MIN_BUDGET_SECONDS = 0.01


def parameter_columns(row):
    """The sweep's own parameter columns, in the order its CSV carries them.

    budget_common.cpp writes the header from the driver's parameter list, so CSV order and the
    order the C++ side will rebuild a key in are the same by construction. The replay binaries
    rely on that to match a target line against a configuration.
    """
    return [k for k in row if k not in study.MEASUREMENT_COLUMNS]


def params_text(row):
    """The configuration as `name=value;name=value`, the join key shared with the C++ side."""
    return ";".join("%s=%s" % (c, row[c]) for c in parameter_columns(row))


def rank_at_top_budget(rows, side):
    """Configurations @p side genuinely won at the largest budget, best margin first."""
    top_budget = max(study.budgets_of(rows))
    groups = {}
    for row in rows:
        if row["budget_multiplier"] != top_budget:
            continue
        groups.setdefault((row["sweep"], params_text(row)), []).append(row)

    records = []
    for (sweep, params), group in groups.items():
        won = [r for r in group if r["outcome"] == side]
        if not won:
            continue
        median_gap = statistics.median(r["model_gap"] for r in group)
        records.append({
            "side": side,
            "sweep": sweep,
            "params": params,
            "budget_multiplier": "%g" % top_budget,
            "tree_makespan": "%g" % group[0]["tree_makespan"],
            "tree_time_ms": "%.6g" % group[0]["tree_time_ms"],
            # What the replay must give the sampler. Derived here rather than in C++ so the
            # floor matches budget_common.cpp's kMinSeconds and nothing has to be kept in step
            "budget_seconds": "%.6g" % max(
                MIN_BUDGET_SECONDS, top_budget * group[0]["tree_time_ms"] / 1000.0),
            "sampler_makespan_median": "%g" % statistics.median(
                r["sampler_makespan"] for r in group),
            "median_gap_pct": "%.2f" % median_gap,
            "trials_won": len(won),
            "trials": len(group),
            "_sort": median_gap,
        })

    # The tree wins by being lower, so its margin is a positive gap; the sampler's is negative
    records.sort(key=lambda r: r["_sort"], reverse=(side == "tree"))
    return records


def write_targets(rows):
    """The render list: top SHOWCASE_COUNT per side, ranked, one schema across all five sweeps."""
    selected = []
    for side in ("tree", "sampler"):
        ranked = rank_at_top_budget(rows, side)
        if len(ranked) < SHOWCASE_COUNT:
            print("  note: only %d %s-win configurations at the top budget" % (len(ranked), side))
        for n, record in enumerate(ranked[:SHOWCASE_COUNT], start=1):
            record.pop("_sort")
            record["rank"] = n
            selected.append(record)

    fields = ["side", "rank", "sweep", "params", "budget_multiplier", "budget_seconds",
              "tree_makespan", "tree_time_ms", "sampler_makespan_median", "median_gap_pct",
              "trials_won", "trials"]
    os.makedirs("data", exist_ok=True)
    with open(TARGETS_CSV, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for record in selected:
            writer.writerow({k: record[k] for k in fields})
    return selected


def write_tree_wins(rows):
    """Every configuration the tree planner genuinely beat the sampler on.

    The mirror of write_wins() in plot_budget_study.py, which lists only the sampler's wins. Same
    grouping, same tie rule, sign flipped - the thesis quotes both directions.
    """
    groups = {}
    for row in rows:
        groups.setdefault((row["sweep"], row["config"], row["budget_multiplier"]), []).append(row)

    records = []
    for (sweep, config, budget), group in groups.items():
        wins = [r for r in group if r["outcome"] == "tree"]
        if not wins:
            continue
        worst = max(group, key=lambda r: r["model_gap"])
        records.append({
            "sweep": sweep,
            "configuration": config,
            "budget_multiplier": "%g" % budget,
            "trials": len(group),
            "trials_won": len(wins),
            "consistent": "yes" if len(wins) == len(group) else "no",
            "worst_sampler_excess_pct": "%.2f" % worst["model_gap"],
            "worst_sampler_excess_seconds": "%.0f" % worst["delta"],
            "mean_gap_pct": "%.2f" % statistics.mean(r["model_gap"] for r in group),
            "tree_makespan": "%g" % group[0]["tree_makespan"],
            "worst_sampler_makespan": "%g" % worst["sampler_makespan"],
        })
    records.sort(key=lambda r: float(r["worst_sampler_excess_pct"]), reverse=True)

    os.makedirs("data", exist_ok=True)
    with open(TREE_WINS_CSV, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0].keys()))
        writer.writeheader()
        writer.writerows(records)
    return records


def main():
    rows = study.load()
    print("%d runs loaded, tie rule: <%g%% or <%gs\n" % (
        len(rows), study.TIE_PERCENT, study.TIE_SECONDS))

    tree_wins = write_tree_wins(rows)
    print("Wrote %s (%d tree-win configuration/budget pairs)" % (TREE_WINS_CSV, len(tree_wins)))

    selected = write_targets(rows)
    print("Wrote %s (%d targets)\n" % (TARGETS_CSV, len(selected)))

    for side in ("tree", "sampler"):
        chunk = [r for r in selected if r["side"] == side]
        spread = {}
        for record in chunk:
            spread[record["sweep"]] = spread.get(record["sweep"], 0) + 1
        print("%s wins - %d targets across %d sweeps (%s)" % (
            side, len(chunk), len(spread),
            ", ".join("%s %d" % kv for kv in sorted(spread.items()))))
        for record in chunk[:5]:
            print("  %2s. %-26s %-58s gap %+7s%%  tree %4s  sampler %5s  (%d/%d trials)" % (
                record["rank"], record["sweep"], record["params"], record["median_gap_pct"],
                record["tree_makespan"], record["sampler_makespan_median"],
                record["trials_won"], record["trials"]))
        print()


if __name__ == "__main__":
    main()
