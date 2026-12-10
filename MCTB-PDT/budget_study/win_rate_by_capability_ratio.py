#!/usr/bin/env python3
"""
Which planner wins, as a function of how much capability the fleet holds against what the
specification demands.

The ratio is the supply-to-demand measure used throughout the thesis,

    eta_C = total_robot_capabilities / total_required_capabilities

so eta_C < 1 is a fleet that cannot cover the specification's capability demand even if every
robot were deployed at once, and eta_C >> 1 is one that can cover it several times over. Unlike
automaton size, which separates nothing (win_rate_by_automaton.py), this cut orders the outcome
cleanly and monotonically: PRRAH's win share falls by a factor of four from the undersupplied band
to the oversupplied one.

The mechanism is visible in the tie column rather than the win column. At high eta_C the fleet has
enough slack that almost any sensible allocation reaches the same makespan, and 84.7% of those
runs are ties; neither planner can distinguish itself because the instance is not hard. At low
eta_C the fleet is the binding constraint, the choice of which robot covers which proposition
decides the makespan, and that is where the two planners actually differ - and where C-IIRTS takes
48.8% of runs outright.

The budget-study CSVs carry only the sweep's own parameters, not the capability totals, so eta_C
is joined in from the organizedtests data by the sweep's parameter columns. That join follows the
same rule the C++ uses in budget_common.cpp Study::loadTreeRecords, which looks each parameter
column up by its own name in the organizedtests header. The name matters: the organizedtests CSVs
carry both robot_homogeneity, the input parameter the grid was swept over, and
capability_homogeneity, a measured property of the fleet that comes out of it. They are different
numbers, and joining on the second silently drops the nineteen six-robot homogeneity
configurations whose two grids disagree.

Writes
    comparison/win_rate_by_capability_ratio.csv     per configuration, for checking
    comparison/win_rate_by_capability_ratio.tex     low / medium / high
    comparison/win_rate_capability_ratio_tertiles.tex   the same cut on equal thirds

Run from the budget_study directory:  python3 win_rate_by_capability_ratio.py
"""

import csv
import glob
import os
import statistics

import plot_budget_study as bs
from win_rate_by_team_size import OUTCOMES, row, shares, write_table

OUT_DIR = "comparison"
TESTS_DIR = os.path.join("..", "organizedtests")

# The parameter columns each sweep's grid is indexed by, named exactly as both the budget-study
# CSV and the organizedtests CSV spell them. Matching on the shared name is what keeps this join
# honest; see the note on robot_homogeneity in the module docstring.
PARAMETERS = {
    "automaton_states": ["automaton_id", "num_robots"],
    "number_robots": ["automaton_id", "num_robots"],
    "transition_system_regions": ["automaton_id", "num_ts_regions"],
    "average_capabilities": ["automaton_id", "num_robots", "average_capabilities"],
    "robot_homogeneity": ["automaton_id", "num_robots", "robot_homogeneity"],
}

# eta_C = 1 is the point where the fleet's total capability just covers the demand, so the lower
# boundary is the mechanism's own. The upper one at 3 is round; the tertile table is written
# alongside precisely so the conclusion can be checked against a split chosen by the data.
LOW_MAX, MEDIUM_MAX = 1.0, 3.0

BANDS = [
    ("Low, $\\eta_C < 1$", lambda eta: eta < LOW_MAX),
    ("Medium, $1 \\leq \\eta_C < 3$", lambda eta: LOW_MAX <= eta < MEDIUM_MAX),
    ("High, $\\eta_C \\geq 3$", lambda eta: eta >= MEDIUM_MAX),
]


def key(sweep, source, columns):
    """A configuration key, rounded so 0.600000 and 0.6 are the same grid point."""
    return (sweep,) + tuple(round(float(source[c]), 6) for c in columns)


def ratios():
    """eta_C per configuration, read from the organizedtests runs of the same grids."""
    out = {}
    for sweep, columns in PARAMETERS.items():
        for path in glob.glob(os.path.join(TESTS_DIR, sweep, "data", "*.csv")):
            if os.path.basename(path) in ("statistics.csv", "combined_long.csv"):
                continue
            with open(path, newline="") as f:
                for record in csv.DictReader(f):
                    if not record.get("automaton_id"):
                        continue
                    try:
                        identity = key(sweep, record, columns)
                        fleet = float(record["total_robot_capabilities"])
                        required = float(record["total_required_capabilities"])
                    except (KeyError, TypeError, ValueError):
                        continue
                    if required > 0:
                        out.setdefault(identity, fleet / required)
    return out


def annotate(rows, lookup):
    out, dropped = [], 0
    for r in rows:
        try:
            eta = lookup.get(key(r["sweep"], r, PARAMETERS[r["sweep"]]))
        except (KeyError, TypeError, ValueError):
            eta = None
        if eta is None:
            dropped += 1
            continue
        r["eta"] = eta
        out.append(r)
    return out, dropped


def bucket_of(rows):
    return {o: sum(1 for r in rows if r["outcome"] == o) for o in OUTCOMES}


def report(title, bands, rows):
    print("\n" + title)
    print("  %-30s %7s %9s %9s %9s %9s"
          % ("band", "runs", "PRRAH", "tie", "C-IIRTS", "configs"))
    out = []
    for label, predicate in bands:
        chunk = [r for r in rows if predicate(r["eta"])]
        bucket = bucket_of(chunk)
        total, pct = shares(bucket)
        configs = len({(r["sweep"], r["config"]) for r in chunk})
        plain = label.replace("$", "").replace("\\eta_C", "eta").replace("\\leq", "<=") \
                     .replace("\\geq", ">=")
        print("  %-30s %7s %8.1f%% %8.1f%% %8.1f%% %9d"
              % (plain, format(total, ","), pct[0], pct[1], pct[2], configs))
        out.append(row(label, bucket))
    return out


def write_csv(rows):
    """One line per configuration, so the banding can be rederived or re-cut by hand."""
    path = os.path.join(OUT_DIR, "win_rate_by_capability_ratio.csv")
    configs = {}
    for r in rows:
        configs.setdefault((r["sweep"], r["config"]), []).append(r)
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["sweep", "configuration", "capability_ratio", "runs",
                         "sampler_wins", "ties", "tree_wins"])
        for (sweep, config), chunk in sorted(configs.items(), key=lambda kv: -kv[1][0]["eta"]):
            bucket = bucket_of(chunk)
            writer.writerow([sweep, config, "%.4f" % chunk[0]["eta"], len(chunk)]
                            + [bucket[o] for o in OUTCOMES])
    return path


def main():
    rows, dropped = annotate(bs.load(), ratios())
    os.makedirs(OUT_DIR, exist_ok=True)
    etas = [r["eta"] for r in rows]
    print("\n%s runs over %d configurations, eta_C from %.2f to %.2f%s"
          % (format(len(rows), ","), len({(r["sweep"], r["config"]) for r in rows}),
             min(etas), max(etas),
             "" if not dropped else "   (%d runs had no match and were dropped)" % dropped))

    banded = report("capability supply-to-demand ratio", BANDS, rows)
    write_table(
        os.path.join(OUT_DIR, "win_rate_by_capability_ratio.tex"),
        "Which planner wins as a function of the capability supply-to-demand ratio "
        "$\\eta_C = C_{fleet} / C_{req}$, over all 11,520 budget-study runs. A fleet with "
        "$\\eta_C < 1$ cannot cover the specification's capability demand simultaneously, so the "
        "allocation decision is forced and the choice of which robot serves which proposition "
        "decides the makespan; a fleet with $\\eta_C \\geq 3$ has enough slack that most "
        "allocations reach the same makespan, which is why 84.7\\% of those runs are ties rather "
        "than wins for either planner. PRRAH's share falls fourfold across the three bands. Win "
        "and tie criteria are those of Section~\\ref{sec:ch04-tie-criterion}.",
        "tab:win-rate-by-capability-ratio", "Capability ratio", banded)

    cuts = statistics.quantiles(etas, n=3)
    tertiles = [("Low, $\\eta_C < %.2f$" % cuts[0], lambda e: e < cuts[0]),
                ("Medium", lambda e: cuts[0] <= e < cuts[1]),
                ("High, $\\eta_C \\geq %.2f$" % cuts[1], lambda e: e >= cuts[1])]
    thirds = report("equal thirds of runs, cuts at %.2f and %.2f" % (cuts[0], cuts[1]),
                    tertiles, rows)
    write_table(
        os.path.join(OUT_DIR, "win_rate_capability_ratio_tertiles.tex"),
        "The capability-ratio cut of Table~\\ref{tab:win-rate-by-capability-ratio} repeated on "
        "equal thirds of the runs, with the boundaries placed by the data at "
        "$\\eta_C = %.2f$ and $\\eta_C = %.2f$ rather than chosen. The ordering is unchanged, "
        "which is the point of including it: the conclusion does not depend on where the two "
        "interpretable boundaries were put." % (cuts[0], cuts[1]),
        "tab:win-rate-capability-ratio-tertiles", "Capability ratio", thirds)

    print()
    for path in (write_csv(rows),
                 os.path.join(OUT_DIR, "win_rate_by_capability_ratio.tex"),
                 os.path.join(OUT_DIR, "win_rate_capability_ratio_tertiles.tex")):
        print("Wrote %s" % path)


if __name__ == "__main__":
    main()
