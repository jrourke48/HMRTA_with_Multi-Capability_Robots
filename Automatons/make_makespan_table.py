#!/usr/bin/env python3
"""The makespan comparison on the four configurations the product automaton can be built for.

The companion figures report how large the product gets and how long it takes to build
(plot_scaling.py). This table reports the makespans all three planners return on those same
four configurations, which are the only ones in the thesis where the exact construction can be
run at all.

It does not report an optimality gap, and the data is the reason. An exact search over the
whole joint state space returns a lower bound that no approximate planner can beat, so a
negative gap is impossible. At four robots both approximate planners beat the product's figure:
345 against 308 for C-IIRTS and 274 for PRRAH. ProductAutomaton::OptimalAcceptingPath is
therefore returning the cost of *a* feasible accepting run rather than the cheapest one, and two
places in it explain that:

  * the lasso is complete at the end of step 2, but step 3 appends one further transition and
    the reported makespan includes it. In both solved configurations that appended step is the
    single most expensive step on the path - 171 of the 345 at four robots, 105 at three.
  * steps 1 and 2 are decomposed greedily. Step 1 takes the accepting state with the cheapest
    prefix, then step 2 optimises the cycle only from that state. Minimising the prefix and the
    cycle separately does not minimise their sum, so an accepting state with a slightly dearer
    prefix and a much cheaper cycle is never considered.

Until those are fixed the product column is a feasible-run cost, not a bound, so this table
names it as such and reports plain differences rather than gaps. The thesis cannot claim a
measured optimality gap from this data.

PRRAH is stochastic and anytime, so it is run six times at a wall-clock budget of 100x the time
C-IIRTS took - the largest budget and the same trial count as the budget study, so these figures
are comparable to the ones in Chapter 4.

Reads output/product_automaton_scaling.csv (written by TestingAutomaton) and writes
    output/product_makespan_comparison.tex

Run from the Automatons directory:  python3 make_makespan_table.py
"""

import csv
import os
import sys

CSV_PATH = os.path.join("output", "product_automaton_scaling.csv")
TEX_PATH = os.path.join("output", "product_makespan_comparison.tex")

CAPTION = (
    "Makespan on the four team sizes for which the product automaton could be constructed, over "
    "the six-region transition system and the %d-state Buchi automaton of "
    "Figure~\\ref{fig:product-scaling-size}. All three planners solve the same instance in the "
    "same process, so the obstacle layout and the capability assignment are identical across a "
    "row. PRRAH is stochastic and is run six times at a wall-clock budget of $100\\times$ the "
    "time C-IIRTS took, matching the largest budget and the trial count of "
    "Section~\\ref{sec:ch04-budget-study}; both its mean and its best of six are given. "
    "$\\Delta$ columns are differences from the product automaton's figure, negative meaning "
    "the approximate planner finished sooner. They are not optimality gaps: as discussed in "
    "Section~\\ref{sec:ch04-product-baseline} the product's search returns the cost of a "
    "feasible accepting run rather than the cheapest one, which is why both approximate "
    "planners beat it at four robots. Beyond four robots the product cannot be built at all."
)

# Added only when some team was too small to serve the specification, so the caption never
# explains an absence the table does not show
INFEASIBLE_NOTE = (
    " Each robot carries exactly one capability, and the three propositions demand ground "
    "movement together with a camera and a GPS, so the %s row%s below the capability demand "
    "and admit no accepting run at all."
)

LABEL = "tab:product-makespan-comparison"


def load():
    if not os.path.exists(CSV_PATH):
        sys.exit("%s not found - run output/TestingAutomaton.exe first." % CSV_PATH)
    with open(CSV_PATH, newline="") as f:
        rows = [r for r in csv.DictReader(f) if (r.get("num_robots") or "").strip()]
    if not rows:
        sys.exit("%s has no data rows." % CSV_PATH)
    missing = [c for c in ("product_makespan", "tree_makespan", "sampler_makespan_mean")
               if c not in rows[0]]
    if missing:
        sys.exit("%s predates the makespan columns (%s) - rebuild and re-run TestingAutomaton."
                 % (CSV_PATH, ", ".join(missing)))
    return rows


def solved(row):
    """Whether this configuration produced makespans at all.

    Every robot in this test carries exactly one capability, so a team smaller than the
    specification's capability demand cannot serve it. TestingAutomaton leaves the makespan
    columns blank on those rows rather than writing a zero that would read as a makespan of
    zero seconds.
    """
    return (row.get("product_makespan") or "").strip() != ""


def difference(value, reference):
    """Percentage difference from the product automaton's figure. Negative means sooner."""
    if reference <= 0:
        return None
    return 100.0 * (value - reference) / reference


def cell(percent):
    if percent is None:
        return "--"
    if abs(percent) < 0.05:
        return "0.0\\%"
    return "%+.1f\\%%" % percent


def write_table(rows):
    body = []
    for r in rows:
        if not solved(r):
            # One \multicolumn across the six data columns, so the row says why it is empty
            # rather than showing six dashes the reader has to interpret
            body.append(r["num_robots"] + " & \\multicolumn{6}{c}{\\emph{"
                        + "capability demand exceeds the team; no accepting run exists}} \\\\")
            continue
        product = float(r["product_makespan"])
        tree = float(r["tree_makespan"])
        mean = float(r["sampler_makespan_mean"])
        best = float(r["sampler_makespan_best"])
        body.append(" & ".join([
            r["num_robots"],
            "%.0f" % product,
            "%.0f" % tree, cell(difference(tree, product)),
            "%.0f" % mean, cell(difference(mean, product)),
            "%.0f" % best,
        ]) + " \\\\")

    caption = CAPTION % int(float(rows[0]["nba_states"]))
    unsolved = [r["num_robots"] for r in rows if not solved(r)]
    if unsolved:
        # "1- and 2-robot", not "1 and 2-robot": the hyphen belongs to every number in the list
        labelled = [n + "-robot" for n in unsolved]
        teams = (" and ".join([", ".join(labelled[:-1]), labelled[-1]])
                 if len(labelled) > 1 else labelled[0])
        caption += INFEASIBLE_NOTE % (teams, "s sit" if len(unsolved) > 1 else " sits")

    lines = [
        "% Generated by Automatons/" + os.path.basename(sys.argv[0]) + " - do not edit by hand.",
        "% Requires: \\usepackage{booktabs}",
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{" + caption + "}",
        "\\label{" + LABEL + "}",
        "\\small",
        "\\begin{tabular}{@{}lrrrrrr@{}}",
        "\\toprule",
        "& \\textbf{Product} & \\multicolumn{2}{c}{\\textbf{C-IIRTS}} "
        "& \\multicolumn{3}{c}{\\textbf{PRRAH}, $100\\times$ budget} \\\\",
        "\\cmidrule(lr){3-4} \\cmidrule(lr){5-7}",
        "\\textbf{Robots} & $J$ [s] & $J$ [s] & $\\Delta$ & Mean [s] & $\\Delta$ & Best [s] \\\\",
        "\\midrule",
    ] + body + [
        "\\bottomrule",
        "\\end{tabular}",
        "\\end{table}",
    ]
    with open(TEX_PATH, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return TEX_PATH


def report(rows):
    header = "%-8s %10s %10s %8s %10s %8s %10s %12s" % (
        "robots", "product", "C-IIRTS", "delta", "PRRAH", "delta", "best", "budget (s)")
    print("\n" + header)
    print("-" * len(header))
    for r in rows:
        if not solved(r):
            print("%-8s %10s   capability demand exceeds the team" % (r["num_robots"], "-"))
            continue
        product = float(r["product_makespan"])
        tree = float(r["tree_makespan"])
        mean = float(r["sampler_makespan_mean"])
        best = float(r["sampler_makespan_best"])
        print("%-8s %10.0f %10.0f %+7.1f%% %10.0f %+7.1f%% %10.0f %12.3f" % (
            r["num_robots"], product, tree, difference(tree, product),
            mean, difference(mean, product), best, float(r["sampler_budget_s"])))

    comparable = [r for r in rows if solved(r)]
    if not comparable:
        sys.exit("No configuration produced a makespan.")

    # An exact search returns a lower bound, so an approximate planner beating it is a defect
    # in the exact search and not a result. Say so here rather than let the table imply an
    # optimality gap that the data contradicts.
    beaten = []
    for r in comparable:
        product = float(r["product_makespan"])
        for name, value in (("C-IIRTS", float(r["tree_makespan"])),
                            ("PRRAH", float(r["sampler_makespan_best"]))):
            if value < product - 0.5:
                beaten.append("%s robots: %s %.0f < product %.0f"
                              % (r["num_robots"], name, value, product))
    if beaten:
        print("\nThe product's figure is NOT a lower bound - it was beaten on:")
        for line in beaten:
            print("  " + line)
        print("  ProductAutomaton::OptimalAcceptingPath returns the cost of a feasible")
        print("  accepting run, not the cheapest one. No optimality gap can be measured")
        print("  from this data; see the module docstring for the two causes.")
    else:
        print("\nThe product's figure was never beaten, so it is consistent with a bound.")


def main():
    rows = load()
    report(rows)
    print("\nWrote %s" % write_table(rows))


if __name__ == "__main__":
    main()
