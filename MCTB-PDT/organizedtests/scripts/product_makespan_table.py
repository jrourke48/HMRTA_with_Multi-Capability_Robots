#!/usr/bin/env python3
"""
Solution quality on the configurations where the exact product automaton was solved.

The companion table (product_efficiency_table.py) measures what the tree planner saves in nodes,
edges and time on these same four configurations, and says in its own caption that solution
quality is not considered. This is that missing half: the makespans all three planners returned
on those four problems.

An exact search over the joint state space returns a lower bound, so no approximate planner can
beat it. That is the check this table is read against, and it was failing on all four
configurations until `ProductAutomaton::OptimalAcceptingPath()` was corrected. Two defects were
found; one is fixed and one is not:

  * **fixed.** The lasso is complete at the end of step 2 - prefix, then a cycle the plan
    repeats forever - but step 3 appends one further transition and the reported makespan
    included its cost. The makespan is now taken at the end of step 2, mirroring the tree
    planner, which reads its own figure off the optimal frontier node's parent for the same
    reason. Automata 1, 2 and 3 became consistent with a bound as a result, and C-IIRTS now
    sits within 0.4% of the product on all three - the closest thing to a measured optimality
    result the thesis has.
  * **open.** Steps 1 and 2 are decomposed greedily. Step 1 takes the accepting state with the
    cheapest prefix, then step 2 optimises the cycle only from that state; minimising the
    prefix and the cycle separately does not minimise their sum, so an accepting state with a
    dearer prefix and a much cheaper cycle is never considered. Automaton 4 is still beaten by
    both planners, by 18.4% and 21.0%, which is this defect showing.

So the product column is still not a guaranteed bound and the table reports plain differences
rather than optimality gaps. The three consistent rows are suggestive, not conclusive, until the
second defect is fixed.

Rows are selected and merged exactly as product_efficiency_table.py selects and merges them, by
importing its filters rather than restating them, so the two tables are guaranteed to cover the
same four problems. The same configuration is measured by more than one sweep; those are repeat
measurements of one problem and the makespans agree exactly, the planners being deterministic
at a fixed budget.

Reads the per-sweep CSVs written by TestRunManager::exportByConfiguration and writes
    comparison/product_makespan.csv    one row per configuration
    comparison/product_makespan.tex    the same table as booktabs LaTeX

Run from the organizedtests directory:  python3 scripts/product_makespan_table.py
"""

import csv
import glob
import os
import statistics

# Imported rather than restated, so the two tables cannot drift apart on which runs qualify
from product_efficiency_table import SENTINEL, SKIP_FILES, number

# This script lives in scripts/ but addresses the study folders beside it by relative path,
# so it anchors the working directory to organizedtests/ and runs from anywhere.
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

OUT_DIR = "comparison"


def collect():
    """Every solved product build, keyed on the problem and carrying all three makespans."""
    problems = {}

    for csv_path in sorted(glob.glob(os.path.join("*", "data", "*.csv"))):
        if os.path.basename(csv_path) in SKIP_FILES:
            continue
        sweep = csv_path.split(os.sep)[0]

        with open(csv_path, newline="") as f:
            rows = list(csv.DictReader(f))

        for row in rows:
            nodes = number(row, "full_product_automaton_nodes")
            product = number(row, "product_makespan_seconds")
            tree = number(row, "tree_makespan_seconds")
            sampler = number(row, "random_sampling_makespan_seconds")
            if not nodes or nodes <= 0:
                continue
            # UINT32_MAX is OptimalAcceptingPath's failure sentinel and the sweeps store it
            # unguarded, so a build that found no accepting run still records a node count
            if product is None or product >= SENTINEL:
                continue
            if not tree or tree <= 0:
                continue

            identity = (int(number(row, "num_automaton_states") or 0),
                        int(row.get("automaton_id") or 0),
                        int(number(row, "num_robots") or 0),
                        int(nodes))
            entry = problems.setdefault(identity, {
                "automaton_states": identity[0],
                "automaton_id": identity[1],
                "num_robots": identity[2],
                "product": [],
                "tree": [],
                "sampler": [],
                "sweeps": [],
            })
            entry["product"].append(product)
            entry["tree"].append(tree)
            if sampler and sampler > 0:
                entry["sampler"].append(sampler)
            entry["sweeps"].append(sweep)

    return problems


def finalise(entry):
    product = statistics.mean(entry["product"])
    tree = statistics.mean(entry["tree"])
    sampler = statistics.mean(entry["sampler"]) if entry["sampler"] else None
    return {
        "automaton_id": entry["automaton_id"],
        "automaton_states": entry["automaton_states"],
        "num_robots": entry["num_robots"],
        "product_makespan": product,
        "tree_makespan": tree,
        "sampler_makespan": sampler,
        "tree_difference_pct": 100.0 * (tree - product) / product,
        "sampler_difference_pct": (100.0 * (sampler - product) / product
                                   if sampler is not None else None),
        "measurements": len(entry["product"]),
    }


FIELDS = ["automaton_id", "automaton_states", "num_robots",
          "product_makespan", "tree_makespan", "sampler_makespan",
          "tree_difference_pct", "sampler_difference_pct", "measurements"]


def write_csv(records):
    path = os.path.join(OUT_DIR, "product_makespan.csv")
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        for record in records:
            writer.writerow({k: ("" if v is None else
                                 "%.4f" % v if isinstance(v, float) else v)
                             for k, v in record.items()})
    return path


def cell(value):
    return "--" if value is None else "%+.1f\\%%" % value


def span(value):
    return "--" if value is None else "{:,}".format(int(round(value)))


def write_latex(records):
    path = os.path.join(OUT_DIR, "product_makespan.tex")
    robots = sorted({r["num_robots"] for r in records})
    team = ("three robots" if robots == [3]
            else "%s robots" % ", ".join(str(n) for n in robots))

    counts = {1: "one", 2: "two", 3: "three", 4: "four", 5: "five", 6: "six"}
    spelled = counts.get(len(records), str(len(records)))

    # A configuration where an approximation finished sooner than the exact search cannot be a
    # bound, so the two groups are described separately rather than averaged into one range
    beaten = [r for r in records if min(
        r["tree_makespan"],
        r["sampler_makespan"] if r["sampler_makespan"] is not None else r["tree_makespan"],
    ) < r["product_makespan"] - 0.5]
    consistent = [r for r in records if r not in beaten]
    worst_consistent = max((r["tree_difference_pct"] for r in consistent), default=0.0)
    worst_beaten = max((abs(r["tree_difference_pct"]) for r in beaten), default=0.0)
    beaten_ids = ", ".join(str(r["automaton_id"]) for r in beaten)

    if beaten:
        verdict = [
            "On automat%s %s an approximate planner still finishes sooner than the exact search,"
            % ("on" if len(beaten) == 1 else "a", beaten_ids),
            "by up to %.1f\\%%, which cannot happen for a true optimum: \\texttt{OptimalAcceptingPath}"
            % worst_beaten,
            "decomposes the prefix and the cycle greedily and so does not always return the",
            "cheapest accepting run. On the other %s the product is never beaten and C-IIRTS"
            % (counts.get(len(consistent), str(len(consistent)))),
            "lands within %.1f\\%% of it. The $\\Delta$ columns are therefore reported as plain"
            % worst_consistent,
            "differences, not optimality gaps.}",
        ]
    else:
        verdict = [
            "The product is not beaten on any configuration, as an exact search should not be,",
            "and C-IIRTS lands within %.1f\\%% of it throughout.}" % worst_consistent,
        ]

    lines = [
        "% Generated by organizedtests/scripts/product_makespan_table.py - do not edit by hand.",
        "% Requires: \\usepackage{booktabs}",
        "\\begin{table}[t]",
        "\\centering",
        "\\caption{Solution quality on the same %s configurations as" % spelled,
        "Table~\\ref{tab:product_efficiency}, which measures their cost but not their quality.",
        "All are at %s over six regions. $\\Delta$ is the difference from the product" % team,
        "automaton's makespan, negative meaning the planner finished sooner.",
    ] + verdict + [
        "\\label{tab:product_makespan}",
        "\\footnotesize",
        "\\begin{tabular}{@{}rrrrrrr@{}}",
        "\\toprule",
        "& & \\textbf{Product} & \\multicolumn{2}{c}{\\textbf{C-IIRTS}} "
        "& \\multicolumn{2}{c}{\\textbf{PRRAH}} \\\\",
        "\\cmidrule(lr){4-5}\\cmidrule(lr){6-7}",
        "\\textbf{Aut.} & \\textbf{NBA} & $J$ [s] & $J$ [s] & $\\Delta$ & $J$ [s] & $\\Delta$ \\\\",
        "& \\textbf{states} & & & & & \\\\",
        "\\midrule",
    ]
    for r in records:
        lines.append(" & ".join([
            str(r["automaton_id"]),
            str(r["automaton_states"]),
            span(r["product_makespan"]),
            span(r["tree_makespan"]), cell(r["tree_difference_pct"]),
            span(r["sampler_makespan"]), cell(r["sampler_difference_pct"]),
        ]) + " \\\\")
    lines += [
        "\\bottomrule",
        "\\end{tabular}",
        "\\end{table}",
    ]
    with open(path, "w", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    return path


def main():
    problems = collect()
    if not problems:
        raise SystemExit("No solved product builds found - run from the organizedtests directory.")
    records = [finalise(problems[k]) for k in sorted(problems)]
    os.makedirs(OUT_DIR, exist_ok=True)

    header = "%-6s %-6s %-8s %10s %10s %9s %10s %9s" % (
        "aut", "|S|", "robots", "product", "C-IIRTS", "delta", "PRRAH", "delta")
    print("\n" + header)
    print("-" * len(header))
    for r in records:
        print("%-6d %-6d %-8d %10.0f %10.0f %+8.1f%% %10s %9s" % (
            r["automaton_id"], r["automaton_states"], r["num_robots"],
            r["product_makespan"], r["tree_makespan"], r["tree_difference_pct"],
            span(r["sampler_makespan"]),
            "--" if r["sampler_difference_pct"] is None
            else "%+.1f%%" % r["sampler_difference_pct"]))

    # An exact search is a lower bound, so being beaten is a defect in that search and not a
    # result. Say so here rather than let the table imply a gap the data contradicts.
    beaten = [r for r in records if r["tree_makespan"] < r["product_makespan"]]
    if beaten:
        print("\nThe product's makespan is NOT a lower bound: C-IIRTS beat it on %d of %d "
              "configurations." % (len(beaten), len(records)))
        print("OptimalAcceptingPath returns the cost of a feasible accepting run, not the")
        print("cheapest one. See the module docstring for the two causes.")

    print()
    for path in (write_csv(records), write_latex(records)):
        print("Wrote %s" % path)


if __name__ == "__main__":
    main()
