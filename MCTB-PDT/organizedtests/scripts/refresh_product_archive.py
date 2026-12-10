#!/usr/bin/env python3
"""
Correct the product makespans frozen in the archive, after the fix to OptimalAcceptingPath.

archive_product_data.py froze the product automaton columns on the argument that the product is
exact and deterministic, so a recorded value does not go stale when the tree is re-measured
around it. That argument holds only while the recorded value is right. It was not:
ProductAutomaton::OptimalAcceptingPath charged step 3's trailing transition to the plan's
makespan, and every archived figure was too large by that step's cost.

The lasso is complete at the end of step 2 - prefix, then a cycle the plan repeats forever - so
step 3's node is a continuation the plan never has to reach and its cost is not part of the
makespan. budget_study/recompute_product.cpp rebuilds the four affected configurations with the
corrected routine and prints the new figures; this script writes them into the archive and
recomputes optimality_gap_percent, which was derived from the wrong denominator.

Node and edge counts are unchanged by the fix and are asserted against the archive rather than
overwritten, which is what proves the recompute rebuilt the same four problems.

Writes comparison/product_archive.csv in place, after comparison/product_archive.csv.bak.

Run from the organizedtests directory:  python3 scripts/refresh_product_archive.py
"""

import csv
import glob
import os
import shutil

# This script lives in scripts/ but addresses the study folders beside it by relative path,
# so it anchors the working directory to organizedtests/ and runs from anywhere.
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ARCHIVE = os.path.join("comparison", "product_archive.csv")

# From ./output/RecomputeProduct, built from budget_study/recompute_product.cpp.
# automaton_id -> (product nodes, product edges, corrected makespan)
CORRECTED = {
    1: (341, 25091, 278),
    2: (584, 8529, 813),
    3: (683, 6793, 1314),
    4: (620, 6775, 892),
}

# Both sweeps measure the same four problems at three robots, so both carry these rows
PARAMS = "automaton_id=%d;num_robots=3"
SWEEPS = ("automaton_states", "number_robots")


def tree_makespans():
    """The tree planner's makespan per (sweep, automaton id), read from the sweep CSVs.

    The gap is recomputed rather than scaled, because its denominator changed.
    """
    out = {}
    for sweep in SWEEPS:
        for path in glob.glob(os.path.join(sweep, "data", "*.csv")):
            if os.path.basename(path) in ("statistics.csv", "combined_long.csv"):
                continue
            with open(path, newline="") as f:
                for row in csv.DictReader(f):
                    try:
                        if int(float(row["num_robots"])) != 3:
                            continue
                        key = (sweep, int(row["automaton_id"]))
                        out.setdefault(key, float(row["tree_makespan_seconds"]))
                    except (KeyError, TypeError, ValueError):
                        continue
    return out


def main():
    with open(ARCHIVE, newline="") as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames
        rows = list(reader)

    trees = tree_makespans()
    touched = 0
    for row in rows:
        for automaton_id, (nodes, edges, makespan) in CORRECTED.items():
            if row["sweep"] not in SWEEPS or row["params"] != PARAMS % automaton_id:
                continue
            # The fix changes the cost of the plan, never the structure it was found in. If
            # these disagree the recompute built a different problem and the figures are not
            # interchangeable, so fail rather than write them in.
            assert int(row["full_product_automaton_nodes"]) == nodes, row["params"]
            assert int(row["full_product_automaton_edges"]) == edges, row["params"]

            row["product_makespan_seconds"] = str(makespan)
            tree = trees.get((row["sweep"], automaton_id))
            row["optimality_gap_percent"] = (
                "%.6g" % (100.0 * (tree - makespan) / makespan) if tree else "")
            touched += 1

    if touched != len(CORRECTED) * len(SWEEPS):
        raise SystemExit("Expected %d rows to update, matched %d"
                         % (len(CORRECTED) * len(SWEEPS), touched))

    shutil.copyfile(ARCHIVE, ARCHIVE + ".bak")
    with open(ARCHIVE, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    print("Updated %d rows in %s (backup at %s.bak)" % (touched, ARCHIVE, ARCHIVE))
    for row in rows:
        if row["sweep"] in SWEEPS and row["params"].endswith("num_robots=3") \
                and row["product_makespan_seconds"]:
            print("  %-18s %-28s makespan %-6s gap %s"
                  % (row["sweep"], row["params"], row["product_makespan_seconds"],
                     row["optimality_gap_percent"]))


if __name__ == "__main__":
    main()
