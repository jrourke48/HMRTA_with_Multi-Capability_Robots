#!/usr/bin/env python3
"""
Table relating transition-system resolution to inter-region distance and makespan.

The region sweep varies the number of transition-system regions inside a workspace of fixed size,
so the regions necessarily move closer together as their number grows. This table puts the
geometry beside the makespan so that the reader can see how much of the reported makespan
reduction is attributable to shorter travel rather than to the allocation itself.

Region centres are read from the sweep's own environment builders in
budget_study/configs_transition_system_regions.cpp rather than re-derived, so the geometry
reported here is the geometry that was actually simulated. Two layouts appear there: the
six-region environment places its regions by hand, and every larger environment distributes them
around a ring of fixed radius about a central hub, which is reproduced here from the same
expression the builder uses.

The distance reported is the mean pairwise distance between the first six transition-system
regions, which are the ones the atomic propositions of the evaluated automata map onto.

Writes comparison/region_geometry.{csv,tex}. Run from the organizedtests directory:
    python3 scripts/region_geometry_table.py
"""

import csv
import glob
import io
import math
import os
import re
from collections import defaultdict

import numpy as np

# This script lives in scripts/ but addresses the study folders beside it by relative path,
# so it anchors the working directory to organizedtests/ and runs from anywhere.
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

OUT_DIR = "comparison"
BUILDERS = os.path.join("..", "budget_study", "configs_transition_system_regions.cpp")
REGION_COUNTS = [6, 12, 18, 24, 30, 36, 38, 40]
AP_REGIONS = 6          # the transition-system states the automata's propositions use
BS = chr(92)            # a literal backslash; escaped backslashes have been mangled by the shell


def builder_body(source, count):
    """The definition of one environment builder, not its forward declaration."""
    pattern = r"^void createTestEnvironmentRegions%d\([^)]*\)\s*\{.*?^\}" % count
    match = re.search(pattern, source, re.M | re.S)
    return match.group(0) if match else ""


def region_centres(body, count):
    """Region index -> (x, y), covering both the hand-placed and the ring layouts."""
    centres = {}
    for m in re.finditer(r"mapTSStateToGrid\(\s*(\d+)\s*,\s*Point\(\s*(\d+)\s*,\s*(\d+)\s*\)",
                         body):
        centres[int(m.group(1))] = (int(m.group(2)), int(m.group(3)))

    ring = re.search(r"int px = (\d+) \+ (\d+) \* cos\(angle\)", body)
    if ring:
        centre, radius = int(ring.group(1)), int(ring.group(2))
        loop = re.search(r"for \(int i = 0; i < (\d+); i\+\+\) \{\s*if \(i == (\d+)\) continue;",
                         body)
        total, hub = (int(loop.group(1)), int(loop.group(2))) if loop else (count, count // 2)
        for i in range(total):
            if i == hub:
                continue
            angle = (i if i < hub else i - 1) * (2 * math.pi / (total - 1))
            centres[i] = (int(centre + radius * math.cos(angle)),
                          int(centre + radius * math.sin(angle)))
    return centres, ("ring" if ring else "manual"), (int(ring.group(2)) if ring else None)


def mean_pairwise(centres):
    ids = sorted(centres)[:AP_REGIONS]
    points = [centres[i] for i in ids]
    pairs = [math.dist(points[i], points[j])
             for i in range(len(points)) for j in range(i + 1, len(points))]
    return float(np.mean(pairs)) if pairs else float("nan")


def makespans():
    """Median C-IIRTS and PRRAH makespan at each region count, from the sweep's own CSVs."""
    tree, sampler = defaultdict(list), defaultdict(list)
    for path in sorted(glob.glob(os.path.join("transition_system_regions", "data", "*.csv"))):
        if os.path.basename(path) in ("statistics.csv", "combined_long.csv"):
            continue
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                try:
                    regions = int(float(row["num_ts_regions"]))
                    t = float(row["tree_makespan_seconds"])
                    s = float(row["random_sampling_makespan_seconds"])
                except (KeyError, TypeError, ValueError):
                    continue
                if t > 0:
                    tree[regions].append(t)
                if s > 0:
                    sampler[regions].append(s)
    return tree, sampler


def main():
    source = io.open(BUILDERS, encoding="utf-8", errors="replace").read()
    tree, sampler = makespans()
    os.makedirs(OUT_DIR, exist_ok=True)

    records = []
    for count in REGION_COUNTS:
        body = builder_body(source, count)
        centres, layout, radius = region_centres(body, count)
        if not centres or count not in tree:
            continue
        records.append({
            "regions": count,
            "layout": layout,
            "ring_radius": radius if radius else "",
            "mean_ap_region_distance": "%.0f" % mean_pairwise(centres),
            "tree_makespan_s": "%.0f" % np.median(tree[count]),
            "sampler_makespan_s": "%.0f" % np.median(sampler[count]) if sampler.get(count) else "",
        })

    path = os.path.join(OUT_DIR, "region_geometry.csv")
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(records[0].keys()))
        writer.writeheader()
        writer.writerows(records)
    print("Wrote %s" % path)

    first, last = records[0], records[-1]
    drop_d = 100 * (1 - float(last["mean_ap_region_distance"])
                    / float(first["mean_ap_region_distance"]))
    drop_m = 100 * (1 - float(last["tree_makespan_s"]) / float(first["tree_makespan_s"]))

    # Built by concatenation with an explicit percent token. Mixing %-formatting with a literal
    # "%%" here produced a trailing "\%%" in the output, which LaTeX reads as a percent sign
    # followed by a comment, silently swallowing the rest of the caption including its brace.
    pct = BS + "%"
    caption = ("Transition-system resolution, the resulting geometry, and the median makespan. "
               "The workspace is $420" + BS + "times420$ at every resolution, so increasing the "
               "number of regions reduces the distance between them. Distance is the mean "
               "pairwise separation of the six regions the atomic propositions map onto, read "
               "from the environment builders used in the experiments. Across the sweep this "
               "distance falls by " + ("%.0f" % drop_d) + pct +
               " while the median C-IIRTS makespan falls by " + ("%.0f" % drop_m) + pct + ".")

    rule = BS + BS
    lines = [
        BS + "begin{table}[htbp]",
        BS + "centering",
        BS + "caption{" + caption + "}",
        BS + "label{tab:region-geometry}",
        BS + "small",
        BS + "begin{tabular}{rlrrr}",
        BS + "toprule",
        ("Regions & Layout & Mean region & C-IIRTS & PRRAH " + rule),
        (" & & separation & makespan (s) & makespan (s) " + rule),
        BS + "midrule",
    ]
    for r in records:
        lines.append("%s & %s & %s & %s & %s %s" % (
            r["regions"], r["layout"], r["mean_ap_region_distance"],
            r["tree_makespan_s"], r["sampler_makespan_s"], rule))
    lines += [BS + "bottomrule", BS + "end{tabular}", BS + "end{table}"]

    path = os.path.join(OUT_DIR, "region_geometry.tex")
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("Wrote %s\n" % path)

    print("  %-8s %-8s %12s %12s %12s" % ("regions", "layout", "separation", "C-IIRTS", "PRRAH"))
    for r in records:
        print("  %-8s %-8s %12s %12s %12s" % (
            r["regions"], r["layout"], r["mean_ap_region_distance"],
            r["tree_makespan_s"], r["sampler_makespan_s"]))
    print("\n  separation falls %.0f%%, makespan falls %.0f%% across the sweep"
          % (drop_d, drop_m))


if __name__ == "__main__":
    main()
