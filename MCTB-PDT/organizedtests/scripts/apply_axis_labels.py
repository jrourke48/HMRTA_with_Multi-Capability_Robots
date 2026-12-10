#!/usr/bin/env python3
"""
Rewrite every axis label into "quantity, symbol [unit]", with [-] for dimensionless quantities.

The figures accumulated several conventions: "Makespan (s)", "Makespan (seconds)", "Computation
Time (ms)" and "Computation time (s, log scale)" all appeared, and the scale was sometimes folded
into the unit. This applies one convention across every plotting script, and takes its symbols
from the notation the results chapter already uses - |S| for Buchi states, |Q| for
transition-system regions, n for robots, C_required for required capability, eta_C for the
capability supply-to-demand ratio - so a reader moving between text and figure sees the same
names.

Units are written for matplotlib's mathtext, not LaTeX: a per-cent sign is literal, because an
escaped one renders as a backslash followed by a per-cent sign on the canvas.

Idempotent: a label already carrying a bracketed unit is left alone.

Run once from the organizedtests directory:  python3 apply_axis_labels.py
"""

import glob
import io
import os
import re

# This script lives in scripts/ but addresses the study folders beside it by relative path,
# so it anchors the working directory to organizedtests/ and runs from anywhere.
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# old label -> new label. Longest keys are applied first so that a short label cannot
# partially consume a longer one that contains it.
MAPPING = {
    # quantities with units
    "Makespan (seconds)": "Makespan, $T$ [s]",
    "Makespan (s)": "Makespan, $T$ [s]",
    "Tree planner makespan (s)": "C-IIRTS makespan, $T_{tree}$ [s]",
    "Sampler makespan (s)": "PRRAH makespan, $T_{PRRAH}$ [s]",
    "Computation Time (ms)": "Computation time, $t$ [ms]",
    "Computation time (ms)": "Computation time, $t$ [ms]",
    "Computation time (s, log scale)": "Computation time, $t$ [s]",
    "Computation time (s, linear scale)": "Computation time, $t$ [s]",
    "Computation time (s, log)": "Computation time, $t$ [s]",
    "Mean budget actually granted (s, log scale)": "Budget granted, $b$ [s]",

    # dimensionless counts
    "Number of Automaton States": "Automaton states, $|S|$ [-]",
    "Automaton states squared": "Automaton states squared, $|S|^2$ [-]",
    "Automaton states": "Automaton states, $|S|$ [-]",
    "Number of TS Regions": "Transition-system regions, $|Q|$ [-]",
    "Transition-system regions (linear scale)": "Transition-system regions, $|Q|$ [-]",
    "Transition-system regions": "Transition-system regions, $|Q|$ [-]",
    "Number of Robots": "Robots, $n$ [-]",
    "Robots in the team": "Robots, $n$ [-]",
    "Robots (linear scale)": "Robots, $n$ [-]",
    "Robots": "Robots, $n$ [-]",
    "Average Capabilities per Robot": "Capabilities per robot, $\\bar{c}$ [-]",
    "Capabilities per robot (linear scale)": "Capabilities per robot, $\\bar{c}$ [-]",
    "Capabilities per robot": "Capabilities per robot, $\\bar{c}$ [-]",
    "Robot Homogeneity (Independent Caps / Num Robots)": "Robot homogeneity, $h$ [-]",
    "Robot homogeneity (linear scale)": "Robot homogeneity, $h$ [-]",
    "Capability diversity per robot": "Robot homogeneity, $h$ [-]",
    "Robot homogeneity": "Robot homogeneity, $h$ [-]",
    "Atomic propositions $\\times$ required capabilities":
        "Propositions $\\times$ required capability, $|AP|\\,C_{req}$ [-]",
    "Atomic propositions": "Atomic propositions, $|AP|$ [-]",
    "Total Required Capabilities": "Required capability, $C_{req}$ [-]",
    "Required capabilities (distinct)": "Distinct required capability, $C_{req}^{d}$ [-]",
    "Required capabilities (total)": "Required capability, $C_{req}$ [-]",
    "Required capabilities": "Required capability, $C_{req}$ [-]",
    "Iterations": "Iterations, $N$ [-]",
    "Mean iterations completed (log scale)": "Iterations, $N$ [-]",

    # ratios and shares
    "Fleet capability $\\div$ capability the specification requires (log scale)":
        "Capability supply-to-demand, $\\eta_C$ [-]",
    "Fleet capability $\\div$ capability the specification requires":
        "Capability supply-to-demand, $\\eta_C$ [-]",
    "Makespan $\\div$ best achieved for that specification (linear scale)":
        "Normalized makespan, $T/T_{best}$ [-]",
    "Makespan $\\div$ best achieved for that specification":
        "Normalized makespan, $T/T_{best}$ [-]",
    "Tree makespan $\\div$ best for that specification (linear scale)":
        "Normalized makespan, $T/T_{best}$ [-]",
    "Tree makespan $\\div$ best for that specification":
        "Normalized makespan, $T/T_{best}$ [-]",
    "Makespan $\\div$ best": "Normalized makespan, $T/T_{best}$ [-]",
    "Makespan relative to best on that instance": "Normalized makespan, $T/T_{best}$ [-]",
    "Model gap (%)": "Model gap, $g$ [%]",
    "Median model gap (%)": "Median model gap, $g$ [%]",
    "Share of runs (%)": "Share of runs [%]",
    "Runs at or below this gap (%)": "Runs at or below this gap [%]",
    "Improvement over the tree planner (%)": "Improvement over C-IIRTS, $g$ [%]",
    "Instances solved (%)": "Instances solved [%]",
    "Sampler budget ($\\times$ tree planner runtime)": "Sampler budget, $b$ [-]",
    "Sampler budget ($\\times$ tree runtime)": "Sampler budget, $b$ [-]",
    "Sampler budget, as a multiple of the tree planner": "Sampler budget, $b$ [-]",
    "Sampler budget": "Sampler budget, $b$ [-]",
}

SCRIPTS = (sorted(glob.glob("*.py"))
           + sorted(glob.glob(os.path.join("*", "plot_*.py")))
           + sorted(glob.glob(os.path.join("..", "budget_study", "*.py"))))
SKIP = {"apply_axis_labels.py", "apply_thesis_style.py", "thesis_style.py"}


def rewrite(path):
    source = io.open(path, "r", newline="", encoding="utf-8", errors="surrogateescape").read()
    original = source
    changed = 0
    for old in sorted(MAPPING, key=len, reverse=True):
        new = MAPPING[old]
        for quote in ('"', "'"):
            # Only a complete quoted label, so a substring of a longer sentence is untouched
            needle = quote + old + quote
            if needle in source:
                changed += source.count(needle)
                source = source.replace(needle, quote + new + quote)
    if source != original:
        io.open(path, "w", newline="", encoding="utf-8",
                errors="surrogateescape").write(source)
    return changed


def main():
    total = 0
    for path in SCRIPTS:
        if os.path.basename(path) in SKIP:
            continue
        n = rewrite(path)
        if n:
            print("  %-56s %2d labels" % (path, n))
            total += n
    print("\n%d axis labels rewritten" % total)


if __name__ == "__main__":
    main()
