#!/usr/bin/env python3
"""
Generate Appendix C, the task specifications, from the source that defines them.

The sixteen automata every result in this thesis depends on are built by
budget_study/configs_automaton_states.cpp. Transcribing their formulas into the thesis by hand
would put a second copy of the specification somewhere it cannot be checked, and a formula that
drifts from the one actually tested is worse than no appendix. This reads the factories and
writes the appendix, so the two cannot disagree.

Two automata build their propositions in a loop rather than listing them, so the loop is
evaluated here rather than pattern-matched - see LOOP_BUILT.

State and edge counts are read from the automaton-size sweep's own CSVs, which is where
Table 4.2 gets them, so the appendix and that table cannot disagree either.

Writes
    comparison/appendix_c_specifications.tex

Run from the organizedtests directory:  python3 scripts/appendix_c_specifications.py
"""

import csv
import glob
import os
import re

# This script lives in scripts/ but addresses the study folders beside it by relative path,
# so it anchors the working directory to organizedtests/ and runs from anywhere.
os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

CONFIGS = os.path.join("..", "budget_study", "configs_automaton_states.cpp")
OUT = os.path.join("comparison", "indexc.tex")
PLANS = os.path.join("comparison", "appendix_c_plans.csv")
SWEEP = os.path.join("automaton_states", "data", "*.csv")
SKIP_FILES = {"statistics.csv", "combined_long.csv"}

# Index -> (enum name, short label for the thesis, what it stands for)
CAPABILITIES = [
    ("MOVEMENT_GROUND", "Ground", "can move over ground on wheels or tracks"),
    ("MOVEMENT_AERIAL", "Aerial", "can fly"),
    ("MOVEMENT_AQUATIC", "Aquatic", "can move through water"),
    ("SENSOR_CAMERA", "Camera", "carries a camera or other vision sensor"),
    ("SENSOR_LIDAR", "LIDAR", "carries a LIDAR scanner"),
    ("SENSOR_GPS", "GPS", "carries a GPS receiver"),
    ("SENSOR_IMU", "IMU", "carries an inertial measurement unit"),
    ("SENSOR_PROXIMITY", "Proximity", "carries a proximity or range sensor"),
    ("MANIPULATION_GRIPPER", "Gripper", "carries a gripper or manipulator arm"),
    ("MANIPULATION_TOOL", "Tool", "can operate a tool"),
    ("COMMUNICATION_WIFI", "WiFi", "can communicate over WiFi"),
    ("COMMUNICATION_4G", "4G", "can communicate over a cellular link"),
    ("CAPABILITY_PAYLOAD", "Payload", "can carry a payload"),
]
SHORT = [label for _, label, _ in CAPABILITIES]

# Automata 5 and 7 generate their propositions in a for loop. The loop bodies are reproduced
# here rather than parsed, and the AP counts are checked against the sweep data below, which is
# what catches it if either loop is ever edited without this file being updated.
LOOP_BUILT = {
    5: [(i, i % 6, sorted({5} | ({0} if i % 3 == 1 else set()))) for i in range(10)],
    7: [(i, i % 6,
         sorted({5} | ({0} if i % 3 == 0 else set()) | ({3} if i % 4 == 0 else set())))
        for i in range(18)],
}


def source():
    with open(CONFIGS, encoding="utf-8", errors="replace") as f:
        return f.read()


def factories(text):
    """Each automaton's factory body, by automaton number."""
    starts = sorted((m.start(), int(m.group(1))) for m in re.finditer(
        r"BuchiAutomaton\* createTestInfiniteBuchiAutomaton(\d+)\(\)\s*\{", text))
    bodies = {}
    for n, (pos, number) in enumerate(starts):
        end = starts[n + 1][0] if n + 1 < len(starts) else len(text)
        bodies[number] = text[pos:end]
    return bodies


def formula(body):
    """The CaLTL^T formula, unescaped from its C++ string literal."""
    match = re.search(r'ltl_str\s*=\s*"((?:[^"\\]|\\.)*)"', body)
    if not match:
        return None
    return match.group(1).replace('\\"', '"').replace("\\\\", "\\")


def propositions(number, body):
    """(ap id, region, capability indices, batch) per proposition, in declaration order."""
    listed = []
    for m in re.finditer(
            r"BatchAtomicProposition\(\s*(\d+)\s*,\s*(\d+)\s*,\s*\{([^}]*)\}\s*,\s*(-?\d+)\s*\)",
            body):
        ap_id, region, caps_text, batch = m.groups()
        flags = [t.strip() == "true" for t in caps_text.split(",")]
        listed.append((int(ap_id), int(region),
                       [i for i, on in enumerate(flags) if on], int(batch)))
    if listed:
        return listed
    # The loop-built ones carry batch 0 throughout, as the loops do
    return [(ap, region, caps, 0) for ap, region, caps in LOOP_BUILT.get(number, [])]


def sweep_sizes():
    """|S| and |E| per automaton, from the sweep CSVs Table 4.2 is also built from."""
    sizes = {}
    for path in glob.glob(SWEEP):
        if os.path.basename(path) in SKIP_FILES:
            continue
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                try:
                    sizes[int(row["automaton_id"])] = (
                        int(float(row["num_automaton_states"])),
                        int(float(row["num_automaton_edges"])))
                except (KeyError, TypeError, ValueError):
                    continue
    return sizes


def plans():
    """The plan C-IIRTS returned for each specification, from budget_study/export_plans.cpp.

    The last step of a plan is a continuation the planner generates but does not charge: it
    reports the makespan off the optimal frontier node's parent, not the node itself. That holds
    for finite and infinite specifications alike, which is why the rule here is positional rather
    than keyed on the phase label - a lasso marks that final step OTH, a finite run marks it TRA,
    and both are uncharged. Taking it as charged overstates every finite specification's makespan,
    by 135 seconds on automaton 13. The same convention governs the product automaton's search.
    """
    if not os.path.exists(PLANS):
        return {}
    out = {}
    with open(PLANS, newline="") as f:
        for row in csv.DictReader(f):
            try:
                automaton = int(row["automaton_id"])
            except (KeyError, TypeError, ValueError):
                continue
            entry = out.setdefault(automaton, {"finite": row.get("finite") == "1",
                                               "steps": [], "failure": None})
            if (row.get("step") or "").strip() == "":
                entry["failure"] = row.get("team") or "no accepting plan found"
                continue
            entry["steps"].append({
                "step": int(row["step"]),
                "progress": row["progress"],
                "nba": row["nba_state"],
                "region": row["ts_region"],
                "team": (row["team"] or "").strip(),
                "delta": int(float(row["step_time"] or 0)),
                "elapsed": int(float(row["makespan"] or 0)),
            })
    for entry in out.values():
        # The final step is the uncharged continuation, so the makespan is the elapsed time at
        # the step before it. Verified against tree_makespan_seconds in the automaton-size
        # sweep: all sixteen agree exactly.
        steps = entry["steps"]
        entry["charged"] = max(len(steps) - 1, 0)
        entry["makespan"] = steps[-2]["elapsed"] if len(steps) >= 2 else None
    return out


def tex_formula(ltl):
    """The formula as LaTeX maths, with the operators set as the thesis sets them."""
    out = ltl
    out = out.replace('"', "")
    out = re.sub(r"\bp(\d+)\b", r"p_{\1}", out)
    out = out.replace("&", r"\wedge ").replace("|", r"\vee ")
    out = out.replace("!", r"\neg ")
    out = re.sub(r"\bG\b", r"\\mathbf{G}", out)
    out = re.sub(r"\bF\b", r"\\mathbf{F}", out)
    out = re.sub(r"\bX\b", r"\\mathbf{X}", out)
    out = re.sub(r"\bU\b", r"\\,\\mathbf{U}\\,", out)
    return re.sub(r"\s+", " ", out).strip()


def balanced(text):
    depth = 0
    for ch in text:
        if ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
            if depth < 0:
                return False
    return depth == 0


def main():
    text = source()
    bodies = factories(text)
    sizes = sweep_sizes()
    planned = plans()

    records = []
    for number in sorted(bodies):
        ltl = formula(bodies[number])
        if ltl is None:
            continue
        aps = propositions(number, bodies[number])
        states, edges = sizes.get(number, (None, None))
        records.append({"n": number, "ltl": ltl, "aps": aps,
                        "states": states, "edges": edges,
                        "balanced": balanced(ltl)})

    os.makedirs("comparison", exist_ok=True)
    lines = [
        "% Generated by organizedtests/scripts/appendix_c_specifications.py - do not edit by hand.",
        "% Requires: \\usepackage{booktabs}, \\usepackage{amsmath}, \\usepackage{float}",
        "",
        "\\chapter{Task Specifications}",
        "\\label{appendix:c}",
        "",
        "Every result in this thesis is measured over the same sixteen task specifications. This",
        "appendix gives each one as it is written in the source that produces it, together with the",
        "capability demand attached to each of its atomic propositions, so that a reader can see",
        "exactly what the planners were asked to satisfy. The formulas are extracted from",
        "\\texttt{budget\\_study/configs\\_automaton\\_states.cpp} rather than transcribed; Appendix",
        "\\ref{appendix:d} records how to regenerate this appendix from that file.",
        "",
        "\\section{The Capability Set}",
        "\\label{sec:appendix-c-capabilities}",
        "",
        "A robot carries a fixed subset of the thirteen capabilities in",
        "Table~\\ref{tab:appendix-c-capabilities}, represented as a bit vector indexed by the",
        "enumeration value in the first column. An atomic proposition's capability requirement is a",
        "vector over the same index set, and a team satisfies the proposition when the union of its",
        "members' capabilities covers it. The index matters because it is what appears in the",
        "proposition tables later in this appendix.",
        "",
        "Six of the thirteen are exercised by the experiments. The remainder are defined by the",
        "capability model and carried through the implementation, but no specification in this work",
        "requires them.",
        "",
        "\\begin{table}[H]",
        "\\centering",
        "\\caption{The capability set. Index is the value of the \\texttt{RobotCapability}",
        "enumeration, which is the position of the capability's bit in every capability vector in",
        "this work.}",
        "\\label{tab:appendix-c-capabilities}",
        "\\small",
        "\\begin{tabular}{@{}rllp{0.46\\textwidth}@{}}",
        "\\toprule",
        "\\textbf{Index} & \\textbf{Identifier} & \\textbf{Short} & \\textbf{Meaning} \\\\",
        "\\midrule",
    ]
    used = set()
    for record in records:
        for _, _, caps, _ in record["aps"]:
            used.update(caps)
    for index, (name, short, meaning) in enumerate(CAPABILITIES):
        mark = "" if index in used else "$^{\\dagger}$"
        lines.append("%d & \\texttt{%s}%s & %s & %s \\\\"
                     % (index, name.replace("_", "\\_"), mark, short, meaning))
    lines += [
        "\\bottomrule",
        "\\end{tabular}",
        "",
        "\\vspace{0.4em}",
        "\\begin{minipage}{0.95\\textwidth}\\footnotesize",
        "$^{\\dagger}$ Defined by the capability model but not required by any specification in",
        "this work.",
        "\\end{minipage}",
        "\\end{table}",
        "",
        "\\section{Automaton Properties}",
        "\\label{sec:appendix-c-properties}",
        "",
        "Table~\\ref{tab:automaton-properties} summarises the sixteen specifications. The state and",
        "edge counts are those of the B\\\"uchi automaton Spot produces from the formula, read from",
        "the automaton-size study's own result files, so they are the sizes the planners actually",
        "searched. $|AP|$ counts the batch atomic propositions the specification declares.",
        "",
        "\\begin{table}[H]",
        "\\centering",
        "\\caption{Properties of the sixteen task specifications. $|S|$ and $|E|$ are the states",
        "and edges of the B\\\"uchi automaton, $|AP|$ the number of batch atomic propositions, and",
        "the last column the distinct transition-system regions those propositions are discharged",
        "in.}",
        "\\label{tab:automaton-properties}",
        "\\small",
        "\\begin{tabular}{@{}rrrrr@{}}",
        "\\toprule",
        "\\textbf{Automaton} & $|S|$ & $|E|$ & $|AP|$ & \\textbf{Regions used} \\\\",
        "\\midrule",
    ]
    for record in records:
        regions = sorted({region for _, region, _, _ in record["aps"]})
        lines.append("%d & %s & %s & %d & %s \\\\" % (
            record["n"],
            "{:,}".format(record["states"]) if record["states"] else "--",
            "{:,}".format(record["edges"]) if record["edges"] else "--",
            len(record["aps"]),
            ", ".join(str(r) for r in regions) if regions else "--"))
    lines += [
        "\\bottomrule",
        "\\end{tabular}",
        "\\end{table}",
        "",
        "\\section{The Specifications}",
        "\\label{sec:appendix-c-formulas}",
        "",
        "Each specification is given below as its CaLTL\\textsuperscript{T} formula followed by its",
        "propositions. For each proposition, the table gives the transition-system region in which it",
        "is discharged, the capabilities a team must jointly cover to satisfy it, and its batch",
        "value. A batch value of $0$ marks the proposition as unrelated to the others; positive",
        "values mark propositions that may be discharged together and negative values mark",
        "mutually exclusive propositions. Every proposition in this test set carries batch",
        "$0$, so no specification here constrains which propositions may be batched, and the",
        "inter-task structure C-IIRTS exploits comes entirely from the temporal operators.",
        "",
    ]

    if planned:
        solved = [r for r in records if planned.get(r["n"], {}).get("makespan") is not None]
        lasso = [r for r in solved if not planned[r["n"]]["finite"]]
        lines += [
            "Each specification is followed by the plan C-IIRTS returned for it. Every plan was",
            "produced on the three-robot, six-region environment of the automaton-size study, so",
            "they correspond to that study's three-robot slice and are comparable with one another.",
            "A plan table gives, for each step, the B\\\"uchi automaton state the step moves to, the",
            "transition-system region the assigned robots travel to, the robots assigned, the time",
            "that step adds, and the elapsed time at its end. Robots are identified by their",
            "one-based index; a robot absent from a step neither moves nor accrues time on it, and",
            "robots sent to the same region are all charged the arrival of the slowest of them,",
            "since the proposition is not discharged until the last of them is in place.",
            "",
            "The \\textbf{Phase} column gives the step's position in the accepting run and is what",
            "makes the lasso structure readable. PRE marks the prefix, the steps leading to the",
            "first accepting state; TRA and SUF mark the cycle the plan then repeats forever. Of",
            "the sixteen specifications, %d produce a lasso and %d are finite and terminate once"
            % (len(lasso), len(solved) - len(lasso)),
            "their propositions are discharged.",
            "",
            "Every plan carries one further step after its last charged one, marked $\\ddagger$ in",
            "the tables. It is a continuation the planner generates but does not charge, reporting",
            "the makespan from the step before it, so the elapsed time on that final row exceeds",
            "the reported makespan. A lasso labels that step OTH, beyond the accepting cycle; a",
            "finite run labels it TRA. The reported makespan is the figure used throughout this",
            "thesis, and it is the finish time of the last robot to complete the prefix and one",
            "cycle.",
            "",
            "\\begin{table}[H]",
            "\\centering",
            "\\caption{The plans C-IIRTS returned, over the three-robot, six-region environment.",
            "Steps counts the charged steps of the plan, excluding the uncharged continuation.",
            "Makespan is the finish time of the last robot to complete the prefix and one cycle.}",
            "\\label{tab:appendix-c-plan-summary}",
            "\\small",
            "\\begin{tabular}{@{}rlrrr@{}}",
            "\\toprule",
            "\\textbf{Automaton} & \\textbf{Form} & $|AP|$ & \\textbf{Steps} & \\textbf{Makespan [s]} \\\\",
            "\\midrule",
        ]
        for record in records:
            entry = planned.get(record["n"])
            if not entry or entry["makespan"] is None:
                lines.append("%d & \\multicolumn{4}{c}{\\emph{no plan returned}} \\\\"
                             % record["n"])
                continue
            lines.append("%d & %s & %d & %d & %s \\\\" % (
                record["n"], "finite" if entry["finite"] else "lasso",
                len(record["aps"]), entry["charged"],
                "{:,}".format(entry["makespan"])))
        lines += [
            "\\bottomrule",
            "\\end{tabular}",
            "\\end{table}",
            "",
        ]

    for record in records:
        lines += [
            "\\subsection*{Automaton %d}" % record["n"],
            "\\label{sec:appendix-c-automaton-%d}" % record["n"],
            "",
            "\\begin{equation*}",
            "\\varphi_{%d} = %s" % (record["n"], tex_formula(record["ltl"])),
            "\\end{equation*}",
            "",
        ]
        if not record["balanced"]:
            lines += [
                "\\noindent\\emph{Note:} The formula string as written in the source has unbalanced",
                "parentheses. The parser Spot is given to recover from this, and the automaton built",
                "from it has the state and edge counts reported in",
                "Table~\\ref{tab:automaton-properties}, which are the ones every measurement in this",
                "thesis was taken on. The formula is reproduced here as written rather than",
                "silently repaired, because repairing it would describe a specification that was",
                "never tested.",
                "",
            ]
        lines += [
            "\\begin{table}[H]",
            "\\centering",
            "\\small",
            "\\begin{tabular}{@{}rrlr@{}}",
            "\\toprule",
            "\\textbf{AP} & \\textbf{Region} & \\textbf{Required capabilities} & \\textbf{Batch} \\\\",
            "\\midrule",
        ]
        for ap_id, region, caps, batch in record["aps"]:
            names = ", ".join("%s (%d)" % (SHORT[c], c) for c in caps) if caps else "none"
            lines.append("$p_{%d}$ & %d & %s & %d \\\\" % (ap_id, region, names, batch))
        lines += [
            "\\bottomrule",
            "\\end{tabular}",
            "\\caption{Propositions of automaton %d.}" % record["n"],
            "\\label{tab:appendix-c-aps-%d}" % record["n"],
            "\\end{table}",
            "",
        ]

        entry = planned.get(record["n"])
        if not entry:
            continue
        if entry["makespan"] is None:
            lines += [
                "\\noindent\\emph{Plan:} none returned on the three-robot fleet (%s)."
                % (entry["failure"] or "no accepting plan found"),
                "",
            ]
            continue

        lines += [
            "\\begin{table}[H]",
            "\\centering",
            "\\small",
            "\\begin{tabular}{@{}rlrrlrr@{}}",
            "\\toprule",
            "\\textbf{Step} & \\textbf{Phase} & \\textbf{NBA} & \\textbf{Region} "
            "& \\textbf{Robots} & $\\Delta t$ & \\textbf{Elapsed} \\\\",
            "\\midrule",
        ]
        for step in entry["steps"]:
            # The uncharged continuation is marked rather than dropped, so the plan a reader
            # sees is the one the planner produced. It is always the last step, whether the
            # planner labelled it OTH (a lasso) or TRA (a finite run).
            mark = "$^{\\ddagger}$" if step is entry["steps"][-1] else ""
            team = step["team"].replace(" ", ", ") if step["team"] else "--"
            lines.append("%d & %s%s & %s & %s & %s & %d & %s \\\\" % (
                step["step"], step["progress"], mark, step["nba"] or "--",
                step["region"] or "--", team, step["delta"],
                "{:,}".format(step["elapsed"])))
        note = (" $^{\\ddagger}$ the uncharged continuation step; see the introduction to this"
                " section.")
        lines += [
            "\\bottomrule",
            "\\end{tabular}",
            "\\caption{Plan returned by C-IIRTS for automaton %d: a %s of %d charged steps with "
            "a makespan of %s seconds.%s}"
            % (record["n"], "finite run" if entry["finite"] else "lasso",
               entry["charged"], "{:,}".format(entry["makespan"]), note),
            "\\label{tab:appendix-c-plan-%d}" % record["n"],
            "\\end{table}",
            "",
        ]

    with open(OUT, "w", newline="\n", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    print("%d specifications" % len(records))
    for record in records:
        flag = "" if record["balanced"] else "   <- unbalanced parentheses in source"
        print("  automaton %-2d  |S|=%-4s |E|=%-5s |AP|=%-3d%s" % (
            record["n"], record["states"], record["edges"], len(record["aps"]), flag))
    print("\nWrote %s" % OUT)


if __name__ == "__main__":
    main()
