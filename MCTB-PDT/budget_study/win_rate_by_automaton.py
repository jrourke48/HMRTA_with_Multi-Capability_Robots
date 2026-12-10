#!/usr/bin/env python3
"""
Which planner wins, as a function of the size of the Buchi automaton.

The companion cut by team size (win_rate_by_team_size.py) finds a clean regime boundary: PRRAH
takes a quarter of the small-team runs and almost none of the large-team runs. Repeating the
exercise on automaton size finds no such thing, and that negative result is worth a table of its
own. PRRAH's share is flat across the split - 13.9% on the small automata and 14.3% on the large
ones - while what actually moves is the tie share, which falls as C-IIRTS converts near-ties into
outright wins on the larger specifications.

Worse, the per-automaton breakdown looks like it says the opposite. The four largest automata
appear to be PRRAH's strongest ground, at a 50% win share on the 128- and 192-state formulas. They
are not. Those four are tested only in the automaton-states sweep, whose four team sizes split the
outcome completely: every one of those PRRAH wins comes from the 3- and 6-robot runs, and the 15-
and 45-robot runs are 100% ties. Pooling over team size inside a band that only one sweep
populates manufactures a trend out of the team-size effect, so the controlled table is the one to
read and the one the thesis should quote.

Automaton ids are renumbered independently by each sweep, so the rows here are keyed on the state
count |S| rather than on the id. The map below was read off the num_automaton_states column of the
organizedtests CSVs, which are produced from the same configurations the budget study was
extracted from; it is what makes a 3-state row poolable across all five sweeps.

Writes
    comparison/win_rate_by_automaton.csv
    comparison/win_rate_by_automaton.tex            the full breakdown by |S|
    comparison/win_rate_automaton_small_vs_large.tex   the collapsed split
    comparison/win_rate_automaton_controlled.tex    the split with team size held fixed
    comparison/win_rate_largest_automata_by_team.tex   the |S| >= 96 band, by team size

Run from the budget_study directory:  python3 win_rate_by_automaton.py
"""

import csv
import os

import plot_budget_study as bs
from win_rate_by_team_size import OUTCOMES, pool, row, shares, write_table

OUT_DIR = "comparison"

# |S| per (sweep, automaton id), from num_automaton_states in the organizedtests data. Each sweep
# numbers its automata from one, so these are five independent tables rather than one library:
# number_robots id 5 and average_capabilities id 5 are different formulas of 27 and 20 states.
STATES = {
    "automaton_states": {1: 3, 2: 6, 3: 10, 4: 16, 5: 20, 6: 27, 7: 38, 8: 39, 9: 40, 10: 43,
                         11: 55, 12: 61, 13: 96, 14: 128, 15: 192, 16: 256},
    "number_robots": {1: 3, 2: 6, 3: 10, 4: 16, 5: 27, 6: 39, 7: 43, 8: 61},
    "transition_system_regions": {1: 3, 2: 6, 3: 10, 4: 16, 5: 27, 6: 39, 7: 43, 8: 61},
    "average_capabilities": {1: 3, 2: 6, 3: 10, 4: 16, 5: 20, 6: 27},
    "robot_homogeneity": {1: 3, 2: 6, 3: 10, 4: 12, 5: 20, 6: 29},
}

# The TS-regions sweep varies regions at a fixed team of six, so it records no num_robots column
FIXED_ROBOTS = {"transition_system_regions": 6}

# Both splits sit in a gap in the tested values: no automaton has between 16 and 20 states, and
# no team has between 6 and 10 robots, so neither boundary was chosen after seeing the outcome.
SMALL_STATES = 16
SMALL_TEAM = 6

# The band only the automaton-states sweep populates, and so the one the pooling confound bites
LARGEST_STATES = 96


def annotate(rows):
    """Each run tagged with its automaton's state count and its team size."""
    out = []
    for r in rows:
        states = STATES[r["sweep"]].get(int(float(r["automaton_id"])))
        if states is None:
            continue
        r["states"] = states
        r["robots"] = (int(float(r["num_robots"])) if r.get("num_robots")
                       else FIXED_ROBOTS.get(r["sweep"]))
        if r["robots"] is None:
            continue
        out.append(r)
    return out


def tally(rows, key):
    counts = {}
    for r in rows:
        bucket = counts.setdefault(key(r), dict.fromkeys(OUTCOMES, 0))
        bucket[r["outcome"]] += 1
    return counts


def write_csv(counts, rows):
    """The breakdown, with the sweeps that populate each band - the confound made checkable."""
    path = os.path.join(OUT_DIR, "win_rate_by_automaton.csv")
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["automaton_states", "runs", "sampler_wins", "ties", "tree_wins",
                         "sampler_pct", "tie_pct", "tree_pct", "sweeps", "team_sizes"])
        for states in sorted(counts):
            total, pct = shares(counts[states])
            here = [r for r in rows if r["states"] == states]
            writer.writerow(
                [states, total] + [counts[states][o] for o in OUTCOMES]
                + ["%.1f" % p for p in pct]
                + [" ".join(sorted({r["sweep"] for r in here})),
                   " ".join(str(n) for n in sorted({r["robots"] for r in here}))])
    return path


def main():
    rows = annotate(bs.load())
    os.makedirs(OUT_DIR, exist_ok=True)

    counts = tally(rows, lambda r: r["states"])
    header = "%-6s %8s %8s %8s %8s   %8s %8s %8s" % (
        "|S|", "runs", "PRRAH", "tie", "C-IIRTS", "PRRAH", "tie", "C-IIRTS")
    print("\n" + header)
    print("-" * len(header))
    for states in sorted(counts):
        total, pct = shares(counts[states])
        print("%-6d %8s %8d %8d %8d   %7.1f%% %7.1f%% %7.1f%%"
              % (states, format(total, ","), counts[states]["sampler"], counts[states]["tie"],
                 counts[states]["tree"], pct[0], pct[1], pct[2]))

    breakdown = [row(str(states), counts[states]) for states in sorted(counts)]
    breakdown += ["\\midrule", row("All", pool(counts), bold=True)]
    write_table(
        os.path.join(OUT_DIR, "win_rate_by_automaton.tex"),
        "Which planner wins as a function of automaton size, over all 11,520 budget-study runs. "
        "Rows are keyed on the number of Buchi automaton states rather than on the automaton "
        "identifier, because each study numbers its automata independently. Win and tie criteria "
        "are those of Section~\\ref{sec:ch04-tie-criterion}. The four largest automata are "
        "evaluated only in the automaton-states study, so their rows pool four team sizes whose "
        "outcomes differ completely; "
        "Table~\\ref{tab:win-rate-automaton-controlled} separates them.",
        "tab:win-rate-by-automaton", "States, $|S|$", breakdown)

    small = pool(counts, lambda s: s <= SMALL_STATES)
    large = pool(counts, lambda s: s > SMALL_STATES)
    write_table(
        os.path.join(OUT_DIR, "win_rate_automaton_small_vs_large.tex"),
        "Automaton size does not separate the two planners the way team size does. PRRAH takes "
        "essentially the same share of runs on either side of the split, and what changes is the "
        "tie share, as C-IIRTS converts near-ties on the smaller specifications into outright "
        "wins on the larger ones. The boundary sits in a gap in the tested sizes, no automaton "
        "having between 16 and 20 states. Compare "
        "Table~\\ref{tab:win-rate-small-vs-large}, where the same split on team size moves the "
        "PRRAH share by a factor of six.",
        "tab:win-rate-automaton-small-vs-large", "Automaton",
        [row("Small, $|S| \\leq 16$", small), row("Large, $|S| \\geq 20$", large)])

    cells = []
    for team_label, team in (("small team", lambda r: r <= SMALL_TEAM),
                             ("large team", lambda r: r > SMALL_TEAM)):
        for state_label, pred in (("$|S| \\leq 16$", lambda s: s <= SMALL_STATES),
                                  ("$|S| \\geq 20$", lambda s: s > SMALL_STATES)):
            chunk = [r for r in rows if team(r["robots"]) and pred(r["states"])]
            bucket = {o: sum(1 for r in chunk if r["outcome"] == o) for o in OUTCOMES}
            cells.append((team_label, state_label, bucket))
    write_table(
        os.path.join(OUT_DIR, "win_rate_automaton_controlled.tex"),
        "Automaton size and team size, crossed. Reading down either pair of rows shows that "
        "enlarging the automaton at a fixed team size moves ties into C-IIRTS wins without "
        "raising the PRRAH share, while reading across the pairs shows the team-size effect "
        "intact. The apparent strength of PRRAH on the largest automata in "
        "Table~\\ref{tab:win-rate-by-automaton} is therefore the team-size effect seen through an "
        "unbalanced sample, not an effect of specification size.",
        "tab:win-rate-automaton-controlled", "Group",
        [row("%s, %s" % (state_label, team_label), bucket)
         for team_label, state_label, bucket in cells])

    print("\nsplit at |S| = %d:" % SMALL_STATES)
    for name, bucket in (("small", small), ("large", large)):
        total, pct = shares(bucket)
        print("  %-6s %6s runs   PRRAH %5.1f%%   tie %5.1f%%   C-IIRTS %5.1f%%"
              % (name, format(total, ","), pct[0], pct[1], pct[2]))

    print("\ncontrolled for team size (split at %d robots):" % SMALL_TEAM)
    for team_label, state_label, bucket in cells:
        total, pct = shares(bucket)
        print("  %-14s %-12s %6s runs   PRRAH %5.1f%%   tie %5.1f%%   C-IIRTS %5.1f%%"
              % (state_label.replace("$", "").replace("\\leq", "<=").replace("\\geq", ">="),
                 team_label, format(total, ","), pct[0], pct[1], pct[2]))

    largest = [r for r in rows if r["states"] >= LARGEST_STATES]
    by_team = []
    print("\nthe four largest automata (|S| >= %d), run only by the automaton-states sweep:"
          % LARGEST_STATES)
    for robots in sorted({r["robots"] for r in largest}):
        chunk = [r for r in largest if r["robots"] == robots]
        bucket = {o: sum(1 for r in chunk if r["outcome"] == o) for o in OUTCOMES}
        by_team.append(row("%d robots" % robots, bucket))
        total, pct = shares(bucket)
        print("  %2d robots  %4s runs   PRRAH %5.1f%%   tie %5.1f%%   C-IIRTS %5.1f%%"
              % (robots, total, pct[0], pct[1], pct[2]))
    write_table(
        os.path.join(OUT_DIR, "win_rate_largest_automata_by_team.tex"),
        "The four largest automata, of 96 to 256 states, broken out by team size. Pooled into "
        "one row per automaton these specifications appear to be PRRAH's strongest ground, at a "
        "50\\% win share on the 128- and 192-state formulas in "
        "Table~\\ref{tab:win-rate-by-automaton}. They are not. They are evaluated only in the "
        "automaton-states study, and the four team sizes that study tests separate the outcome "
        "completely: every PRRAH win on these automata comes from a three- or six-robot team, "
        "and at fifteen and forty-five robots the two planners tie on every run. The pooled row "
        "averages two disjoint regimes and describes neither.",
        "tab:win-rate-largest-automata-by-team", "Team", by_team)

    print()
    for path in (write_csv(counts, rows),
                 os.path.join(OUT_DIR, "win_rate_by_automaton.tex"),
                 os.path.join(OUT_DIR, "win_rate_automaton_small_vs_large.tex"),
                 os.path.join(OUT_DIR, "win_rate_automaton_controlled.tex"),
                 os.path.join(OUT_DIR, "win_rate_largest_automata_by_team.tex")):
        print("Wrote %s" % path)


if __name__ == "__main__":
    main()
