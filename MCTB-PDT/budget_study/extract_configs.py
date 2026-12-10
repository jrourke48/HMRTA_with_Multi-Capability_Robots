#!/usr/bin/env python3
"""
Copy each sweep's environment and automaton factories into budget_study/.

The budget study has to plan against byte-identical configurations to the sweeps, but it cannot
link their object files: every sweep defines createTestInfiniteBuchiAutomatonN() with the same
signature, and createTestEnvironment() is identical between average_capabilities and
robot_homogeneity, so two sweeps in one binary is a duplicate-symbol error. Each sweep therefore
gets its own configs_<sweep>.cpp and its own binary.

Everything except main() is carried across verbatim. Re-run this whenever a sweep's automata or
environments change, otherwise the budget study quietly stops describing the same experiment.

Run from the MCTB-PDT directory:  python3 budget_study/extract_configs.py
"""

import io
import os

# automaton_states_batch is deliberately absent: it does not run the sampler in the sweeps
# either, because varying inter-task constraints makes that comparison apples to oranges.
SWEEPS = ["automaton_states", "number_robots",
          "transition_system_regions", "average_capabilities", "robot_homogeneity"]

BACKSLASH = chr(92)


def end_of_block(text, open_index):
    """Index just past the '}' closing the '{' at open_index.

    Brace counting alone is not enough: a naive scan stops at the first '}' in column zero, which
    in two of the sweeps lands inside main() rather than at its end. Braces inside comments,
    string literals and character literals are skipped here.
    """
    depth = 0
    i = open_index
    n = len(text)
    while i < n:
        pair = text[i:i + 2]
        if pair == "//":
            i = text.find("\n", i)
            if i < 0:
                return n
            continue
        if pair == "/*":
            i = text.find("*/", i + 2)
            i = n if i < 0 else i + 2
            continue
        ch = text[i]
        if ch == '"' or ch == "'":
            quote = ch
            i += 1
            while i < n:
                if text[i] == BACKSLASH:
                    i += 2
                    continue
                if text[i] == quote:
                    i += 1
                    break
                i += 1
            continue
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    raise SystemExit("unbalanced braces while scanning main()")


RULE = "// " + "-" * 73
BANNER = (RULE + "\n"
          "// main() removed: this file supplies only the environment and automaton factories.\n"
          + RULE + "\n")

HEADER = """// Configurations for the {sweep} sweep, extracted verbatim from
//     organizedtests/{sweep}/test_{sweep}.cpp
// by budget_study/extract_configs.py. Everything except main() is carried across, so the budget
// study plans against byte-identical environments and automata.
//
// DO NOT EDIT BY HAND. Re-run the extractor if that sweep's automata or environments change.

"""


def main():
    if not os.path.isdir("organizedtests"):
        raise SystemExit("Run this from the MCTB-PDT directory.")

    for sweep in SWEEPS:
        src = os.path.join("organizedtests", sweep, "test_%s.cpp" % sweep)
        text = io.open(src, "rb").read().decode("utf-8").replace("\r\n", "\n")

        signature = text.index("\nint main(")
        brace = text.index("{", signature)
        stop = end_of_block(text, brace)

        body = text[:signature + 1] + BANNER + text[stop:].lstrip("\n")
        out = os.path.join("budget_study", "configs_%s.cpp" % sweep)
        io.open(out, "w", encoding="utf-8", newline="\n").write(
            HEADER.format(sweep=sweep) + body)

        removed = text[signature:stop].count("\n")
        print("%-28s removed %4d lines of main()  ->  %s" % (sweep, removed, out))


if __name__ == "__main__":
    main()
