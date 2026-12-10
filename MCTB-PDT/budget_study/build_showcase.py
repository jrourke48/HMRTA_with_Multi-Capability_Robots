#!/usr/bin/env python3
"""
Assemble the replayed plans into one page.

The replay binaries each write their own data/showcase_rendered_<sweep>.csv and drop their
drawings in plots/showcase/. This collects them into showcase/index.html: the aggregate figure
first, then the tree planner's twenty clearest wins and the sampler's, each case showing both
plans side by side.

Every number on a card is the one the replay measured, with the figure the study recorded printed
beside it. The tree planner is deterministic and must reproduce its recorded makespan exactly; a
card whose replay did not is flagged rather than quietly shown.

Plain HTML and CSS, no dependencies, relative paths - the showcase directory can be copied or
zipped and still works.

Run from the budget_study directory:  python3 build_showcase.py
"""

import csv
import glob
import html
import os
import shutil

OUT_DIR = "showcase"
IMAGE_DIR = os.path.join("plots", "showcase")
REGIMES_FIGURE = os.path.join("plots", "win_regimes.png")

SIDE_TITLES = {
    "tree": "Tree planner wins",
    "sampler": "Random sampler wins",
}
SIDE_BLURBS = {
    "tree": "The twenty configurations where the tree planner beat the sampler by the widest "
            "margin at the 100&times; budget - that is, after the sampler had been given a "
            "hundred times the tree planner's own runtime to do better.",
    "sampler": "The twenty configurations where the sampler beat the tree planner by the widest "
               "margin at the 100&times; budget. These are the cases worth reading closely: a "
               "heuristic beating the search means the search left something on the table.",
}

PRETTY_SWEEP = {
    "automaton_states": "Automaton states, $|S|$ [-]",
    "number_robots": "Number of robots",
    "transition_system_regions": "Transition system regions",
    "average_capabilities": "Average capabilities",
    "robot_homogeneity": "Fleet homogeneity",
}

STYLE = """
:root {
  --ink: #16181d; --muted: #5d6470; --line: #d9dce3; --surface: #ffffff;
  --page: #f4f5f8; --tree: #c2501f; --sampler: #256abf; --warn: #9a3412;
}
* { box-sizing: border-box; }
body {
  margin: 0; padding: 0 24px 72px; background: var(--page); color: var(--ink);
  font-family: "Times New Roman", Times, Georgia, serif; font-size: 17px; line-height: 1.55;
}
.wrap { max-width: 1180px; margin: 0 auto; }
h1 { font-size: 34px; margin: 48px 0 8px; font-weight: 600; }
h2 { font-size: 26px; margin: 56px 0 6px; font-weight: 600; }
.lede, .blurb { color: var(--muted); max-width: 72ch; margin: 0 0 24px; }
figure { margin: 0 0 40px; background: var(--surface); border: 1px solid var(--line);
         border-radius: 10px; padding: 18px; }
figure img { width: 100%; height: auto; display: block; }
figcaption { color: var(--muted); font-size: 15px; margin-top: 12px; }
.card { background: var(--surface); border: 1px solid var(--line); border-radius: 10px;
        padding: 20px 22px; margin-bottom: 22px; }
.card header { display: flex; align-items: baseline; gap: 12px; flex-wrap: wrap;
               border-bottom: 1px solid var(--line); padding-bottom: 12px; margin-bottom: 14px; }
.rank { font-size: 22px; font-weight: 700; }
.rank.tree { color: var(--tree); }
.rank.sampler { color: var(--sampler); }
.sweep { font-size: 19px; }
.params { color: var(--muted); font-family: ui-monospace, Consolas, monospace; font-size: 14px; }
.figures { display: grid; grid-template-columns: 1fr 1fr; gap: 18px; }
.figures div { min-width: 0; }
.figures h3 { margin: 0 0 8px; font-size: 17px; font-weight: 600; }
.figures h3.tree { color: var(--tree); }
.figures h3.sampler { color: var(--sampler); }
.figures img { width: 100%; height: auto; border: 1px solid var(--line); border-radius: 6px;
               background: var(--surface); }
.figures a { text-decoration: none; }
.scale { color: var(--muted); font-size: 13px; margin-top: 6px; }
table.facts { border-collapse: collapse; width: 100%; margin-bottom: 16px; font-size: 15px; }
table.facts th, table.facts td { text-align: right; padding: 5px 10px; border-bottom: 1px solid var(--line); }
table.facts th:first-child, table.facts td:first-child { text-align: left; }
table.facts thead th { color: var(--muted); font-weight: 600; }
.flag { background: #fdf2ec; border-left: 4px solid var(--warn); color: var(--warn);
        padding: 10px 14px; margin-bottom: 14px; font-size: 15px; }
@media (max-width: 860px) { .figures { grid-template-columns: 1fr; } }
"""


def load_rendered():
    """Every replayed case, from whichever per-sweep files exist."""
    rows = []
    for path in sorted(glob.glob(os.path.join("data", "showcase_rendered_*.csv"))):
        with open(path, newline="") as f:
            rows.extend(csv.DictReader(f))
    return rows


def pretty_params(params):
    """`automaton_id=5;num_robots=16` as something readable."""
    parts = []
    for item in params.split(";"):
        if "=" not in item:
            continue
        name, value = item.split("=", 1)
        if "." in value:
            value = ("%g" % float(value))
        parts.append("%s = %s" % (name.replace("_", " "), value))
    return ", ".join(parts)


def number(text, digits=0):
    try:
        return ("%.*f" % (digits, float(text)))
    except (TypeError, ValueError):
        return html.escape(str(text))


def card(row):
    side = row["side"]
    flags = []
    if row.get("tree_reproduced") != "yes":
        flags.append(
            "The replayed tree makespan (%ss) does not match the %ss the study recorded. The "
            "tree planner is deterministic, so this configuration is not being rebuilt "
            "faithfully - do not quote this case." % (
                number(row["replay_tree_makespan"]), number(row["recorded_tree_makespan"])))
    if row.get("outcome_reproduced") != "yes":
        flags.append(
            "The replay did not reproduce the recorded outcome. The sampler is stochastic, so a "
            "single replay can land on the other side of the line; the study's six trials, not "
            "this drawing, are the evidence for the win.")

    facts = [
        ("Tree planner makespan", number(row["replay_tree_makespan"]) + " s",
         number(row["recorded_tree_makespan"]) + " s"),
        ("Sampler makespan", number(row["replay_sampler_makespan"]) + " s",
         number(row["recorded_sampler_makespan"]) + " s"),
        ("Model gap", number(row["replay_gap_pct"], 1) + " %",
         number(row["recorded_gap_pct"], 1) + " %"),
    ]

    pieces = ['<article class="card">']
    pieces.append(
        '<header><span class="rank %s">#%s</span>'
        '<span class="sweep">%s</span>'
        '<span class="params">%s</span></header>' % (
            side, html.escape(row["rank"]),
            html.escape(PRETTY_SWEEP.get(row["sweep"], row["sweep"])),
            html.escape(pretty_params(row["params"]))))

    for flag in flags:
        pieces.append('<p class="flag">%s</p>' % flag)

    pieces.append('<table class="facts"><thead><tr><th></th>'
                  '<th>This replay</th><th>Study (median of %s trials)</th></tr></thead><tbody>'
                  % html.escape(row["trials"]))
    for label, replayed, recorded in facts:
        pieces.append("<tr><td>%s</td><td>%s</td><td>%s</td></tr>" % (label, replayed, recorded))
    pieces.append('<tr><td>Sampler budget</td><td>%s s (%s&times; the tree planner)</td>'
                  '<td>won %s of %s trials</td></tr>' % (
                      number(row["budget_seconds"], 2), number(row["budget_multiplier"]),
                      html.escape(row["trials_won"]), html.escape(row["trials"])))
    pieces.append("</tbody></table>")

    pieces.append('<div class="figures">')
    for planner, image in (("tree", row["tree_image"]), ("sampler", row["sampler_image"])):
        label = "Tree planner - optimal path" if planner == "tree" \
            else "Random sampler - cheapest lasso"
        pieces.append(
            '<div><h3 class="%s">%s</h3>'
            '<a href="images/%s" target="_blank" rel="noopener">'
            '<img src="images/%s" alt="%s plan" loading="lazy"></a>'
            '<p class="scale">Click to open full size</p></div>' % (
                planner, label, html.escape(image), html.escape(image), planner))
    pieces.append("</div></article>")
    return "\n".join(pieces)


def main():
    rows = load_rendered()
    if not rows:
        raise SystemExit("No replayed cases found. Run the replay-* make targets first.")

    images = os.path.join(OUT_DIR, "images")
    os.makedirs(images, exist_ok=True)

    # Copied rather than linked, so the directory survives being moved or zipped
    copied, missing = 0, []
    for row in rows:
        for name in (row["tree_image"], row["sampler_image"]):
            source = os.path.join(IMAGE_DIR, name)
            if os.path.exists(source):
                shutil.copyfile(source, os.path.join(images, name))
                copied += 1
            else:
                missing.append(name)

    figure_html = ""
    if os.path.exists(REGIMES_FIGURE):
        shutil.copyfile(REGIMES_FIGURE, os.path.join(OUT_DIR, "win_regimes.png"))
        figure_html = (
            '<figure><img src="win_regimes.png" alt="Where each planner wins">'
            '<figcaption>Every run in the budget study. Team size is what separates the two '
            'planners: the sampler takes about a third of the three- and six-robot runs and '
            'essentially none above twelve. The ringed points are the forty configurations drawn '
            'below.</figcaption></figure>')

    parts = ['<!doctype html><html lang="en"><head><meta charset="utf-8">',
             '<meta name="viewport" content="width=device-width, initial-scale=1">',
             "<title>Winning plans, side by side</title>",
             "<style>%s</style></head><body><div class=\"wrap\">" % STYLE,
             "<h1>Winning plans, side by side</h1>",
             '<p class="lede">The budget study records makespans and discards the planners, so '
             'these configurations were re-planned with both planners and both plans drawn. A '
             'win counts only when it clears both tie thresholds: more than 1% and more than 10 '
             'seconds. The tree planner is deterministic, so its replay reproduces the recorded '
             'makespan exactly; the sampler is not, so of several replays the one closest to the '
             'study&rsquo;s median is the one shown, labelled with its own measured makespan.</p>',
             figure_html]

    for side in ("tree", "sampler"):
        chunk = sorted([r for r in rows if r["side"] == side], key=lambda r: int(r["rank"]))
        if not chunk:
            continue
        parts.append("<h2>%s</h2>" % SIDE_TITLES[side])
        parts.append('<p class="blurb">%s</p>' % SIDE_BLURBS[side])
        parts.extend(card(row) for row in chunk)

    parts.append("</div></body></html>")

    index = os.path.join(OUT_DIR, "index.html")
    with open(index, "w", encoding="utf-8") as f:
        f.write("\n".join(parts))

    for side in ("tree", "sampler"):
        print("%-8s %d cases" % (side, sum(1 for r in rows if r["side"] == side)))
    flagged = [r for r in rows if r.get("tree_reproduced") != "yes"]
    if flagged:
        print("\n%d cases did not reproduce the recorded tree makespan:" % len(flagged))
        for row in flagged:
            print("  %s #%s  %s  %s" % (row["side"], row["rank"], row["sweep"], row["params"]))
    unmatched = [r for r in rows if r.get("outcome_reproduced") != "yes"]
    if unmatched:
        print("\n%d replays landed on the other side of the tie rule:" % len(unmatched))
        for row in unmatched:
            print("  %s #%s  %s  %s" % (row["side"], row["rank"], row["sweep"], row["params"]))
    if missing:
        print("\n%d drawings are missing: %s" % (len(missing), ", ".join(missing[:6])))
    print("\nCopied %d images. Wrote %s" % (copied, index))


if __name__ == "__main__":
    main()
