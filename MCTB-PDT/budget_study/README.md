# budget_study/: C-IIRTS vs PRRAH under a stated search budget

## Purpose

PRRAH is an *anytime* planner: give it more time and its plan can only get better. A single
number for it therefore means nothing without its budget. This study runs PRRAH at **five
budgets** (5×, 20×, 40×, 70× and 100× the time C-IIRTS took on the same configuration), six
trials each, over every configuration of five sweeps:

> 384 configurations × 5 budgets × 6 trials = **11,520 runs** (about 6.7 hours of sampler time)

It is the source of the PRRAH results in thesis §4.5.2 (Tables 4.6–4.8), Tables 5.1–5.2 in
Chapter 5, and the protocol in Appendix C.4.3.

**C-IIRTS is never re-run here.** Its runtime and makespan are read from the sweep CSVs in
[`organizedtests/`](../organizedtests/README.md). Every budget is therefore tied to exactly the
tree numbers plotted in the sweep figures. For the same reason the sweeps must exist before this
study can run.

## Files

| File | Role |
|---|---|
| `budget_common.h` / `.cpp` | Shared driver: read a sweep's tree records, run PRRAH at each budget and trial, write rows |
| `budget_<sweep>.cpp` (×5) | One `main` per sweep: build each configuration, hand it to the driver |
| `configs_<sweep>.cpp` (×5) | The sweeps' environment and automaton factories, copied verbatim by `extract_configs.py` |
| `replay_common.h` / `.cpp`, `replay_<sweep>.cpp` (×5) | The *showcase*: re-plan selected configurations with both planners and draw both plans |
| `export_plans.cpp` | `make export-plans`: the plan C-IIRTS returns for each of the 16 specifications → `organizedtests/comparison/appendix_c_plans.csv` |
| `recompute_product.cpp` | `make recompute-product`: rebuild the four solvable product automata and print their makespans |
| `plot_budget_study.py` | **The core analysis**: loads every CSV, defines the tie rule, draws the main figures, writes `gap_by_budget.tex` and `outcome_by_study.tex` |
| `plot_distributions.py` | ECDF, ridgeline and tie-corridor views of the model gap |
| `plot_iteration_scaling.py` | How many allocations PRRAH evaluates, against each variable |
| `outcome_margins.py` | Not just how often each planner wins, but by how much → `outcome_margins.tex` |
| `win_rate_by_team_size.py`, `win_rate_by_automaton.py`, `win_rate_by_capability_ratio.py` | Win rate cut by team size, automaton size, and capability supply/demand |
| `select_showcase.py` | Picks the 20 most lopsided wins for each planner → `data/showcase_targets.csv` |
| `plot_win_regimes.py`, `build_showcase.py` | The aggregate regime figure, and `showcase/index.html` collecting the replayed plans |
| `extract_configs.py` | Regenerates `configs_*.cpp` from the sweep sources |

## How it works

For each sweep, the `Budget<Sweep>` binary does the following:

1. Load that sweep's tree records (runtime in ms, makespan) from `organizedtests/<sweep>/data/`.
2. Rebuild each configuration with the **same factory** the sweep used (`configs_<sweep>.cpp`).
3. For each multiplier `m`, set the budget to `max(0.01 s, m × tree runtime)`. Run PRRAH
   `--trials` times and append one row per trial to `data/<sweep>.csv`.

A row holds the sweep, the configuration key (e.g. `automaton_id, num_robots`),
`budget_multiplier`, `trial`, `sampler_makespan`, `sampler_time_s`, `sampler_iterations`,
`sampler_memory_MB`, `tree_makespan` and `tree_time_ms`.

**The comparison** (`plot_budget_study.py`):

```
model_gap = 100 × (sampler_makespan − tree_makespan) / tree_makespan     # > 0: sampler worse
```

It is called a *model* gap because neither planner is a proven optimum.

**Tie rule.** A run is a **win** for one planner only if the makespans differ by **at least 1%
and at least 10 s**. Failing either threshold makes it a **tie**. The thresholds are defined
once, as `TIE_PERCENT` and `TIE_SECONDS` in `plot_budget_study.py`, and every table and figure
uses that definition through `plot_budget_study.load()`.

## Running it

The sweeps must already have been run (or use the committed sweep CSVs). Then, from `MCTB-PDT/`:

```bash
make budget-study BUDGET_TRIALS=6                # all five sweeps, as in the thesis (about 7 h)
make budget-number-robots BUDGET_TRIALS=6        # or one sweep at a time
make budget-number-robots BUDGET_TRIALS=2 BUDGET_APPEND=--append   # add trials to an existing CSV
```

> **The Makefile's default is `BUDGET_TRIALS=1`**, which is a quick functional check, not the
> thesis protocol. Without `BUDGET_APPEND=--append` each run **overwrites** `data/<sweep>.csv`.

Then the analysis, from `MCTB-PDT/budget_study/` with WSL's `python3`:

```bash
python3 plot_budget_study.py          # main figures + gap_by_budget.tex + outcome_by_study.tex
python3 plot_distributions.py
python3 plot_iteration_scaling.py
python3 outcome_margins.py
python3 win_rate_by_team_size.py
python3 win_rate_by_automaton.py
python3 win_rate_by_capability_ratio.py
```

Finally, join the 100× results back into the sweep CSVs:
`python3 ../organizedtests/scripts/merge_external_data.py`.

**Reproducibility.** PRRAH uses unseeded `rand()`. Rerunning a whole `Budget<Sweep>` binary
reproduces its CSV exactly. Rerunning part of one, or changing the configuration order, does not
(thesis Appendix C.4.4).

## Tables and figures

| Thesis | File | Produced by |
|---|---|---|
| Table 4.6: model gap vs budget | `comparison/gap_by_budget.tex` | `plot_budget_study.py` |
| Table 4.7: how often each planner wins, and by how much | `comparison/outcome_margins.tex` | `outcome_margins.py` |
| Table 4.8: wins by study | `comparison/outcome_by_study.tex` | `plot_budget_study.py` |
| Table 5.1: configurations never lost | `organizedtests/comparison/never_outperformed.tex` | maintained by hand |
| Table 5.2: wins by team size | `comparison/win_rate_by_team_size.tex` | `win_rate_by_team_size.py` |
| Further cuts (team transition, small vs large, by automaton, capability tertiles) | `comparison/win_rate_*.tex` | the matching `win_rate_by_*.py` |

The summary figures are committed in [`plots/`](plots/), so they can be viewed on GitHub without
running anything:

| Figure | What it shows |
|---|---|
| [`makespan_comparison.png`](plots/makespan_comparison.png) | Sampler vs tree makespan for every run, coloured by winner |
| [`model_gap_by_budget.png`](plots/model_gap_by_budget.png) | **Headline**: the gap distribution at each budget, pooled over all studies |
| [`model_gap_grid.png`](plots/model_gap_grid.png) | The same, one panel per study |
| [`sampler_gap_by_budget.png`](plots/sampler_gap_by_budget.png) | How much PRRAH wins by, when it genuinely wins, per budget |
| [`sampler_gap_by_study.png`](plots/sampler_gap_by_study.png), [`tree_gap_by_study.png`](plots/tree_gap_by_study.png) | How much each planner wins by, per study (mirror images) |
| [`sampler_advantage.png`](plots/sampler_advantage.png), [`sampler_win_rate.png`](plots/sampler_win_rate.png) | Where and how often each planner wins: study × budget tiles |
| [`win_regimes.png`](plots/win_regimes.png) | The aggregate regime picture: which planner wins where |
| [`win_rate_vs_structure.png`](plots/win_rate_vs_structure.png) | Win rate against structural measures of the specification |
| [`gap_ecdf.png`](plots/gap_ecdf.png), [`gap_ridgeline.png`](plots/gap_ridgeline.png), [`tie_corridor.png`](plots/tie_corridor.png) | The full gap distribution and the tie band |
| [`outcome_bands.png`](plots/outcome_bands.png) | Margin distribution of wins and losses |
| [`iteration_effort.png`](plots/iteration_effort.png), [`iterations_by_budget.png`](plots/iterations_by_budget.png) | How many samples PRRAH drew |

### Showcase: looking at individual plans

The study keeps makespans, not plans. To see *why* a planner won, the showcase rebuilds selected
configurations and draws both plans side by side:

```bash
cd MCTB-PDT/budget_study && python3 select_showcase.py   # -> data/showcase_targets.csv (committed)
cd .. && make showcase                                   # replay all five sweeps, then build the page
# open MCTB-PDT/budget_study/showcase/index.html
```

This takes about five minutes and needs Graphviz. The drawings (`plots/showcase/`) and the page
(`showcase/`) are about 54 MB, so they are not committed. The replays check themselves:

- C-IIRTS must reproduce its recorded makespan exactly, and any mismatch is recorded in
  `data/showcase_rendered_<sweep>.csv`.
- For PRRAH, the trial closest to the study median is drawn.

## Known limitations

- The configuration factories exist twice: in each `organizedtests/<sweep>/test_<sweep>.cpp`, and
  copied here. After changing a sweep factory, run `python3 extract_configs.py` or the two will
  silently plan different problems.
- The batch (inter-task constraint) sweep is not part of this study, because PRRAH does not
  enforce batch constraints.
- PRRAH's budget is CPU time (`clock()`); the budget figures assume an otherwise idle machine.

## See also

- [`src/RandomSamplingAlgo/README.md`](../src/RandomSamplingAlgo/README.md): the PRRAH algorithm
- [`organizedtests/README.md`](../organizedtests/README.md): the sweeps this study reads
- Thesis §4.2.5 (equivalence criterion), §4.5.2 (results), §5.1 (interpretation), Appendix C.4.3
