# organizedtests/: the parameter sweeps

## Purpose

The experiments behind thesis Chapter 4. Each sweep varies **one** independent variable while
holding the others fixed (thesis §4.2, Table 4.1 and Table C.2). It records C-IIRTS's makespan,
runtime and tree size for every configuration. Six sweeps × their levels = **448
configurations**.

The sweeps now run **only the tree planner (C-IIRTS)**. The two baselines are joined in afterwards:

- **PRRAH** numbers come from the [budget study](../budget_study/README.md), at the 100× budget,
  averaged over six trials.
- **Product automaton** numbers come from the frozen archive `comparison/product_archive.csv`.
  The product only ever solved four small configurations, and rebuilding it costs hours.

`scripts/merge_external_data.py` puts both back into the sweep CSVs, so every plot and table
reads one file per sweep.

## Layout

```
organizedtests/
├── tree_trials.h              shared: repeat the tree search N times, report mean and stddev
├── <sweep>/
│   ├── test_<sweep>.cpp       the sweep: configuration factories + loop + TestRunManager
│   ├── plot_<sweep>.py        that sweep's own figures → <sweep>/plots/
│   ├── data/                  results (tracked): one CSV per configuration group,
│   │                          combined_long.csv, statistics.csv, summary_report.txt
│   ├── plots/                 the per-sweep figures (tracked)
│   ├── output/                Graphviz drawings of automata and plans
│   └── <name>/metadata.txt    TestRunManager's category folder (bookkeeping only)
├── scripts/                   cross-sweep analysis: figures and LaTeX tables → comparison/
└── comparison/                thesis tables (*.tex, *.csv) and the product archive
```

## The six sweeps

Levels are read from the committed data. The workspace is 210 × 210 cells with 6 regions unless
noted. Robots start in a three-wide block in region 0 and draw capabilities from the pool Ground,
Camera, GPS, Gripper, Tool, Payload (thesis C.4.1–C.4.2).

| Sweep folder | `make` target | Varies | Held / crossed with | Configs |
|---|---|---|---|---|
| `automaton_states` | `test-automaton-states` | The 16 specifications, \|S\| = 3 … 256 | Teams of 3, 6, 15, 45; 1 capability per robot | 64 |
| `automaton_states_batch` | `test-automaton-states-batch` | Inter-task constraints: US, CS, ES, ES+CS batch layouts | The 16 specifications; 45 robots | 64 |
| `number_robots` | `test-number-robots` | Team size 3, 6, 12, 18, 24, 30, 36, 45 | Specifications 1–8 | 64 |
| `transition_system_regions` | `test-ts-regions` | Regions 6, 12, 18, 24, 30, 36, 38, 40 in a fixed **420 × 420** workspace | Specifications 1–8; 6 robots | 64 |
| `average_capabilities` | `test-average-capabilities` | Capabilities per robot 1 … 4 (steps of 0.5) | Specifications 1–6; teams of 6, 10, 16 | 126 |
| `robot_homogeneity` | `test-robot-homogeneity` | Capability overlap (independent / total capabilities) | Specifications 1–6; teams of 6, 10, 16 | 66 |

The batch sweep is the only one not compared against PRRAH. The budget study covers the other
five sweeps (384 configurations).

Each configuration runs C-IIRTS `TREE_TRIALS` times (default **6**; see `tree_trials.h`). C-IIRTS
is deterministic, so the trials differ only in runtime. The CSV records the mean runtime and its
standard deviation.

### What a result row holds

Every per-configuration CSV has the same columns: everything in
[`AlgorithmMetrics`](../src/README.md). These include:

- independent variables: `num_automaton_states`, `num_robots`, `num_ts_regions`,
  `avg_capabilities_per_robot`, `capability_homogeneity`, …
- tree size: `total_nodes_planning`, `total_nodes_traversed`, `total_nodes_pruned`
- the three planners' makespans and runtimes: `tree_*`, `product_*`, `random_sampling_*`

The `product_*` and `random_sampling_*` columns are empty until the merge step has run.
`combined_long.csv` has the same data reshaped to one row per (run, planner).

## Rerunning everything

The stages must run in this order (thesis Appendix C.3). The budget study sizes its budgets from
the tree runtimes the sweeps recorded, and the merge step joins the budget study back into the
sweep files.

```bash
cd MCTB-PDT
make all                                      # 1. build (needs Spot)

make test-automaton-states                    # 2. the sweeps (hours in total; tree only)
make test-automaton-states-batch
make test-number-robots
make test-ts-regions
make test-average-capabilities
make test-robot-homogeneity

make budget-study BUDGET_TRIALS=6             # 3. PRRAH at 5 budgets x 6 trials (about 7 h)

python3 organizedtests/scripts/merge_external_data.py   # 4. join sampler + product columns
```

- **Each sweep overwrites its `data/` folder.** The committed CSVs are the thesis data. Commit or
  copy them before rerunning.
- `make compare` runs all six sweeps and then `scripts/plot_model_comparison.py`.
- Set `TREE_TRIALS=1` in the environment for a quick functional run, for example
  `TREE_TRIALS=1 make test-number-robots`.
- The merge script is idempotent. Run it again after either input changes.
- The thesis text (Appendix C.3) gives the merge command as `python3 merge_external_data.py`. The
  script has since moved into `scripts/`, as shown above.

## Figures and tables

All Python runs from **`MCTB-PDT/organizedtests/`** and needs `numpy`, `scipy` and `matplotlib`
(see [`requirements.txt`](../../requirements.txt)). Use WSL's `python3`.

**Per-sweep figures** go to `<sweep>/plots/`:

```bash
cd MCTB-PDT/organizedtests/number_robots && python3 plot_number_robots.py
```

**Cross-sweep figures and tables** go to `comparison/`. Each script's docstring says what it
writes. The figures (`comparison/*.png`) are not tracked in git; regenerate them with:

```bash
cd MCTB-PDT/organizedtests
for s in scripts/plot_*.py; do python3 "$s"; done
```

| Thesis table | File in `comparison/` | Produced by |
|---|---|---|
| 4.3 Region resolution vs geometry and makespan | `region_geometry.tex` | `scripts/region_geometry_table.py` |
| 4.4 C-IIRTS cost vs the product automaton | `product_efficiency.tex` | `scripts/product_efficiency_table.py` |
| 4.5 Solution quality vs the product automaton | `product_makespan.tex` | `scripts/product_makespan_table.py` |
| 5.1 Configurations C-IIRTS never lost to PRRAH | `never_outperformed.tex` | **No script**: maintained by hand from the budget study |
| Appendix B, the whole Task Specifications chapter | `indexc.tex` | `scripts/appendix_c_specifications.py` |
| (supporting data) Plan C-IIRTS returns for each specification | `appendix_c_plans.csv` | `make export-plans` (in `MCTB-PDT/`) |
| (analysis) Makespan driver ranking | `makespan_drivers.{csv,tex}` | `scripts/makespan_drivers.py`, `scripts/write_driver_table.py` |

Tables 4.6–4.8 and 5.2 come from the budget study; see its
[README](../budget_study/README.md#tables-and-figures).

The `appendix_c_*` names predate the final appendix lettering. The task specifications are
Appendix **B** in the final thesis.

Other scripts in `scripts/`:

| Script | Role |
|---|---|
| `thesis_style.py` | Shared figure style (Times, print palette, no titles). Imported by the plotters. |
| `apply_thesis_style.py`, `apply_axis_labels.py` | One-off rewrites already applied to the plot scripts. Do not rerun. |
| `plot_3d_makespan.py` | 3-D makespan views per sweep, written to `<sweep>/Plots/` |
| `archive_product_data.py` | Froze the product columns into `product_archive.csv` (historical) |
| `refresh_product_archive.py` | Corrected the archive after the `OptimalAcceptingPath` fix, using `make recompute-product`; keeps `product_archive.csv.bak` |

## The product-automaton archive

`comparison/product_archive.csv` is the only copy of the product automaton's numbers. It has one
row per sweep configuration where a product build was attempted. Only automata 1–4 at three robots
were ever *solved*; elsewhere the product hit its 65,535-state limit or found no accepting run.

- The archived makespans are **after** the step-3 fix (see
  [Automatons](../../Automatons/README.md#optimalacceptingpath)).
  `make recompute-product` rebuilds those four configurations from scratch and prints 278, 813,
  1314 and 892 s for automata 1–4, matching the archive exactly.
- `product_archive.csv.bak` is the copy from before that fix, kept for comparison.

## Known limitations

- The product automaton is **not** an exact optimum: its prefix/cycle split is greedy, and on
  automaton 4 both approximate planners beat it. Report product differences as differences, not
  optimality gaps.
- Each sweep binary defines its own `createTestEnvironment*` and `createTestInfiniteBuchiAutomatonN`
  with incompatible signatures, so the sweeps cannot share one binary. `budget_study/configs_*.cpp`
  holds copies made by `budget_study/extract_configs.py`. Change a factory in **both** places, or
  rerun the extractor.
- The old `CMakeLists.txt` / `BUILD_AND_RUN.md` flow was removed: it referenced programs that no
  longer exist. Use the Makefile.

## See also

- [`budget_study/README.md`](../budget_study/README.md): the PRRAH comparison built on these sweeps
- [`MCTB-PDT/README.md`](../README.md): every make target
- Thesis §4.2 (design), §4.3 (makespan), §4.4 (runtime), §4.5.1 (product), Appendix C (reproducibility)
