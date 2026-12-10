# Continuing this work

A handoff guide for whoever picks this project up next. It covers:

- how to get productive in a day
- what will trip you up
- what is known to be wrong
- where each future-work item from thesis §6.5 would start in the code

The [README](README.md) says what the project is. This file says what you need to know to change
it.

## A first day

1. Read the thesis abstract, §3.4–3.6 (TB-PDT, C-IIRTS, greedy allocation) and §3.7 (the two
   baselines). Skim Chapter 4's figures. About two hours.
2. Build in WSL and run the quick checks in
   [README → Getting started](README.md#getting-started).
3. Read [`MCTB-PDT/src/README.md`](MCTB-PDT/src/README.md). Then step through
   `TaskAllocationAlgorithms::intensiveInterTaskRelationshipTreeSearch` in a debugger on the
   smallest problem: automaton 1 with three robots, from
   `budget_study/configs_automaton_states.cpp`.
4. Read [Known defects](#known-defects) below before trusting any number you produce.

## Development environment

The thesis numbers were produced on Windows 11 + **WSL2 Ubuntu 24.04**, GCC 13.3, Spot
2.15.1.dev, Graphviz 2.43 and Python 3.12 (thesis Table C.1). The repository lives on the Windows
side and is built from WSL through `/mnt/c/...`.

**Things that will bite you:**

| Gotcha | What to do |
|---|---|
| **Both Makefiles have Windows (CRLF) line endings** and recipes need a leading tab. On Windows, a script that reads and rewrites a file in text mode turns `\r\n` into `\r\r\n`, and `make` then fails with confusing errors. | Edit Makefiles in an editor. If you must script it, read and write in **binary** mode, and check with `file Makefile` afterwards. |
| `make all` fails without **raylib**: `vis`, `test-intertask`, `test-optimal-path` and `test-multicap` link it through `gridvis.cpp`. | Install raylib, or build only the targets you need. |
| `make test-all` (and `make test`) **runs all six sweeps** after the apps. That takes hours and overwrites the committed thesis data. | Run individual targets. See [`apps/README.md`](MCTB-PDT/apps/README.md#running-them). |
| `test-optimal-path` and `test-multicap` **wait for stdin**. `test-intertask` and `vis` open windows. | `echo 3 \| make test-optimal-path`; use WSLg for windows. |
| `make test-tree` and `make test-task` run each other's programs. | Check the table in [`apps/README.md`](MCTB-PDT/apps/README.md). |
| `make budget-*` defaults to `BUDGET_TRIALS=1` and **overwrites** `budget_study/data/<sweep>.csv`. | Thesis protocol: `make budget-study BUDGET_TRIALS=6`. Add trials with `BUDGET_APPEND=--append`. |
| `Automatons/Makefile` names a Windows Spot 2.14.4 path; WSL ignores it and links the system Spot. A different Spot version can produce different automata. | Check `ltl2tgba --version`. Compare state counts with thesis Table B.2 after any Spot upgrade. |
| `Automatons/`: plain `make` (the default `LTLtoBuchiAutomaton`) does not compile. | Use `make TestingAutomaton`. |
| Use **WSL's** `python3` for the analysis scripts. The Windows Python on the author's machine had no matplotlib. | `pip install -r requirements.txt` inside WSL. |
| Git on Windows is case-insensitive: the ignore rule `Plots/` also matches `plots/`. | Tracked figure folders are re-included explicitly in `.gitignore`. |
| `.gitignore` ignores **all** `*.csv`, `*.png`, `*.dot`, `data/` and `output/`, then re-includes the thesis data folder by folder. | A new results folder is invisible to git until you add a `!` exception. Check with `git status --ignored`. |
| `make clean` removes objects but only one binary. | `make clean && rm -f MCTB-PDT/Testing/[A-Z]*`. |

**Conventions the code relies on:**

- **Robot IDs are 1…n in insertion order.** C-IIRTS indexes robots by position; PRRAH and the
  product call `getRobot(i + 1)`.
- **AP names are `p<ID>`** in formula strings, and the ID must match a `BatchAtomicProposition`.
- **An `LTLFormula` must outlive its `BuchiAutomaton`.** The automaton keeps a raw pointer. The
  factories use `static`.
- **All three planners take travel time from `Robot::getTravelTime` / `getUpdatedTime`.** That is
  the one place to change the cost model.
- **No planner uses TS adjacency.** Robots move straight to the target region's centre. The TS
  edges only shape drawings.
- **Each sweep's configuration factories are duplicated** in `budget_study/configs_<sweep>.cpp`.
  After editing a sweep factory, run `budget_study/extract_configs.py`.

## Known defects

All of these are documented and **deliberately left unfixed**, so the code still reproduces the
thesis exactly. Fixing any of the first six will change thesis numbers. Do it on a branch, rerun
the affected experiments, and say so in anything you publish.

| # | Defect | Where | Effect | Suggested fix |
|---|---|---|---|---|
| 1 | **Product automaton prefix/cycle split is greedy.** Step 1 commits to the accepting state with the cheapest prefix; step 2 optimises the cycle only from it. | `Automatons/ProductAutomaton.cpp`, `OptimalAcceptingPath()` | Not an optimum. On automaton 4 (3 robots) the product returns 892 s; C-IIRTS finds 727 s and PRRAH 704 s. No optimality gap can be measured against it. | Run the cycle search from *every* reachable accepting state and minimise prefix + cycle jointly. Or search one label-setting pass over (state, phase) with phase ∈ {prefix, cycle}. |
| 2 | **Boundary Rule 3 is unreachable.** Rule 2 runs first and has already removed every second node with the same `(s, Prog)`. Rule 3 would also compare the *sum* of times, not `J = max`. | `TaskAllocationAlgorithms::pruneSubtree` | C-IIRTS keeps the *shallowest* node per `(s, Prog)` (FIFO order), not the cheapest. | Apply Rule 3 (with `getMaxTime()`) before marking states visited, or let Rule 2 replace a visited node when a cheaper one arrives. |
| 3 | **Batch bookkeeping is tree-global.** `treebatchvals` and `getAllocationfromBatchValue` (depth-first over the whole tree) ignore which branch a node is on. | `GetCorrectSearchAlgorithm`, `PlanningDecisionTree::getAllocationfromBatchValue` | A compatible task can inherit a team from a *different* candidate plan, and the US/CS/ES choice depends on what other branches saw. | Walk the current node's ancestors instead of the whole tree. |
| 4 | **Exclusive search looks up `abs(batch)`** as the opposite batch. *Suspected from reading; not yet confirmed by a test.* | `TaskAllocationAlgorithms::exclusiveTaskSearch`, `GetCorrectSearchAlgorithm` | Correct when the `+b` task is planned first. When the `−b` task comes first, every later `+b` task is routed to ES (only `−b` is ever recorded). It then looks up `abs(+b) = +b`, its *own* batch, and excludes the robots of earlier `+b` tasks (its compatible partners) instead of the `−b` team. | Look up `-currentBatch`, and record each batch value when first allocated, whichever search ran. Add a test where the `−b` task is reached first. |
| 5 | **The optimal leaf is chosen by the leaf's own cost, but the makespan is read from its parent.** | `PlanningDecisionTree::getOptimalFrontierNode` vs the end of `intensiveInterTaskRelationshipTreeSearch` | The uncharged continuation step can decide which plan is chosen. | Rank completed leaves by `getParent()->getMaxTime()`. |
| 6 | **PRRAH's `rand()` is never seeded.** | `RandomSamplingTaskAllocation.cpp`; the study `main`s | Whole-binary reruns reproduce exactly. Partial or reordered reruns do not, and the six trials are consecutive draws from one stream (thesis C.4.4). | Seed once per process from a recorded seed. Better, use one `std::mt19937` per sampler. |
| 7 | **Finite-NBA makespan omits the last leg.** For a finite NBA the completed leaf is the `TRA` node that enters acceptance, and the makespan is read from its parent. | same as 5 | Unused in the thesis (all specifications are infinite). | For finite NBAs, read the leaf itself. |
| 8 | **Spot parse errors are ignored.** Automata 5, 6 and 7 have unbalanced parentheses (20/19, 21/22, 23/24). | `LTLFormula` constructor (`spot::parse_infix_psl`, `pf.errors` unchecked); `configs_automaton_states.cpp` | The automata in the thesis are what Spot recovered from those strings. Correcting the strings changes automata 5–7. | Check `pf.format_errors(std::cerr)` and throw. Fix the strings only together with a rerun. |
| 9 | **Robots are parked differently.** C-IIRTS puts coalition members on the cells around a region centre; PRRAH and the product put them on it. | `placeAllocatedRobotsAtAdjacentCells` vs `applyStep` / product weights | About a second of difference per later leg, absorbed by the 10 s tie threshold. | Put C-IIRTS robots on the centre too, or move the other two. |
| 10 | `TestingAutomaton` seeds with `srand(time(0))`. | `Automatons/TestingAutomaton.cpp` | Its PRRAH columns don't repeat between runs. | Fixed seed. |

**Smaller things:**

- **Stale comments.** `Robot::getTravelTime` says "Manhattan" but the code is Euclidean.
  `Environment.h` says it wraps a `GeneralTransitionSystem`.
- **Dead code.**
  - `GeneralTransitionSystem.h` is included by `TaskAllocationAlgorithms.h` and
    `RandomSamplingTaskAllocation.h` but unused, and `GeneralTransitionSystem.cpp` is still linked
    into every binary.
  - `src/LTLFormula/BatchAtomicProposition.h` is an unused duplicate of the `include/` header.
  - `LTLFormula::evaluate/isValid/buildTree` are stubs.
- **Orphan test apps.** `apps/TestMultiRobotSystem.cpp` and `apps/TestPlanningTree.cpp` have no
  make target.
- **Stale Makefile targets.** Four targets in `Automatons/Makefile` refer to deleted sources, and
  `Automatons/CMakeLists.txt` is stale.
- **Metrics.** `AlgorithmMetrics::optimality_gap_percent` treats the product as optimal (see #1).
  `num_inter_task_constraints` is overwritten after the run with the number of distinct batch
  values seen.
- **Unscripted table.** `organizedtests/comparison/never_outperformed.tex` (thesis Table 5.1) has
  no generating script.

## Future work → where it starts in the code

From thesis §6.5:

| Thesis § | Idea | Start here |
|---|---|---|
| 6.5.1 | **Optimal reference** (e.g. MILP) beyond the four product-solvable cases | Add a planner beside `src/RandomSamplingAlgo/`, taking the same `(BuchiAutomaton*, Environment*, MultiRobotSystem*)`. Drive it with a copy of `budget_study/budget_common.cpp` so it reuses the exact sweep configurations. Fixing defect #1 first gives a cheap exact reference for ≤ 4 robots. |
| 6.5.2 | **Suffix-only (or suffix-first) objective** for infinite specs | Store each robot's clock at the first acceptance (the `TRA` node) so `T_pre` and `T_suf` are separable. Change the comparison in `getOptimalFrontierNode` (and Rule 3). Tree expansion is unaffected. |
| 6.5.2 | **Several allocations per node** | `getTaskAllocation` returns one greedy coalition. Return the k best (fewest robots, earliest finish, …) and create one child per coalition in the AP loop of `intensiveInterTaskRelationshipTreeSearch`. Expect the tree to grow by about k per level. |
| 6.5.2 | **Relax the boundary rules** | `pruneSubtree`. Fix defect #2 first, then try a dominance test on the time vector instead of a scalar cost (the product's label-setting search in `ProductAutomaton.cpp` already has one). |
| 6.5.3 | **Predict makespan before planning** | `organizedtests/scripts/plot_concurrency_model.py`, `plot_demand_index.py`, `makespan_drivers.py` hold the candidate predictors and the fits so far. |
| 6.5.4 | **Task durations, capability levels, obstacle-aware travel** | Travel: `Robot::getTravelTime` / `getUpdatedTime` (used by all three planners); `DStarGridWorldPlanner` already computes obstacle-aware paths. Task duration: add it where a coalition is synchronised (`updateAllocatedRobotsToMaxTime`, `RandomSamplingTaskAllocation::applyStep`, `ProductAutomaton` step synchronisation). Capability levels: `vector<bool>` → counts in `Robot` and `BatchAtomicProposition`, and the coverage test in `getTaskAllocation` / `assignTeamsToConjunction`. |
| 6.5.4 | **Energy / fair division** | Add per-robot energy to `Tree_Node` beside `times`. Charge it where times are updated. |
| 6.5.5 | **Replanning during execution** | `PlanningDecisionTree(Tree_Node*)` already builds a tree rooted at an existing node. Let `intensiveInterTaskRelationshipTreeSearch` start from a given node (current NBA state, robot clocks and positions) instead of the initial state. |
| 6.5.6 | **Fleet design studies** | Add a sweep: copy an `organizedtests/<sweep>/` folder and its Makefile target. Its `data/` is tracked automatically by the existing `.gitignore` exception. |

## Adding a new experiment

1. Copy `organizedtests/number_robots/` to `organizedtests/<new>/` and rename
   `test_number_robots.cpp`. Keep the factories in the `.cpp`; the sweeps cannot share one binary
   because the factory names collide.
2. Add a `test-<new>` target to `MCTB-PDT/Makefile` (copy an existing one, tabs and all).
3. Use `TestRunManager` as the existing sweeps do. You get `data/*.csv`, `combined_long.csv` and
   `statistics.csv` for free.
4. To compare against PRRAH, add `budget_<new>.cpp` and `configs_<new>.cpp` (via
   `extract_configs.py`) and a `budget-<new>` target, following the five existing ones.
5. Commit the results; `organizedtests/*/data/*.csv` is already re-included in `.gitignore`.

## Repository state at handoff

- The final thesis code and data are committed. Every table in Chapters 4–5 can be regenerated
  from the committed CSVs. `make export-plans` and `make recompute-product` reproduce
  `appendix_c_plans.csv` and the product archive exactly.
- **Not committed, regenerable:**
  - binaries (`MCTB-PDT/Testing/`)
  - the cross-sweep figures in `organizedtests/comparison/*.png`
    (`for s in scripts/plot_*.py; do python3 $s; done`)
  - the showcase plan renders (`make showcase`, about 54 MB)
- **Not in this repository:** the side projects that sat beside it during development (`dstar/`,
  `Learning_Spot/`, `Robotics_Research/`, a gnuplot checkout). They are ignored by `.gitignore`.
- The author's running notes from development are in
  [`docs/development_log.md`](docs/development_log.md).
