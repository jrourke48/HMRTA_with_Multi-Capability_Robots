# MCTB-PDT: Multi-Capability Task Batch Planning Decision Tree

## Purpose

The main body of the thesis work: the **C-IIRTS** planner, its inputs, the sampling baseline
PRRAH, every test program, and the experiments behind Chapters 4 and 5. The exact
product-automaton baseline and the automaton classes live next door, in
[`../Automatons`](../Automatons/README.md).

## How the pieces fit together

```
                 CaLTL^T specification                          Environment                 Robot team
      LTL string + task propositions (region,          transition system (regions)      robots, start positions,
      capabilities, batch value)                       + grid world (cells)              capability vectors
                 │                                                │                              │
            LTLFormula ── Spot ──► BuchiAutomaton (NBA)           Environment             MultiRobotSystem
            src/LTLFormula          Automatons/                   src/Environment         src/MultiRobotSystem
                 │                                                │                              │
                 └────────────────────────────┬───────────────────┴──────────────────────────────┘
                                              │
          ┌───────────────────────────────────┼─────────────────────────────────────────┐
          ▼                                   ▼                                         ▼
     C-IIRTS (the contribution)       PRRAH (sampling baseline)              PPA (exact-construction baseline)
     src/TaskAllocationAlgorithms     src/RandomSamplingAlgo                  Automatons/ProductAutomaton
     grows a TB-PDT (src/Tree)        random lassos + random teams            NBA × TS^n, label-setting search
          │                                   │                                         │
          └──────────────► plan (NBA transitions, regions, coalitions) + makespan ◄─────┘
                                              │
                    AlgorithmMetrics ──► TestRunManager ──► organizedtests/<sweep>/data/*.csv
                                                            budget_study/data/*.csv
                                              │
                                   Python scripts ──► figures and LaTeX tables in the thesis
```

All three planners share one cost model:

- a robot travels in a straight line to a region's centre, taking `floor(distance) / velocity`
  seconds
- every member of a coalition waits for the last to arrive
- the plan's makespan is the slowest robot's clock when the accepting cycle first closes:
  `J = T_pre + T_suf`

So their makespans are directly comparable.

## Folder layout

| Path | Contents | README |
|---|---|---|
| `include/` | All headers, mirroring `src/` | – |
| `src/` | C-IIRTS, metrics, run manager | [src/README.md](src/README.md) |
| `src/Environment/` | TS ↔ grid world, D* Lite, raylib visualiser | [README](src/Environment/README.md) |
| `src/LTLFormula/` | Specifications and task propositions | [README](src/LTLFormula/README.md) |
| `src/MultiRobotSystem/` | Robots, capabilities, timing | [README](src/MultiRobotSystem/README.md) |
| `src/Tree/` | The TB-PDT data structure | [README](src/Tree/README.md) |
| `src/RandomSamplingAlgo/` | PRRAH | [README](src/RandomSamplingAlgo/README.md) |
| `apps/` | Unit and integration tests, visual demo | [apps/README.md](apps/README.md) |
| `organizedtests/` | The six parameter sweeps (448 configurations), cross-sweep analysis | [organizedtests/README.md](organizedtests/README.md) |
| `budget_study/` | C-IIRTS vs PRRAH at five search budgets (11,520 runs), plan showcase | [budget_study/README.md](budget_study/README.md) |
| `Testing/` | **Build output.** Every binary lands here (git keeps only `.gitkeep`). | – |
| `output/` | Graphviz drawings written by the apps | – |
| `Makefile` | The only supported build | (below) |

## Building

Requirements (the versions the thesis used, Appendix C.2):

- Ubuntu 24.04 (WSL2 on Windows is fine), GCC 13 with `-std=c++20`
- [Spot](https://spot.lre.epita.fr/) 2.15, installed under `/usr/local` so `-lspot -lbddx` resolve
- Graphviz (`dot`) for drawings
- [raylib](https://www.raylib.com/), only for `vis`, `test-intertask`, `test-optimal-path` and
  `test-multicap`. `make all` does not build these four, so it works without raylib.
- Python 3.12 with `numpy`, `scipy` and `matplotlib` for the analysis scripts

```bash
cd MCTB-PDT
make all          # apps, sweeps, budget and replay binaries -> Testing/ (not the raylib apps)
make help         # short built-in summary (not complete; the table below is)
```

`make clean` removes object and dependency files and `Testing/TestIntegration`, but none of the
other binaries. For a truly clean build, run `make clean && rm -f Testing/[A-Z]*` and then
`make all`.

## Every `make` target

Run from `MCTB-PDT/`. Each target builds what it needs first.

**Apps** (details in [apps/README.md](apps/README.md))

| Target | Runs |
|---|---|
| `run` | `TestIntegration`: formula → NBA, environment, wiring |
| `test-tree` | `TestTaskAllocation`: **does not compile**; written against an older C-IIRTS API |
| `test-task` | `TreeBuildingTests`: **does not compile**, for the same reason |
| `test-planning-tree` | `TestPlanningTreeComprehensive` |
| `test-optimal-path` | `OptimalPathTest` (**reads stdin**: 1, 2 or 3) |
| `test-dstar` | `Test_DStarGridWorld` |
| `test-intertask` | `InterTaskConstraintTests` (**opens raylib windows**) |
| `test-multicap` | `MultiCapabilityRobotTest` (**reads stdin**) |
| `test-sampling-task-alloc` | `TestSamplingTaskAllocation` |
| `vis` / `vis-only` | Visual simulation (raylib) / build it only |
| `<name>-only` | Shortcut aliases, e.g. `tree-only` = `test-tree` |

**Experiments** (details in [organizedtests](organizedtests/README.md) and [budget_study](budget_study/README.md))

| Target | Does | Writes |
|---|---|---|
| `test-automaton-states` | Sweep: 16 specifications × teams 3/6/15/45 | `organizedtests/automaton_states/data/` |
| `test-automaton-states-batch` | Sweep: inter-task constraint layouts | `organizedtests/automaton_states_batch/data/` |
| `test-number-robots` | Sweep: team size 3–45 | `organizedtests/number_robots/data/` |
| `test-ts-regions` | Sweep: 6–40 regions | `organizedtests/transition_system_regions/data/` |
| `test-average-capabilities` | Sweep: 1–4 capabilities per robot | `organizedtests/average_capabilities/data/` |
| `test-robot-homogeneity` | Sweep: capability overlap | `organizedtests/robot_homogeneity/data/` |
| `compare` | All six sweeps, then `scripts/plot_model_comparison.py` | sweep data + comparison figures |
| `budget-<sweep>` | PRRAH budget study for one sweep (`automaton-states`, `number-robots`, `ts-regions`, `average-capabilities`, `robot-homogeneity`) | `budget_study/data/<sweep>.csv` |
| `budget-study` | All five | as above |
| `replay-<sweep>` / `showcase` | Re-plan and draw the showcase cases / all five, then build the page | `budget_study/plots/showcase/`, `showcase/index.html` |
| `export-plans` | The plan C-IIRTS returns for each of the 16 specifications | `organizedtests/comparison/appendix_c_plans.csv` |
| `recompute-product` | Rebuild the four solvable product automata, print their makespans | stdout |

**Variables:**

- `BUDGET_TRIALS=6` (default **1**): trials per budget. The thesis used 6.
- `BUDGET_APPEND=--append`: add to the budget CSVs instead of overwriting them.
- The environment variable `TREE_TRIALS` sets tree trials per sweep configuration (default 6).

**Housekeeping:** `clean`, `rebuild`, `help`

## Where to start reading the code

1. [`src/README.md`](src/README.md): the algorithm, mapped to functions.
2. `src/TaskAllocationAlgorithms.cpp`, `intensiveInterTaskRelationshipTreeSearch`: the main
   loop, about 200 lines.
3. `budget_study/configs_automaton_states.cpp`: a complete, real problem setup (environment, team
   and the 16 specifications) to copy from.
4. `apps/TestIntegration.cpp`: the smallest complete program that wires the inputs to the planner.

## See also

- [Top-level README](../README.md): results, quick start, citation
- [CONTINUING.md](../CONTINUING.md): known defects, environment gotchas, future work mapped to code
- [Automatons/README.md](../Automatons/README.md): NBA, TS and product automaton
