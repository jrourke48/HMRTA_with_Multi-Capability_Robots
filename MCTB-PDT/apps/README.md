# apps/: unit tests, integration tests and demos

## Purpose

Small standalone programs that check each class and algorithm on hand-built examples, plus the
raylib visualisation used for thesis §4.6. They are development tools, not experiments. The
experiments that produced the thesis numbers are in [`organizedtests/`](../organizedtests/README.md)
and [`budget_study/`](../budget_study/README.md).

Every app is built by the [`MCTB-PDT/Makefile`](../Makefile) into `MCTB-PDT/Testing/` and run
from `MCTB-PDT/`.

## The apps

| Source | `make` target | Binary in `Testing/` | What it checks | Notes |
|---|---|---|---|---|
| `TestIntegration.cpp` | `run` | `TestIntegration` | Formula → Büchi automaton via Spot, environment region mapping, components wired together | Smoke test. Prints ✓ per step. |
| `TestTaskAllocationAlgorithms.cpp` | `test-tree` | `TestTaskAllocation` | C-IIRTS unit tests (73 `assert`s) | **Stale: does not compile.** Written against an older C-IIRTS API (about 40 calls to functions that no longer exist). Not built by `make all`. |
| `TreeBuildingTests.cpp` | `test-task` | `TreeBuildingTests` | One small tree built end to end from batch APs | **Stale: does not compile** (old `BatchAtomicProposition` and `unrelatedTaskSearch` signatures). Not built by `make all`. |
| `TestPlanningTreeComprehensive.cpp` | `test-planning-tree` | `TestPlanningTreeComprehensive` | `PlanningDecisionTree` / `Tree_Node`: insertion, frontier, paths, ID reassignment | 52 `assert`s |
| `Optimal_Path_Test.cpp` | `test-optimal-path` | `OptimalPathTest` | Optimal plan extraction on finite and infinite specifications; writes tree and plan drawings to `output/` | **Reads stdin:** `1` finite, `2` infinite, `3` both |
| `Inter_task_constraint_tests.cpp` | `test-intertask` | `InterTaskConstraintTests` | Compatible (`+b`/`+b`), exclusive (`+b`/`−b`) and unrelated tasks | **Opens a raylib window** per case |
| `Multi_Capability_Robot_Test.cpp` | `test-multicap` | `MultiCapabilityRobotTest` | Tasks needing several capabilities, coalition formation | **Reads stdin:** `1` finite, `2` infinite, `3` both |
| `Test_DStarGridWorld.cpp` | `test-dstar` | `Test_DStarGridWorld` | D* Lite: paths, obstacles, replanning, edge cases | Prints PASS/FAIL |
| `TestingSamplingTaskAllocation.cpp` | `test-sampling-task-alloc` | `TestSamplingTaskAllocation` | PRRAH: 9 tests, from construction to the time limit, then a demo plan | Seeds `srand(12345)`; prints `N passed, M failed`; exits 1 on failure |
| `VisualizationApp.cpp` | `vis` (`vis-only` just builds) | `Visualization` | Plans the warehouse specification of thesis Example 1 (batches 0, +1, −1, 0) and animates the robots' D* paths | **raylib window**; the visual simulation of thesis §4.6 |
| `TestMultiRobotSystem.cpp` | none | – | `Robot` / `MultiRobotSystem` unit tests (16 `assert`s) | Orphan: no make target |
| `TestPlanningTree.cpp` | none | – | An earlier, smaller version of the planning-tree tests (29 `assert`s) | Orphan: superseded by `TestPlanningTreeComprehensive.cpp` |

The two stale tests are kept because they show what the C-IIRTS internals looked like and what was
tested. Bringing them up to date with the current `TaskAllocationAlgorithms` interface would give
C-IIRTS proper unit tests again; see [`CONTINUING.md`](../../CONTINUING.md#known-defects). (Their
target names are also swapped: `test-tree` builds the task-allocation tests and `test-task` the
tree-building test.)

## Running them

```bash
cd MCTB-PDT
make all                         # every app except the raylib ones and the two stale tests
make test-planning-tree          # build-if-needed, then run one app
echo 3 | make test-optimal-path  # apps that ask a question can be fed on stdin
```

The fast, non-interactive checks that build without raylib:

```bash
make run test-planning-tree test-dstar test-sampling-task-alloc
```

**What "pass" looks like.** There is no common test framework.

- The `assert`-based apps abort with the failing line.
- The others print ✓ / ✗ (or PASS / FAIL) per check and exit non-zero on failure.

Read the output; a clean exit is not proof everything was checked.

## Requirements

- Spot (all apps), Graphviz `dot` (apps that write `.png` drawings) and an `output/` directory in
  `MCTB-PDT/` for those drawings.
- raylib and a display (WSLg on Windows 11) for `vis` and `test-intertask`. `OptimalPathTest`
  and `MultiCapabilityRobotTest` also **link** raylib through `gridvis.cpp`, even though they never
  open a window. None of the four is part of `make all`; build them by name.

## Adding a test app

1. Put `apps/MyTest.cpp` here. Include headers as `../include/...`, as the other apps do.
2. In the Makefile, add `MYTEST_BIN = $(OUT_DIR)/MyTest` and `MYTEST_SRC = apps/MyTest.cpp`, an
   object rule linking `$(COMMON_OBJS) $(TASK_ALLOC_OBJS)` (add `$(GRIDVIS_OBJ)` and
   `$(RAYLIB_FLAGS)` only if you draw), and a `test-mytest` run target. Add the binary to `all`
   (unless it needs raylib), the target to `.PHONY`, and the object to `ALL_OBJS` so `make clean`
   removes it.
3. The Makefile has Windows (CRLF) line endings and recipes need a leading **tab**. Edit it in an
   editor, not with a script; see [`CONTINUING.md`](../../CONTINUING.md#development-environment).

## See also

- [`MCTB-PDT/README.md`](../README.md): every make target
- [`src/README.md`](../src/README.md): the classes these apps test
