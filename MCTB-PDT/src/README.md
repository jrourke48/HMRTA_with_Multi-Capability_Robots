# src/: C-IIRTS and the planning library

## Purpose

This folder is the planning library everything else links against. The top-level files here are
the thesis's main contribution:

- **`TaskAllocationAlgorithms`**: the Capability-based Intensive Inter-Task Relationship Tree
  Search (**C-IIRTS**, thesis §3.5–3.6, Algorithms 1–5)
- **`AlgorithmMetrics`**: everything measured about one planner run
- **`TestRunManager`**: collects runs from a parameter sweep and writes the CSVs

The subfolders hold the planner's inputs and data structures. Each has its own README:

| Folder | Contents |
|---|---|
| [`Environment/`](Environment/README.md) | Transition system ↔ grid world mapping, D* Lite, raylib visualiser |
| [`LTLFormula/`](LTLFormula/README.md) | CaLTL^T specification: LTL string + task propositions with capabilities and batch values |
| [`MultiRobotSystem/`](MultiRobotSystem/README.md) | Robots, capabilities, timing model |
| [`Tree/`](Tree/README.md) | The TB-PDT: `Tree_Node`, `PlanningDecisionTree` |
| [`RandomSamplingAlgo/`](RandomSamplingAlgo/README.md) | PRRAH, the sampling baseline |

The Büchi automaton, transition system and product automaton classes live outside `MCTB-PDT/`, in
[`Automatons/`](../../Automatons/README.md).

## Files

Headers are in [`include/`](../include/); sources are here.

| File | Role |
|---|---|
| `TaskAllocationAlgorithms.h` / `.cpp` | C-IIRTS: tree construction, the three inter-task searches, greedy coalition allocation, boundary rules, Graphviz export |
| `AlgorithmMetrics.h` / `.cpp` | Independent variables, tree-size metrics, solution quality, timers, trial averaging, CSV/JSON export |
| `TestRunManager.h` / `.cpp` | One sweep's runs → per-configuration CSVs, `combined_long.csv`, `statistics.csv`, `summary_report.txt` |

## How C-IIRTS works

C-IIRTS grows a [TB-PDT](Tree/README.md) breadth-first over transitions of the Büchi automaton.
Every child node is one task served by one coalition. Boundary rules stop the tree from
re-expanding states it has already covered. When the queue is empty, the cheapest completed
accepting run is the plan.

### Algorithm 1: `intensiveInterTaskRelationshipTreeSearch(nba, env, mrs)`

1. Reset the robots to their start positions. Record the independent variables. Start the timer.
2. Create the root: the NBA's initial state, the TS initial region, an empty allocation, all
   clocks at 0, the robots' start positions, batch 0 and stage `PRE`.
3. Pop the next node `d` from a FIFO queue.
4. For every NBA state `s'`, every conjunction on the edge `d.s → s'`, and every AP `p` in that
   conjunction:
   - create a child with state `s'`, region `region(p)` and batch `batch(p)`
   - fill in its coalition, clocks, positions and stage with **US, CS or ES**, chosen by
     `GetCorrectSearchAlgorithm(batch(p))` (below)
5. Mark `d` as traversed and apply the boundary rules to its children (`pruneSubtree`). Insert
   the survivors under `d` and push them on the queue.
6. When the queue is empty, take `getOptimalFrontierNode(nba->isFinite())`. Report the makespan
   from that node's **parent** (see [Tree](Tree/README.md#frontier-and-optimal-leaf)). Stop the
   timer.

### Choosing the search: batch values

`GetCorrectSearchAlgorithm` keeps one list of batch values seen so far, shared across the tree:

| Child's batch `b` | Condition | Search |
|---|---|---|
| `0`, or neither `b` nor `−b` seen yet | (records `b`) | **US**: Unrelated-Task Search, Algorithm 2 |
| `b ≠ 0` | `b` already seen | **CS**: Compatible-Task Search, Algorithm 3 |
| `b ≠ 0` | only `−b` seen | **ES**: Exclusive-Task Search, Algorithm 4 |

All three share the timing step (thesis §3.5.2):

- Compute every robot's arrival at the region centre:
  `t_n + floor(‖p_n − centre‖₂) / v`.
- Sort the arrivals in ascending order.
- After a coalition is chosen, set every member's clock to the **latest** arrival in the coalition
  (`updateAllocatedRobotsToMaxTime`), because the task is not done until the whole team is there.
- Park the members on the cells around the centre (`placeAllocatedRobotsAtAdjacentCells`: N, E,
  S, W, then diagonals).

- **US** runs the greedy allocator over all robots.
- **CS** reuses the coalition already assigned to batch `b` (`getAllocationfromBatchValue`) and
  synchronises it. If none is found in the tree yet, it falls back to the greedy allocator.
- **ES** removes every robot assigned to the opposite batch from the candidate order, then runs the
  greedy allocator on the rest.

### Algorithm 5: greedy coalition, `getTaskAllocation`

Walk the robots in order of arrival time. Take a robot only if it supplies at least one required
capability not yet covered. Stop when every required capability is covered. Return the coalition
and the latest arrival in it. If the whole team cannot cover the requirement, it throws
`std::runtime_error("Failed to satisfy all required capabilities ...")`.

Early arrivals are preferred, and a robot that adds nothing new is skipped. This is a
single-allocation greedy: one coalition per node, never revisited. That is why adding
capabilities can occasionally *increase* the makespan, and why thesis §6.5.2 proposes keeping
several allocations per node.

### Boundary rules (thesis Definition 5) as implemented in `pruneSubtree`

| Rule | Thesis | Code |
|---|---|---|
| 1 | A node at `oth` (infinite NBA) or `tra` (finite NBA) is not expanded further | Such nodes go straight into the planning tree as completed leaves and are counted in `nodes_satisfying_ltl`. They are not queued. |
| 2 | Within a mission stage, an automaton state already traversed is not sampled again | One visited set per stage, shared across the **whole tree** and never cleared. The first node to reach `(s, Prog)` survives, and later ones are pruned. Because the queue is FIFO, "first" means fewest steps, not lowest cost. |
| 3 | Of two nodes with the same `(s, Prog)`, keep the lower-cost one | Implemented (cost = **sum** of robot times), but **unreachable**. Rule 2 runs first and has already removed every second node with the same `(s, Prog)`, so no group Rule 3 sees has more than one member. |

The practical effect is that C-IIRTS keeps the *shallowest* node per `(s, Prog)`, not the
cheapest. See [`CONTINUING.md`](../../CONTINUING.md#known-defects).

### Cost

The node cost is `J(d) = max_i T_i`. The plan's makespan is `J = T_pre + T_suf` (thesis Eq. 3.1):
the slowest robot's clock when the suffix cycle first closes. That is the `SUF` node, the parent
of the `OTH` leaf.

## Interface

```cpp
// TaskAllocationAlgorithms.h
TaskAllocationAlgorithms(BuchiAutomaton* nba, Environment* env, MultiRobotSystem* mrs);
PlanningDecisionTree* intensiveInterTaskRelationshipTreeSearch(BuchiAutomaton* nba,
                                                               Environment* env,
                                                               MultiRobotSystem* mrs);
PlanningDecisionTree* getPlanningTree() const;
PlanningDecisionTree* getTraversedTree() const;
AlgorithmMetrics& getMetrics();
void resetMetrics();
void visualizeTree(const std::string& filename) const;         // DOT + PNG of the whole tree
void visualizeOptimalPath(const std::string& filename) const;  // DOT + PNG of the chosen plan

// Algorithms 2-5, public so the tests can call them directly
void unrelatedTaskSearch (Tree_Node* newNode, Node* TSState, Tree_Node* currentNode, uint16_t apId);
void compatibleTaskSearch(Tree_Node* newNode, Node* TSState, Tree_Node* currentNode, uint16_t apId);
void exclusiveTaskSearch (Tree_Node* newNode, Node* TSState, Tree_Node* currentNode, uint16_t apId);
std::pair<std::vector<bool>, uint16_t> getTaskAllocation(const std::vector<Robot*>& robots,
        const std::vector<bool>& requiredCapabilities,
        const std::vector<std::pair<uint16_t, uint16_t>>& sortedTimes);
std::vector<Tree_Node*> pruneSubtree(PlanningDecisionTree* subtree);
SearchAlgorithmSelector GetCorrectSearchAlgorithm(int8_t batchValue);   // US, CS or ES

// AlgorithmMetrics.h
const IndependentVariables&     getIndependentVariables() const;   // |S|, |E|, |AP|, n, capabilities, regions, ...
const SubtreeEfficiencyMetrics& getSubtreeEfficiency() const;      // nodes planned/traversed/pruned, sampler stats
const SolutionQualityMetrics&   getSolutionQuality() const;        // tree/product/sampler makespans, utilisation
double total_computation_time_ms;                                  // public field: the C-IIRTS runtime
static AlgorithmMetrics mean(const std::vector<AlgorithmMetrics>& trials);
void exportToCSV(const std::string& filename) const;
void exportToJSON(const std::string& filename) const;
void printSummary() const;

// TestRunManager.h
TestRunManager(TestCategory category, const std::string& data_dir = "./test_results");
void storeRun(const AlgorithmMetrics& metrics, const std::map<std::string, std::string>& parameters,
              const std::string& independent_variable, int trial_number = 1, const std::string& notes = "");
void exportByConfiguration(const std::string& output_dir = "data", const std::string& independent_var = "automaton_id") const;
void exportCombinedCSV(const std::string& output_filename = "data/combined_long.csv") const;
void exportStatisticsToCSV(const std::string& output_filename) const;
void exportSummaryReport(const std::string& output_filename) const;
```

Minimal end-to-end use:

```cpp
BuchiAutomaton* nba = createTestInfiniteBuchiAutomaton1();          // see LTLFormula/README.md
TS* ts; GridWorld* grid; Environment* env; MultiRobotSystem* mrs;
createTestEnvironment6(ts, grid, env, mrs);                         // see Environment/README.md

TaskAllocationAlgorithms planner(nba, env, mrs);
PlanningDecisionTree* tree = planner.intensiveInterTaskRelationshipTreeSearch(nba, env, mrs);
std::cout << "makespan " << planner.getMetrics().getSolutionQuality().tree_makespan_seconds
          << " s in "    << planner.getMetrics().total_computation_time_ms << " ms\n";
planner.visualizeOptimalPath("output/plan");                        // needs output/ and Graphviz
```

## Connections

```
LTLFormula ──► BuchiAutomaton ─┐
TS + GridWorld ─► Environment ─┼──► TaskAllocationAlgorithms ──► PlanningDecisionTree ──► plan
MultiRobotSystem ──────────────┘          │                         (Tree_Node path)
                                          └──► AlgorithmMetrics ──► TestRunManager ──► CSVs
```

- **Uses:** everything in the table above, plus Spot through `BuchiAutomaton`.
- **Used by:** every app in [`apps/`](../apps/README.md), every sweep in
  [`organizedtests/`](../organizedtests/README.md), and the replay and export tools in
  [`budget_study/`](../budget_study/README.md).

## Testing

| Command (from `MCTB-PDT/`) | Exercises |
|---|---|
| `make run` | `apps/TestIntegration.cpp`: formula → automaton → planner, end to end |
| `make test-intertask` | Compatible, exclusive and unrelated batches end to end |
| `make test-multicap` | Coalitions of multi-capability robots (asks on stdin) |
| `make test-optimal-path` | Optimal-path extraction on finite and infinite specs (asks on stdin) |
| `make test-automaton-states` (etc.) | The planner across a whole parameter sweep; see [organizedtests](../organizedtests/README.md) |

The dedicated unit tests for this class (`apps/TestTaskAllocationAlgorithms.cpp`, 73 `assert`s)
are stale and no longer compile; see [apps](../apps/README.md). Rewriting them against the
interface below is the first thing to do before changing C-IIRTS.

## Known limitations

These are documented, not fixed, so the code still matches the thesis numbers. Details and fix
sketches are in [`CONTINUING.md`](../../CONTINUING.md#known-defects).

- Rule 3 never fires (above). Where it would, it compares the sum of times, not `J = max`.
- Batch tracking (`treebatchvals`, `getAllocationfromBatchValue`) is shared across the whole tree,
  not per branch.
- ES looks up the opposite batch as `abs(batch)`, and only the US path records batch values.
  When a `−b` task is planned before any `+b` task, later `+b` tasks exclude each other instead
  of the `−b` team (suspected from reading the code; see `CONTINUING.md` #4).
- The optimal leaf is ranked by its own `max(T)`, which includes the uncharged continuation step,
  while the reported makespan is its parent's.
- For a *finite* NBA the completed leaf is the `TRA` node that enters acceptance. Reading the
  makespan from its parent leaves out that last leg. Every thesis experiment uses infinite
  specifications, but check this before using finite ones.
- `num_inter_task_constraints` is set before the run (`0`) and overwritten afterwards with the
  number of distinct batch values seen.
- `optimality_gap_percent` treats the product automaton as the optimum, which it is not (see
  [Automatons](../../Automatons/README.md#known-limitations)). Read it as a difference, not a gap.
- Robots are parked on the cells *around* a region centre, while PRRAH and the product put them
  *on* the centre. Later legs can differ by about a second. The 10 s tie threshold of the
  comparison absorbs this.

## See also

- [`MCTB-PDT/README.md`](../README.md): architecture and every `make` target
- [`Tree/README.md`](Tree/README.md): the node layout and how the plan is read
- Thesis §3.5 (Algorithm 1 and Definition 5), §3.6 (Algorithm 5 and complexity), §4.4 (runtime results)
