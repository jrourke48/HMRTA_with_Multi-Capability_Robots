# Tree: TB-PDT data structure

## Purpose

The **Task Batch Planning Decision Tree** (TB-PDT, thesis §3.4, Definition 4) is the data
structure C-IIRTS builds. Each node is one step of a candidate accepting run:

- the Büchi transition taken
- the task region served
- the coalition that served it
- every robot's clock and position afterwards

A root-to-leaf path is a complete plan. This folder holds only the data structure. The algorithm
that grows the tree is [`TaskAllocationAlgorithms`](../README.md).

## Files

Headers are in [`include/Tree/`](../../include/Tree/); sources are here.

| File | Role |
|---|---|
| `Tree_Node.h` / `.cpp` | One node `d_i` and the `TASK_PROGRESS` enum |
| `PlanningDecisionTree.h` / `.cpp` | Root, node count, frontier (leaves), insertion, optimal-leaf selection, path recovery |

## How it works

### A node is the tuple from Definition 4

| Thesis | `Tree_Node` member | Meaning |
|---|---|---|
| `s` | `automaton_state` (`Node*` into the NBA) | Büchi state reached |
| `q` | `ts_state` (`Node*` into the TS) | Region whose task enabled the transition |
| `V` | `robo_task_allocation` (`vector<bool>`, one per robot) | Coalition assigned to that task |
| `Par` | `ParentNode` | For backtracking the plan |
| `T` | `times` (`vector<uint16_t>`) | Each robot's estimated completion time so far |
| `P` | `robotPositions` (`vector<Point>`) | Each robot's position after this step |
| `Prog` | `prog` (`TASK_PROGRESS`) | Stage of the accepting run (below) |
| `bat` | `batch` (`int8_t`) | Batch value of the task (see [LTLFormula](../LTLFormula/README.md)) |

The node cost is `J(d) = max(T)`, returned by `getMaxTime()`.

### Mission stage: `TASK_PROGRESS`

An accepting run is a lasso: a prefix to an accepting state, then a cycle back to that state
(thesis §3.4.1, Figure 3.3).

```
PRE ──(enter accepting state)──► TRA ──(return to accepting state)──► SUF ──(any step)──► OTH
prefix                           searching for the cycle              cycle closed          run found
```

`TaskAllocationAlgorithms::updateNodeProgress` advances the stage. Entering an accepting state
moves one stage forward, a step out of `SUF` goes to `OTH`, and anything else keeps the parent's
stage. A **finite** NBA is complete at `TRA`. An **infinite** NBA is complete at `OTH`.

### Frontier and optimal leaf

The tree keeps its leaves in `frontierNodes`. Inserting a child removes its parent from the
frontier. After the search, `getOptimalFrontierNode(finite)` filters the frontier to completed
leaves (`TRA` if finite, `OTH` if infinite) and returns the one with the smallest `getMaxTime()`.
`getPathtoFrontierNode(leaf)` walks `Par` pointers back to the root and returns the plan.

**Where the makespan is read.** The `OTH` leaf is one step *past* the closed cycle: a continuation
the plan never has to execute. C-IIRTS therefore reports the makespan from the leaf's **parent**:
`leaf->getParent()->getMaxTime()` (`TaskAllocationAlgorithms.cpp`, end of
`intensiveInterTaskRelationshipTreeSearch`). This is `J = T_pre + T_suf` from thesis Eq. 3.1. The
product automaton does the same; see [Automatons](../../../Automatons/README.md).

### Batch lookup

`getAllocationfromBatchValue(b)` returns the allocation of the first node with batch `b` found by
a depth-first walk of the **whole tree**. The compatible and exclusive searches use it to find the
team already committed to a batch.

## Interface

```cpp
// Tree_Node.h
enum class TASK_PROGRESS { PRE, TRA, SUF, OTH };
Tree_Node(uint32_t id, Tree_Node* parent, Node* automatonState, Node* tsState,
          std::vector<bool> taskAllocation, std::vector<uint16_t> times,
          std::vector<Point> robotpositions, int8_t batch, TASK_PROGRESS prog);
Tree_Node(uint32_t id, Tree_Node* parent, Node* automatonState, Node* tsState, int8_t batch);
Tree_Node* getParent() const;            const std::vector<Tree_Node*>& getChildren() const;
Node* getAutomatonState() const;         Node* getTSState() const;
const std::vector<bool>& getRoboTaskAllocation() const;
bool isRobotAllocated(uint16_t robotIndex) const;
const std::vector<uint16_t>& getTimes() const;
const std::vector<Point>& getRobotPositions() const;
uint16_t getMaxTime() const;             // J(d)
uint16_t getSumOfTimes() const;          uint16_t getNumUtilizedRobots() const;
int8_t getBatch() const;                 TASK_PROGRESS getProgress() const;
static std::vector<std::pair<uint16_t, uint16_t>> getSortedTimes(const std::vector<uint16_t>& times);
                                         // (robotIndex, time) pairs, ascending by time

// PlanningDecisionTree.h
PlanningDecisionTree(Node* automatonState, Node* tsState, std::vector<bool> taskAllocation,
                     std::vector<uint16_t> times, std::vector<Point> robotPositions,
                     int8_t batch, Tree_Node::TASK_PROGRESS prog);     // creates the root
PlanningDecisionTree(Tree_Node* existingNode);                         // tree rooted at a node
Tree_Node* insertNode(Tree_Node* newNode);                             // assigns the ID
std::vector<Tree_Node*> insertNodes(Tree_Node* parentNode, const std::vector<Tree_Node*>& childrenNodes);
std::vector<Tree_Node*> getAllNodes() const;
const std::vector<Tree_Node*>& getFrontierNodes() const;
void removeFrontierNode(Tree_Node* node);
Tree_Node* getOptimalFrontierNode(bool finite_nba) const;
std::vector<Tree_Node*> getPathtoFrontierNode(Tree_Node* frontierNode);
std::vector<bool> getAllocationfromBatchValue(uint16_t batchValue) const;
long long getNumNodes() const;
void reassignNodeIds();                                                // BFS order, root = 0
```

Reading a plan after a run:

```cpp
TaskAllocationAlgorithms planner(nba, env, mrs);
PlanningDecisionTree* tree = planner.intensiveInterTaskRelationshipTreeSearch(nba, env, mrs);
Tree_Node* leaf = tree->getOptimalFrontierNode(nba->isFinite());
for (Tree_Node* step : tree->getPathtoFrontierNode(leaf))      // root first, leaf last
    std::cout << step->getAutomatonState()->getId() << " @ region "
              << step->getTSState()->getId() << " t=" << step->getMaxTime() << "\n";
double makespan = planner.getMetrics().getSolutionQuality().tree_makespan_seconds;
```

## Connections

- **Uses:** `Node` from [`Automatons/Edge_Node.h`](../../../Automatons/Edge_Node.h) for the NBA and
  TS states, and `Point`.
- **Used by:** [`TaskAllocationAlgorithms`](../README.md), which builds the tree; `gridvis`, which
  draws an optimal path; `budget_study/export_plans.cpp` and the replay drivers, which print or
  draw plans.

## Testing

| Command (from `MCTB-PDT/`) | Exercises |
|---|---|
| `make test-planning-tree` | `apps/TestPlanningTreeComprehensive.cpp`: construction, frontier, path recovery, ID reassignment (`assert`-based) |
| `make run` | `apps/TestIntegration.cpp`: a small end-to-end tree build |

## Known limitations

- `insertNode` overwrites the node's ID with the tree's running count. C-IIRTS inserts the same
  node into its planning tree, traversed tree and per-step subtree, so IDs are only meaningful
  after the final `reassignNodeIds()`.
- `getAllocationfromBatchValue` searches the whole tree, not the current branch. A compatible task
  can therefore inherit a team from a node on a different candidate plan. See
  [`CONTINUING.md`](../../../CONTINUING.md#known-defects).
- `getOptimalFrontierNode` ranks completed leaves by the leaf's own `getMaxTime()`, but the
  reported makespan is the parent's. The two can disagree when the continuation step differs
  between candidates.
- Times are `uint16_t` and node counts are `long long`. There is no memory cap on the tree.

## See also

- [`src/README.md`](../README.md): the C-IIRTS algorithm that grows this tree
- Thesis §3.4 and Figure 3.2 (the node layout)
