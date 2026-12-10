# RandomSamplingAlgo: PRRAH

## Purpose

The **Pseudo-Random Robot Allocation Heuristic** (PRRAH, thesis §3.7.2, Algorithms 7–9) is one of
the two baselines C-IIRTS is compared against. It is used for instances too large for the exact
product automaton.

Like C-IIRTS, it searches the Büchi automaton directly rather than the joint robot state space.
Unlike C-IIRTS, it is **anytime**: it keeps drawing random accepting runs, each with a random
feasible team allocation, and keeps the cheapest one found until its budget runs out. It uses the
same timing and synchronisation model as C-IIRTS, so the two makespans are directly comparable.

## Files

Headers are in [`include/RandomSamplingAlgo/`](../../include/RandomSamplingAlgo/); sources are here.

| File | Role |
|---|---|
| `RandomSamplingTaskAllocation.h` / `.cpp` | The planner: NBA pruning, path sampling, team assignment, timing, result |
| `RandomNode.h` / `.cpp` | `Random_Node`: one step of a sampled run, in a singly linked list (thesis §3.7.2.1) |

## How it works

`run()` does the following:

1. **Reset.** Calls `resetRobotPositions()` and snapshots the start positions, so every sample
   starts from the same configuration.
2. **Prune the NBA** (`pruneInfeasibleNBAPaths`). It deep-copies the NBA and deletes every edge
   none of whose conjunctions can be staffed. An edge survives if, for at least one conjunction of
   APs on its label, the team can be split into **disjoint** coalitions, one per AP, each covering
   that AP's capabilities. Every edge left can therefore always be allocated later.
3. **Sample until the budget is spent.** The budget is a time limit in seconds, measured with
   `clock()`, or an iteration cap.
   - *Finite NBA* (`runFinitePathPlanner`): for each accepting state, draw a target length in
     `[shortest, |S|]` and build a random path from the initial state to it.
   - *Infinite NBA* (`runInfinitePathPlanner`): for each accepting state that lies on a cycle,
     build a random **prefix** (initial → accepting), then a random **suffix** cycle
     (accepting → same accepting). The suffix continues from the robot clocks and positions where
     the prefix ended. A run that starts on an accepting state still has to complete a first loop.
4. **Publish** the cheapest `prefix.makespan + suffix.makespan` over all accepting states as
   `getOptimalMakespan()`.

**Building one path** (`buildRandomPath`, Algorithm 8):

- At each step it chooses uniformly among the successors that can still reach the goal in the
  remaining length (`minDistance`, cached per state pair).
- It draws a random feasible allocation for that edge (`getRandomFeasibleTaskAllocation`).
- `applyStep` sends each team to its AP's region and charges **every** member the latest arrival
  in that team, because the task is not done until the whole team is present. This is the same
  rule as C-IIRTS's `updateAllocatedRobotsToMaxTime`.
- It abandons the path as soon as its running makespan can no longer beat the incumbent.

**Makespan telescoping.** Each segment reports only its *own* contribution: the increase in the
slowest robot's clock over the segment. The prefix and suffix figures therefore add up to the
slowest robot's finish time at the end of the cycle, which is the same `J = T_pre + T_suf` that
C-IIRTS reports.

**Disjoint coalition assignment** (`assignTeamsToConjunction`, Algorithm 7):

- First, a cheap count test: for every capability, at least as many robots must carry it as
  there are APs asking for it.
- Then the robot order is randomly permuted, and a recursive backtracking search assigns robots,
  always branching on the hardest remaining requirement.

The search is exhaustive under that order: it returns `false` only when no assignment exists. The
random order varies which feasible assignment is found first.

**Difference from C-IIRTS.** PRRAH serves a whole conjunction (`"p1" & "p3"`) in one step with
disjoint teams. C-IIRTS creates one tree child per AP. PRRAH also ignores batch values: there are
no compatible or exclusive constraints in the sampler.

## Interface

```cpp
// Budget by time (seconds) or by iteration count. Note the overload: an integer literal picks
// the iteration constructor, a double picks the time limit.
RandomSamplingTaskAllocation(BuchiAutomaton* nba, Environment* env, MultiRobotSystem* mrs, double timeLimit);
RandomSamplingTaskAllocation(BuchiAutomaton* nba, Environment* env, MultiRobotSystem* mrs, uint16_t maxIterations);

void run();
uint16_t getOptimalMakespan() const;
const std::vector<Random_Node*>& getOptimalPath() const;
const std::map<uint16_t, std::pair<TaskAllocPath, TaskAllocPath>>& getAllPaths() const;  // accepting state -> (prefix, suffix)
uint16_t getIterations() const;          // saturates at 65,535
double   getComputationTime() const;     // seconds of CPU time spent sampling
BuchiAutomaton* getPrunedNBA() const;
void visualizeOptimalPath(const std::string& filename) const;   // DOT, plus PNG if Graphviz is installed

// Building blocks, public for testing
void pruneInfeasibleNBAPaths();
uint16_t minDistance(Node* srcNode, Node* goalNode);
TaskAllocPath buildRandomPath(BuchiAutomaton* searchNBA, Node* srcNode, Node* goalNode,
                              uint16_t targetLength, bool hasBound, uint16_t makespanBound,
                              const std::vector<uint16_t>& startTimes = {},
                              const std::vector<Point>& startPositions = {});
std::pair<std::vector<std::vector<uint8_t>>, std::vector<uint16_t>>
     getRandomFeasibleTaskAllocation(Node* curNode, Node* newNode);
bool assignTeamsToConjunction(const std::vector<uint16_t>& apSet,
                              std::vector<std::vector<uint8_t>>& robotsByAP) const;
void applyStep(const std::vector<uint16_t>& apSet, const std::vector<std::vector<uint8_t>>& teams,
               std::vector<uint16_t>& times, std::vector<Point>& positions) const;
```

How the budget study calls it ([`budget_study/budget_common.cpp`](../../budget_study/budget_common.cpp)):

```cpp
for (double multiplier : {5.0, 20.0, 40.0, 70.0, 100.0}) {
    double seconds = multiplier * tree.computation_time_ms / 1000.0;   // the sweep's recorded tree runtime
    if (seconds < 0.01) seconds = 0.01;                                 // floor for microsecond-fast trees
    RandomSamplingTaskAllocation sampler(buchi, env, mrs, seconds);     // must stay a double
    sampler.run();
    uint16_t makespan = sampler.getOptimalMakespan();
}
```

## Connections

- **Uses:** [`BuchiAutomaton`](../../../Automatons/README.md), [`Environment`](../Environment/README.md)
  (region centres), [`MultiRobotSystem`](../MultiRobotSystem/README.md) (capabilities and travel
  time), [`LTLFormula`](../LTLFormula/README.md) (AP region and capability lookups).
- **Used by:** [`budget_study/`](../../budget_study/README.md), the only place PRRAH numbers in the
  thesis come from; `Automatons/TestingAutomaton.cpp`; `apps/TestingSamplingTaskAllocation.cpp`.

## Testing

| Command (from `MCTB-PDT/`) | Exercises |
|---|---|
| `make test-sampling-task-alloc` | `apps/TestingSamplingTaskAllocation.cpp`: constructors, pruning, min-length path, team assignment, path building, finite and infinite planners, an accepting initial state, time-limit stop |
| `make budget-automaton-states` (etc.) | The planner at five budgets over a whole sweep; see [budget_study](../../budget_study/README.md) |

## Known limitations

- **Unseeded `std::rand()`.** The planner never calls `srand`, and neither do the sweep or
  budget-study binaries, so every study starts from the C library's default seed. (The unit-test
  app seeds with `12345`. `Automatons/TestingAutomaton.cpp` seeds with `time(0)`, so its runs do
  not repeat.) Rerunning a whole study binary reproduces its numbers exactly. Rerunning part of a
  study, or the same configurations in another order, does not, because the trials are consecutive
  draws from one stream (thesis Appendix C.4.4). To get independent trials, seed once per process
  with a recorded seed. Changing this changes the thesis numbers.
- The budget is CPU time (`clock()`), not wall-clock time. These are the same for this
  single-threaded code on an idle machine, but not under load.
- Robot IDs are assumed to be `1..n` in insertion order: `getRobot(i + 1)` is the robot at
  position `i`. See [MultiRobotSystem](../MultiRobotSystem/README.md#known-limitations).
- `getMinLengthPath` builds an actual path but is only used by tests. The planners use
  `minDistance`.
- Batch values (compatible and exclusive constraints) are not enforced, so comparisons against
  C-IIRTS are on the unrelated-task semantics only.

## See also

- [`budget_study/README.md`](../../budget_study/README.md): how PRRAH was evaluated
- [`src/README.md`](../README.md): C-IIRTS, the planner it is compared against
- Thesis §4.5.2: PRRAH solution quality results
