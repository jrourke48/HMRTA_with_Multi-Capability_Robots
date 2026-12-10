# Automatons: Büchi, transition-system and product automata

## Purpose

The automaton classes every planner in the repository uses, behind one polymorphic interface:

- **`BuchiAutomaton`**: the nondeterministic Büchi automaton (NBA) Spot builds from a CaLTL^T
  specification. C-IIRTS and PRRAH search it directly (thesis Definition 3).
- **`TS`**: the transition system of task regions inside every [`Environment`](../MCTB-PDT/src/Environment/README.md).
- **`ProductAutomaton`**: the **Pruned Product Automaton** (PPA, thesis §3.7.1, Algorithm 6). This
  is the classical baseline: the product of the NBA with every robot's copy of the TS, searched
  for a minimum-makespan accepting run.

This folder also holds the **product-scaling experiment** (`TestingAutomaton.cpp` and three
plotting scripts). It shows how the product grows with team size (thesis §4.5.1).

These classes replaced the early designs in [`Transition_Systems/`](../Transition_Systems/README.md).

## Files

| File | Role |
|---|---|
| `Edge_Node.h` | `Edge` (destination, label, parsed AP conjunctions, per-robot weights) and `Node` (ID, label, edges, product-state tuple) |
| `Automaton.h` | Abstract base: `nodeMap` of ID → `Node*`, state/edge counts, pure-virtual `add_Node` / `isAdjacent` |
| `BuchiAutomaton.h` / `.cpp` | LTL → Spot → degeneralised Büchi → parsed into `Node`/`Edge` |
| `TS.h` / `.cpp` | Region graph with initial states; can export itself to Spot |
| `ProductAutomaton.h` / `.cpp` | PPA construction and `OptimalAcceptingPath()` |
| `TarjansAlgorithm.cpp` | Iterative Tarjan SCC. **`#include`d into `ProductAutomaton.cpp`**, not compiled separately. |
| `TestingAutomaton.cpp` | Product-scaling experiment: 1–4 robots, product vs C-IIRTS vs PRRAH → `output/product_automaton_scaling.csv` |
| `plot_scaling.py`, `make_makespan_table.py`, `plot_config_space.py` | Figures and the table for that experiment |
| `LTLtoBuchiAutomaton.cpp` | Early demo built on the legacy `Transition_Systems` code. **Does not compile** (see below). |
| `Makefile`, `CMakeLists.txt` | Builds for the two programs above. `CMakeLists.txt` is stale. |
| `output/` | Committed DOT drawings and the scaling CSV |

## How it works

### Nodes, edges and labels

Every automaton is a map of `Node*` keyed by a `uint16_t` ID. Each node owns its outgoing `Edge`s.

- **NBA edges.** An edge label is a Boolean formula over APs, such as `"p0" & !"p2" | "p3"`.
  `Edge::parseEdgeLabelToVector` turns it into disjunctive normal form over *positive* APs:
  `[[0], [3]]`. Each inner vector is one conjunction of tasks that fires the edge. Negated literals
  are dropped; `true` gives `[[]]`.
- **Product edges.** A product edge also carries `weight`, one travel time per robot.
- **Product nodes.** A product node's label `"b,r1,r2,…"` is parsed into
  `productStates = (Büchi state, [region of each robot])`.

### `BuchiAutomaton(LTLFormula*)`

1. `spot::translator` translates the formula.
2. If the acceptance condition contains `Inf(`, the automaton is marked **infinite** (a lasso
   plan is needed); otherwise it is **finite**. All sixteen thesis specifications are infinite.
3. `spot::degeneralize` reduces it to a single acceptance set.
4. Spot prints it as Graphviz DOT, and `parseBuchiFromDot` reads that DOT back into nodes and
   edges. `I -> n` gives the initial state and `peripheries=2` marks an accepting state.

`getTrueAPs(src, dst)` returns the AP conjunctions of every edge `src → dst`. That is the call
C-IIRTS makes for each candidate transition. `visualize(prefix)` writes `prefix.dot` and
`prefix.png`.

### `ProductAutomaton(env, mrs, nba)`: construction

- **Size guard.** If `|S_B| · (⅚·|Q|)^n > 65,535`, it prints a message and returns an empty
  automaton. Node IDs are `uint16_t`.
- **Joint states.** These are all `|Q|^n` region assignments of the `n` robots. A joint transition
  moves any non-empty subset of robots simultaneously, each to some *other* region. TS adjacency
  is **not** enforced: a robot may go to any region, paying the straight-line travel time between
  centres. This matches the other two planners.
- **Labels.** An AP is true at a joint state when some robot is in its region. While parsing,
  an edge survives only if the robots in each required region together cover that AP's
  capabilities (the "pruned" in PPA).
- **Composition.** Spot composes the joint TS with the NBA, and the result is parsed back like the
  Büchi automaton.
- **Weights.** `getEdgeWeight` gives each robot's travel time between region centres, using the
  same Euclidean model as the other planners.
- **Synchronisation.** Robots that arrive in the same region on one step are all charged the
  latest arrival among them. This matches the other planners, so the product costs the same kind
  of plan they are allowed to produce.

### `OptimalAcceptingPath()`

This is a **label-setting search**. Each label holds a node, every robot's finish time, and a
parent label. A node keeps every label that no other label at that node *dominates* (no later for
every robot). Labels are expanded in order of makespan.

1. **Prefix.** Find the cheapest path from the initial state, taking at least one transition, to
   an accepting state that lies on a cycle (Tarjan SCC).
2. **Cycle.** From that accepting state, find the cheapest cycle back to *the same* state,
   continuing the robots' clocks from step 1.
3. **Display node.** Append one more step for the printout. **Its cost is not charged.** The lasso
   is complete at the end of step 2, mirroring C-IIRTS, which reads its makespan from the optimal
   leaf's parent. (Charging it was a bug, fixed before the final thesis data; see the
   [archive notes](../MCTB-PDT/organizedtests/README.md#the-product-automaton-archive).)

It returns `(path of product-state IDs, makespan)`.

**It is not an exact optimum.** Steps 1 and 2 are *greedy*: step 1 commits to the accepting state
with the cheapest prefix, and only then is the cycle optimised from it. Minimising prefix and cycle
separately does not minimise their sum. On automaton 4 with three robots, the product returns
**892 s**, while C-IIRTS finds **727 s** and PRRAH **704 s**. So the product's figure is a
feasible-run cost, not a lower bound. The fix is to search prefix + cycle jointly over every
accepting state; see [`CONTINUING.md`](../CONTINUING.md#known-defects).

## Interface

```cpp
// Automaton.h (base)
Node* getNode(uint16_t nodeId) const;
const std::map<uint16_t, Node*>& getNodes() const;
uint32_t getNumStates() const;  uint32_t getNumEdges() const;

// BuchiAutomaton.h
BuchiAutomaton(LTLFormula* formula);                // formula is NOT owned; keep it alive
uint16_t getInitialState() const;
bool isAccepting(uint16_t stateId) const;
const std::vector<uint16_t>& getAcceptingStates() const;
bool isFinite() const;  bool isInfinite() const;
std::vector<std::vector<uint16_t>> getTrueAPs(uint16_t srcId, uint16_t dstId) const;
std::vector<std::string> getEdgeLabels(uint16_t srcId, uint16_t dstId) const;
LTLFormula* getLTLFormula();
spot::twa_graph_ptr getSpotAutomaton() const;
void visualize(const std::string& outputPrefix) const;  // DOT + PNG (needs Graphviz)

// TS.h
TS();
void add_Node(Node* node);   void removeNode(uint16_t nodeId);
void setInitial(uint16_t stateId);
const std::vector<uint16_t>& getInitialStates() const;
std::vector<uint16_t> getAdjacent(uint16_t nodeId) const;
bool isAdjacent(uint16_t srcId, uint16_t dstId) const;
spot::twa_graph_ptr toSpotAutomaton(spot::bdd_dict_ptr dict = nullptr) const;

// ProductAutomaton.h
ProductAutomaton(const Environment& env, const MultiRobotSystem& mrs, const BuchiAutomaton& buchiAutomaton);
std::tuple<std::vector<uint16_t>, uint32_t> OptimalAcceptingPath();   // (path, makespan)
const std::vector<uint16_t>& getAcceptingStates() const;
std::string getStateMapping(uint16_t productState) const;             // "b,r1,r2,..."
std::vector<uint16_t> getEdgeWeight(Node* srcNode, Node* dstNode) const;
```

```cpp
ProductAutomaton product(*env, *mrs, *nba);
if (product.getNumStates() > 0) {
    auto [path, makespan] = product.OptimalAcceptingPath();
}
```

## Running the product-scaling experiment

This experiment builds the product for 1 → 4 robots on one specification. It also runs C-IIRTS
and PRRAH on the same problems, and records size, time and makespan. From `Automatons/` in WSL:

```bash
make TestingAutomaton                 # -> output/TestingAutomaton.exe
./output/TestingAutomaton.exe         # -> output/product_automaton_scaling.csv (committed copy)
python3 plot_scaling.py               # -> output/product_scaling_{size,time,linear}.png
python3 make_makespan_table.py        # -> output/product_makespan_comparison.tex
python3 plot_config_space.py          # |Q|^n growth of the joint configuration space
```

The four-robot product is slow and memory-hungry. The program flushes the CSV after each team
size, so a crash keeps the earlier rows. `TestingAutomaton` seeds with `srand(time(0))`, so its PRRAH
columns change from run to run.

The four product-vs-planner configurations in thesis Tables 4.4–4.5 come from a different place:
the `organizedtests` sweeps, frozen in `comparison/product_archive.csv` and reproduced by
`make recompute-product` in `MCTB-PDT/`.

## Testing

| Command | Exercises |
|---|---|
| `make run` (in `MCTB-PDT/`) | `BuchiAutomaton` from a formula, `TS` inside an `Environment` |
| `make recompute-product` (in `MCTB-PDT/`) | `ProductAutomaton` end to end on the four solvable thesis configurations; prints 278, 813, 1314, 892 |
| `make TestingAutomaton` (here) | Product scaling with 1–4 robots |

## Known limitations

- **`OptimalAcceptingPath` is greedy across prefix and cycle**: not optimal (above).
- **The product size limit is 65,535 states** (`uint16_t` IDs), checked by a heuristic estimate.
  Beyond about four robots on six regions the product is refused.
- **The Automatons `Makefile` is half stale.**
  - The default target `LTLtoBuchiAutomaton` fails: it includes
    `Transition_Systems/GridWorldTransitionSystem.h` without `-I..`.
  - `GlobalState`, `ParsingandPrintingLTL`, `RelablingFormulas` and `TestingEquivalance` refer to
    sources that no longer exist.
  - The include and library paths name a Windows Spot 2.14.4 install. WSL ignores them and links
    the system Spot (2.15.1); see thesis Appendix C.2.
  - Only `TestingAutomaton` is maintained. `CMakeLists.txt` is likewise stale.
- Spot output is round-tripped through DOT text. A Spot release that changes its DOT layout could
  break `parseBuchiFromDot`, so check the parsed state count against Spot's after upgrading.
- `TarjansAlgorithm.cpp` is textually included into `ProductAutomaton.cpp`. Do not add it to a
  build as its own translation unit (duplicate symbols).

## See also

- [`MCTB-PDT/src/README.md`](../MCTB-PDT/src/README.md): C-IIRTS, which searches the NBA directly
- [`MCTB-PDT/src/LTLFormula/README.md`](../MCTB-PDT/src/LTLFormula/README.md): how specifications are written
- [`Transition_Systems/README.md`](../Transition_Systems/README.md): the earlier design these replaced
- Thesis §2.5 (automata-based planning), §3.7.1 (PPA), §4.5.1 (scalability)
