# LTLFormula

## Purpose

The mission specification, the third planner input (thesis §3.2). A specification is written in
**CaLTL^T** (thesis Definition 2): ordinary LTL whose atomic propositions are *task propositions*
(Definition 1). Each one carries:

- the region where the task is done
- the robot capabilities it needs
- a **batch value** giving its relationship to the other tasks

`LTLFormula` stores the LTL string, parsed by Spot, together with the list of
`BatchAtomicProposition`s. [`BuchiAutomaton`](../../../Automatons/README.md) then translates it
into the NBA that every planner searches.

## Files

Headers are in [`include/LTLFormula/`](../../include/LTLFormula/); sources are here.

| File | Role |
|---|---|
| `BatchAtomicProposition.h` / `.cpp` | One task proposition: ID, TS region, 13-bit capability vector, batch value |
| `LTLFormula.h` / `.cpp` | The `spot::formula` plus the vector of `BatchAtomicProposition`s, with lookups by AP ID |

`src/LTLFormula/BatchAtomicProposition.h` is a stale, byte-identical copy of the header in
`include/`. Nothing includes it.

## How it works

**Naming.** Atomic propositions are named `p<ID>` in the formula string and quoted for Spot, for
example `"p0"`. The number after `p` is the `apId` of a `BatchAtomicProposition`. When the Büchi
automaton is built, each edge label such as `"p0" & !"p2" | "p3"` is parsed by
`Edge::parseEdgeLabelToVector` into a list of conjunctions of positive AP IDs: `[[0], [3]]`.
Negated literals are dropped. Planners only ask which tasks an edge *requires*, not which ones it
forbids.

**Batch values** (thesis §3.4, after Definition 4):

| `batch` | Meaning | Search used by C-IIRTS |
|---|---|---|
| `0` | Unrelated: no constraint | Unrelated-Task Search (US, Algorithm 2) |
| `+b` and `+b` again | Compatible: may reuse the team already allocated to batch `+b` | Compatible-Task Search (CS, Algorithm 3) |
| `+b` and `−b` | Exclusive: may not use any robot allocated to the opposite sign | Exclusive-Task Search (ES, Algorithm 4) |

Different magnitudes (`+1` and `+2`) are unrelated.

**Capability vectors** have 13 entries, indexed by the
[`RobotCapability`](../MultiRobotSystem/README.md#capabilities) enum (thesis Table B.1). Entry `i`
is `true` when the task needs capability `i`. A coalition satisfies the task when the union of its
members' capabilities covers every `true` entry.

**Example.** This is automaton 1 of the sixteen thesis specifications, from
[`budget_study/configs_automaton_states.cpp`](../../budget_study/configs_automaton_states.cpp):

```cpp
std::string ltl = "(G(F(\"p0\")) & G(F(\"p2\")))";      // visit p0 and p2 infinitely often

std::vector<BatchAtomicProposition> aps;
//                          apId  region  capabilities (Ground=0 ... Payload=12)                 batch
aps.push_back(BatchAtomicProposition(0, 0, {true,false,false,false,false,true,false,false,false,false,false,false,false}, 0));
aps.push_back(BatchAtomicProposition(2, 2, {false,false,false,true,false,true,false,false,false,false,false,false,false}, 0));

static LTLFormula* formula = new LTLFormula(ltl, aps);   // must outlive the automaton
BuchiAutomaton* nba = new BuchiAutomaton(formula);
```

`p0` is done in region 0 and needs Ground + GPS. `p2` is done in region 2 and needs Camera + GPS.
Both have batch 0, so they are unrelated. Appendix B of the thesis lists all sixteen
specifications this way.

## Interface

```cpp
// BatchAtomicProposition.h
BatchAtomicProposition(uint16_t apId, uint16_t ap, const std::vector<bool>& capabilities, int8_t batch);
uint16_t getAPId() const;        // the N in "pN"
uint16_t getAP() const;          // TS region (state ID) where the task is done
int8_t   getBatch() const;
const std::vector<bool>& getCapabilities() const;
bool hasCapability(int cap) const;
std::string toString() const;

// LTLFormula.h
LTLFormula(std::string formulaStr, const std::vector<BatchAtomicProposition>& batchAPs);
spot::formula getSpotFormula() const;
std::string   getFormula() const;          // Spot's printing of the parsed formula
BatchAtomicProposition getBatchAP(uint16_t id) const;   // looks up by apId; throws if missing
uint16_t getTSState(uint16_t id) const;                 // region of AP `id`
int8_t   getBatchVal(uint16_t apId) const;
std::vector<bool> getRequiredCapabilities(uint16_t apId) const;
const std::vector<BatchAtomicProposition>& getBatchAtomicPropositions() const;
uint16_t getTotalRequiredCapabilities() const;        // sum of true entries over all APs
uint16_t getIndependentRequiredCapabilities() const;  // size of the union over all APs
void addBatchAtomicProposition(const BatchAtomicProposition& ap);
```

## Connections

- **Uses:** Spot (`spot::parse_infix_psl`).
- **Used by:** [`BuchiAutomaton`](../../../Automatons/README.md), which keeps a non-owning pointer;
  [C-IIRTS](../README.md) and [PRRAH](../RandomSamplingAlgo/README.md), which look up the region,
  capabilities and batch value of each AP on an edge; `AlgorithmMetrics`, which records the
  capability totals as independent variables.

## Testing

| Command (from `MCTB-PDT/`) | Exercises |
|---|---|
| `make run` | `apps/TestIntegration.cpp`: formula → Büchi automaton creation |
| `make test-intertask` | `apps/Inter_task_constraint_tests.cpp`: compatible, exclusive and unrelated batches |

## Known limitations

- **Spot parse errors are ignored.** The constructor calls `spot::parse_infix_psl`, which reports
  syntax errors in its result rather than throwing, and the result's error list is never checked.
  A malformed formula is silently replaced by whatever Spot recovered. Automata 5–7 of the thesis
  have unbalanced parentheses in their strings; see [`CONTINUING.md`](../../../CONTINUING.md#known-defects).
- `evaluate()`, `isValid()` and `buildTree()` are unimplemented stubs.
- `BuchiAutomaton` keeps a raw pointer to the formula. Create the `LTLFormula` with `new`, or as
  a `static`, so it outlives the automaton.
- AP IDs must be unique. Lookups return the first match.

## See also

- [`Automatons/README.md`](../../../Automatons/README.md): how the formula becomes an NBA
- [`MultiRobotSystem`](../MultiRobotSystem/README.md): the capability enum
- [`src/README.md`](../README.md): how C-IIRTS uses batch values
