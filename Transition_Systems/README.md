# Transition_Systems (legacy)

## Purpose

The first two transition-system designs written for this project, kept for history. They were
superseded by the `TS` class in [`Automatons/`](../Automatons/README.md), which shares one
`Node`/`Edge` representation with the Büchi and product automata.

**Nothing in the thesis results depends on this folder.** New work should use `Automatons/TS.h`.

## Files

| File | What it was |
|---|---|
| `GeneralTransitionSystem.h` / `.cpp` | Generic TS: `State` (one AP per state, keyed by `uint16_t`), `Transition` (edge with a cost), and `GeneralTransitionSystem` with `addState`, `addAdjecency`, initial states and transition costs |
| `GeneralTransitionSystem.cpp.impl` | An alternative, partial implementation of the same class. Not built. |
| `GridWorldTransitionSystem.h` / `.cpp` | A `width × height` grid world as a TS: `AtomicProposition`, hashable `State`s, `Action` moves, successor display, and export to Spot and DOT |

## How it is still wired in

These two classes are still compiled, though their code is never called:

- `GeneralTransitionSystem.cpp` is in `COMMON_SRCS` in [`MCTB-PDT/Makefile`](../MCTB-PDT/Makefile),
  so it is linked into every MCTB-PDT binary.
- Its header is `#include`d by `include/TaskAllocationAlgorithms.h` and
  `include/RandomSamplingAlgo/RandomSamplingTaskAllocation.h`, but no symbol from it is used.
- `GridWorldTransitionSystem.cpp` is compiled into `Automatons/TestingAutomaton` and was the basis
  of `Automatons/LTLtoBuchiAutomaton.cpp`. That demo no longer compiles (see the
  [Automatons README](../Automatons/README.md#known-limitations)).

Removing the two `#include`s and the `COMMON_SRCS` entry is a safe clean-up. It was left undone
so the build stays byte-for-byte the one that produced the thesis numbers.

## See also

- [`Automatons/README.md`](../Automatons/README.md): the `TS` class used today
- [`MCTB-PDT/src/Environment/README.md`](../MCTB-PDT/src/Environment/README.md): how a TS is paired with a grid world
