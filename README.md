# Capability-Based Heterogeneous Multi-Robot Task Allocation

Code, data and analysis for the M.S. thesis *Capability-Based Heterogeneous Multi-Robot Task
Allocation* (John Francis Rourke V, California Polytechnic State University, San Luis Obispo,
2026). The thesis is in [`docs/thesis.pdf`](docs/thesis.pdf).

A team of robots, each with a different set of capabilities (camera, GPS, gripper, …), must carry
out a mission written in **linear temporal logic**. An example: "visit rooms 1–4 infinitely often;
room 3 needs a camera *and* a gripper; the robots serving room 2 may not also serve room 3." The
planner has to decide which robots form a team for each task, and in what order, so the mission
is satisfied with the smallest **makespan**.

The thesis extends the Intensive Inter-Task Relationship Tree Search (IIRTS) of
[Li et al. (2023)](https://doi.org/10.1109/LRA.2023.3290531) to multi-capability robots. The
result is **C-IIRTS**. It builds a decision tree over the transitions of the specification's Büchi
automaton and forms coalitions greedily, so it never constructs the joint state space of the
whole team. It is compared against two baselines implemented here:

- an exact-construction **product automaton** (PPA)
- an anytime **pseudo-random sampler** (PRRAH)

## How it works

![The C-IIRTS pipeline: an LTL formula becomes a Büchi automaton; together with the environment and the robot team it drives the decision tree, whose cheapest completed branch is the output plan](docs/images/c-iirts-pipeline.jpg)

1. Spot translates the LTL formula into a **Büchi automaton**.
2. The **environment** splits the workspace into task regions laid over a grid.
3. The **multi-robot system** lists each robot and its capabilities.
4. **C-IIRTS** grows a decision tree over the automaton's transitions. Each node assigns a
   coalition to one task and records every robot's clock. Node colours show the mission stage:
   prefix (pink), searching for the cycle (yellow), cycle closed (blue), complete (green). The
   red leaf is the cheapest completed run.
5. Tracing that leaf back to the root gives the **output plan**: which robots serve which region,
   in what order, and when.

![Four frames of a C-IIRTS plan executed in the raylib grid-world simulation: (a) all six robots start in TS0, (b) they funnel through the corridor doors, (c) the allocated groups converge on TS3 and TS4, (d) the final configuration after the 10-step plan](docs/images/visual-simulation.png)

The visual simulation (`make vis`, thesis §4.6) executes a plan on the grid. Each robot follows
a D* Lite path to its assigned region, and coalitions wait for their last member before moving
on.

## Results at a glance

Numbers are from the committed data, which the code here regenerates; thesis section in brackets.

- **Runtime scales with the specification, not the team.** C-IIRTS runtime grows roughly
  quadratically with the number of Büchi states and barely moves with team size or region count.
  The largest specification (256 states) plans in about a second (§4.4).
- **The product automaton stops being buildable at about four robots.** Where it can be built,
  C-IIRTS is about 500×–6,500× faster and explores 94–98% fewer states (Table 4.4).
- **On those four solvable configurations**, C-IIRTS's makespan matched or beat the product's on
  all four: 277 vs 278 s, 812 vs 813 s, 1,314 vs 1,314 s and 727 vs 892 s.
  - The product's 892 s on automaton 4 comes from a greedy prefix/cycle split in its search (see
    [`CONTINUING.md`](CONTINUING.md#known-defects)). PRRAH found 704 s there, so C-IIRTS is at
    least 3.2% above the optimum on that instance.
  - An optimality gap beyond these four cases is unknown.
- **Against PRRAH given 100× C-IIRTS's runtime**, C-IIRTS matched or beat it in **82.7%** of
  2,304 runs (§4.5.2; 11,520 runs over all five budgets).
  - PRRAH's wins are a small-team effect: 24–32% of runs with 3–6 robots, 10% at 10 robots, and
    under 3% beyond that (Table 5.2).

## Repository map

```
.
├── README.md                 you are here
├── CONTINUING.md             start here if you are picking the project up: gotchas, known defects, future work
├── docs/
│   ├── thesis.pdf            the thesis
│   ├── images/               figures used in this README
│   └── development_log.md    the author's working notes during development
├── MCTB-PDT/                 the main work: C-IIRTS, PRRAH, tests, experiments          → MCTB-PDT/README.md
│   ├── src/, include/        the planning library                                       → src/README.md
│   ├── apps/                 unit/integration tests and the raylib visual demo          → apps/README.md
│   ├── organizedtests/       six parameter sweeps (448 configurations) + analysis       → organizedtests/README.md
│   └── budget_study/         C-IIRTS vs PRRAH at five search budgets (11,520 runs)      → budget_study/README.md
├── Automatons/               Büchi, transition-system and product automata (PPA)        → Automatons/README.md
├── Transition_Systems/       first-generation transition systems, superseded (legacy)   → Transition_Systems/README.md
├── requirements.txt          Python packages for the analysis scripts
├── CITATION.cff, LICENSE
```

## Getting started

### 1. Toolchain

Everything was built and measured on **Ubuntu 24.04 under WSL2** (thesis Appendix C.2).

| Tool | Version used | Needed for |
|---|---|---|
| GCC | 13.3 (`-std=c++20`) | everything |
| [Spot](https://spot.lre.epita.fr/) | 2.15.1.dev, installed in `/usr/local` | everything (LTL → Büchi) |
| Graphviz | 2.43 | `.dot` → `.png` drawings |
| Python | 3.12 + `pip install -r requirements.txt` | figures and tables |
| [raylib](https://www.raylib.com/) | any recent 5.x | only the visual demo and three window-based test apps; `make all` does not need it |

Ubuntu packages, then Spot from source:

```bash
sudo apt update
sudo apt install -y build-essential git pkg-config graphviz python3-pip \
                    autoconf automake libtool flex bison libgmp-dev

git clone https://gitlab.lre.epita.fr/spot/spot.git && cd spot
autoreconf -vfi && ./configure --prefix=/usr/local --disable-python
make -j"$(nproc)" && sudo make install && sudo ldconfig
```

A Spot release tarball from the Spot website works the same way (`./configure && make && sudo
make install`). If you want the visual demo, build raylib by following its
[GNU/Linux instructions](https://github.com/raysan5/raylib/wiki/Working-on-GNU-Linux).

### 2. Build and check

```bash
git clone https://github.com/jrourke48/HMRTA_with_Multi-Capability_Robots.git
cd HMRTA_with_Multi-Capability_Robots/MCTB-PDT
make all                          # every binary except the raylib apps -> MCTB-PDT/Testing/
make run                          # integration smoke test: formula -> automaton -> planner
make test-planning-tree           # tree data-structure tests
make test-sampling-task-alloc     # PRRAH tests
make recompute-product            # rebuild the 4 solvable product automata: prints 278, 813, 1314, 892
```

### 3. Look at results without rerunning anything

All raw results are committed. The thesis figures can be regenerated from them in seconds:

```bash
pip install -r requirements.txt
cd MCTB-PDT/organizedtests/number_robots && python3 plot_number_robots.py    # -> plots/
cd ../../budget_study && python3 plot_budget_study.py                       # -> plots/, comparison/
```

The budget-study summary figures are already committed in
[`MCTB-PDT/budget_study/plots/`](MCTB-PDT/budget_study/plots/), and each sweep's figures are in
`MCTB-PDT/organizedtests/<sweep>/plots/`.

### 4. Rerun the experiments

Sweeps, then the budget study, then the merge. The order matters. See
[`MCTB-PDT/organizedtests/README.md`](MCTB-PDT/organizedtests/README.md#rerunning-everything).
Allow several hours for the sweeps and about seven for the budget study.

## Where to read next

| If you want to… | Read |
|---|---|
| Continue the research or fix something | [`CONTINUING.md`](CONTINUING.md) |
| Understand the algorithm in code | [`MCTB-PDT/src/README.md`](MCTB-PDT/src/README.md), then thesis §3.4–3.6 |
| Write a new specification, team or environment | [`LTLFormula`](MCTB-PDT/src/LTLFormula/README.md), [`MultiRobotSystem`](MCTB-PDT/src/MultiRobotSystem/README.md), [`Environment`](MCTB-PDT/src/Environment/README.md) |
| Know what every `make` target does | [`MCTB-PDT/README.md`](MCTB-PDT/README.md#every-make-target) |
| Reproduce a thesis table or figure | [`organizedtests`](MCTB-PDT/organizedtests/README.md#figures-and-tables), [`budget_study`](MCTB-PDT/budget_study/README.md#tables-and-figures) |

**Background.** The code assumes familiarity with:

- linear temporal logic
- Büchi automata, including lasso-shaped accepting runs
- transition systems and product automata

Thesis Chapter 2 covers these. C. Baier and J.-P. Katoen, *Principles of Model Checking* (MIT
Press, 2008) is the standard reference. The planner this work extends is L. Li, Z. Chen, H. Wang
and Z. Kan, "Fast task allocation of heterogeneous robots with temporal logic and inter-task
constraints," *IEEE RA-L* 8(8), 2023.

## Citing

Use [`CITATION.cff`](CITATION.cff) (GitHub shows a "Cite this repository" button), or:

> J. F. Rourke V, "Capability-Based Heterogeneous Multi-Robot Task Allocation," M.S. thesis,
> California Polytechnic State University, San Luis Obispo, CA, 2026.

## License

[MIT](LICENSE) © 2026 John Francis Rourke V
