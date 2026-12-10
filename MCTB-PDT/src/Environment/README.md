# Environment

## Purpose

The environment is one of the planner's three inputs (thesis §3.2). It pairs two views of the
same workspace:

- a **transition system** (TS): a small graph of task *regions* (rooms, aisles), the level the
  planners reason over
- a **grid world**: a 2-D costmap of cells, the level robots physically move over

`Environment` holds both and the mapping between them. Each TS region is a rectangle of grid cells
with a centre point. Travel time is measured to that centre (thesis §3.5.2, `p_pos,i = L_m(q_i)`).

The folder also contains a D* Lite grid planner and the raylib visualiser used for the visual
simulation in thesis §4.6. Neither one is used by the planners themselves.

## Files

Headers are in [`include/Environment/`](../../include/Environment/); sources are here.

| File | Role |
|---|---|
| `Point.h` / `Point.cpp` | 2-D integer grid coordinate (`uint16_t x, y`) with arithmetic, comparison and **Euclidean** `distance()` |
| `GridWorld.h` / `GridWorld.cpp` | `width × height` costmap: `0` free, `1–254` traversal cost, `255` obstacle |
| `Environment.h` / `Environment.cpp` | Owns a `TS*` and a `GridWorld*`; maps TS state IDs ↔ grid rectangles |
| `DStarGridWorld.h` / `DStarGridWorld.cpp` | `DStarGridWorldPlanner`: D* Lite shortest paths and replanning on a `GridWorld` |
| `gridvis.h` / `gridvis.cpp` | raylib window that replays a plan; computes per-robot D* paths for drawing |

## How it works

- **Regions.** A TS state ID `q` is registered with `mapTSStateToGrid(q, center, width, height)`.
  `TSStateIdToGridCenter(q)` returns that centre. `gridToTSStateId(p)` scans the regions and
  returns the first one whose rectangle contains `p`.
- **Successors.** `getSuccessorStates(q)` reads the adjacency of the underlying
  [`TS`](../../../Automatons/README.md). The environment adds no edges of its own. **No planner
  uses TS adjacency.** C-IIRTS, PRRAH and the product automaton all send a robot straight from
  where it is to the target region's centre, whether or not the regions are adjacent. The TS edges
  only shape the drawings.
- **Travel model.** The planners do not path-plan on the grid. A robot's travel time is
  `floor(Euclidean distance) / velocity`, computed in
  [`Robot::getTravelTime`](../MultiRobotSystem/README.md). Obstacles in the `GridWorld` therefore
  do not affect any makespan in the thesis; they only affect the D* paths drawn by `gridvis`
  (thesis §6.5.4 names obstacle-aware travel as future work).
- **Visualisation.** `compute_dstar_paths` turns an optimal tree path into one D* path per robot.
  `visualize_environment` animates them in a raylib window and can save snapshots.

## Interface

```cpp
// Point.h
Point(uint16_t x, uint16_t y);
uint16_t getX() const;  uint16_t getY() const;
double distance(const Point& other) const;   // Euclidean
double distance() const;                     // from the origin

// GridWorld.h
GridWorld(uint16_t w, uint16_t h);
uint8_t getCost(const Point& point) const;
void setCost(const Point& point, uint8_t cost);
bool isObstacle(const Point& point) const;  bool isFree(const Point& point) const;
bool isInBounds(const Point& point) const;
void addObstacle(const Point& point);       void clearObstacle(const Point& point);
void clearAll();  void fillObstacles();

// Environment.h
Environment(TS* ts = nullptr, GridWorld* grid = nullptr);
TS* getTransitionSystem() const;            GridWorld* getGridWorld() const;
uint32_t getInitialState() const;           // first initial state of the TS, or 0
std::vector<uint32_t> getSuccessorStates(uint32_t stateId) const;
void  mapTSStateToGrid(uint32_t stateId, Point center, uint16_t width, uint16_t height);
Point TSStateIdToGridCenter(uint32_t stateId) const;
uint32_t gridToTSStateId(Point p) const;
uint32_t getNumStates() const;
bool isValidState(uint32_t stateId) const;
void print_Environment() const;

// DStarGridWorld.h
DStarGridWorldPlanner(GridWorld* gridworld);
std::vector<Point> plan(const Point& start, const Point& goal);
std::vector<Point> replan(const Point& current, const std::vector<Point>& changed_cells);
bool hasValidPath() const;

// gridvis.h
RobotPathMap compute_dstar_paths(const Environment&, const MultiRobotSystem&,
                                 const std::vector<Tree_Node*>& optimalPath,
                                 RobotBarrierMap* barriers = nullptr);
void visualize_environment(const Environment&, const MultiRobotSystem&,
                           const std::vector<Tree_Node*>& optimalPath, ...);
```

This is the six-region setup the sweeps use, abridged from `createTestEnvironment6` in
[`budget_study/configs_automaton_states.cpp`](../../budget_study/configs_automaton_states.cpp).
Region 2 is a central corridor connected to the other five.

```cpp
TS* ts = new TS();
Node* r0 = new Node(0, "R0");  Node* r2 = new Node(2, "R2");   // ... R1, R3, R4, R5
r0->addEdge(Edge(2));  r2->addEdge(Edge(0));                   // ... and so on for each region
ts->add_Node(r0);  ts->add_Node(r2);                           // ...
ts->setInitial(0);

GridWorld* grid = new GridWorld(210, 210);
Environment* env = new Environment(ts, grid);
env->mapTSStateToGrid(0, Point(180, 140), 60, 140);   // region 0: 60 x 140 cells centred at (180,140)
env->mapTSStateToGrid(2, Point(120, 105), 60, 210);   // region 2: the corridor
```

## Connections

- **Uses:** [`TS`](../../../Automatons/README.md) (the region graph), `Point`.
- **Used by:** [C-IIRTS](../README.md) and [PRRAH](../RandomSamplingAlgo/README.md), which look up
  task-region centres; [`ProductAutomaton`](../../../Automatons/README.md), which uses region
  centres for edge weights; every experiment factory in `organizedtests/` and `budget_study/`.

## Testing

| Command (from `MCTB-PDT/`) | Exercises |
|---|---|
| `make run` | `apps/TestIntegration.cpp` (`testEnvironment`): region mapping and successors |
| `make test-dstar` | `apps/Test_DStarGridWorld.cpp`: D* Lite paths, obstacles, replanning |
| `make vis` | `apps/VisualizationApp.cpp`: opens a raylib window (needs raylib and a display) |

## Known limitations

- `gridToTSStateId` returns `0` both for region 0 and for a point in no region.
- Regions are axis-aligned rectangles with no walls between them, so the D* paths in `gridvis` can
  cross between regions anywhere.
- The header comment in `Environment.h` still says it wraps a `GeneralTransitionSystem`. It wraps
  the newer `TS` from `Automatons/`.
- Open items carried over from the author's notes on `gridvis`:
  1. Robots sent to the same region share one goal cell, so they are drawn on top of each other.
  2. Regions have no physical borders in the grid world (see above).
  3. Visualisation of infinite-horizon (lasso) plans was not working at the time of writing.
  4. Randomly placed obstacles can land on a robot's current cell; there is no guard against it.

## See also

- [`MultiRobotSystem`](../MultiRobotSystem/README.md): where travel time is actually computed
- [`Automatons/`](../../../Automatons/README.md): the `TS` class
- [`MCTB-PDT/README.md`](../../README.md): how the inputs fit together
