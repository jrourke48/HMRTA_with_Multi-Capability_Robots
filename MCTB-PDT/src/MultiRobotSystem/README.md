# MultiRobotSystem

## Purpose

The robot team, the second planner input (thesis §3.2). Each `Robot` has a start position, a
velocity and a set of binary **capabilities**. `MultiRobotSystem` holds the team and answers the
two questions every planner asks:

- which robots can supply a capability
- how long a robot takes to reach a region

## Files

Headers are in [`include/MultiRobotSystem/`](../../include/MultiRobotSystem/); sources are here.

| File | Role |
|---|---|
| `RobotCapabilities.h` | `enum class RobotCapability` (13 capabilities) and `capabilityToString` |
| `Robot.h` / `Robot.cpp` | One robot: ID, name, start and current position, velocity, capability vector, travel time |
| `MultiRobotSystem.h` / `.cpp` | The team: capability queries, batch time updates, position snapshot and reset |

## How it works

### Capabilities

A robot's capabilities are a `std::vector<bool>` indexed by `RobotCapability`. That is the same
layout as a task's requirement vector in
[`BatchAtomicProposition`](../LTLFormula/README.md), so coverage is an element-wise check. Thesis
Table B.1 lists the same indices.

| Index | Enum | Index | Enum |
|---|---|---|---|
| 0 | `MOVEMENT_GROUND` | 7 | `SENSOR_PROXIMITY` |
| 1 | `MOVEMENT_AERIAL` | 8 | `MANIPULATION_GRIPPER` |
| 2 | `MOVEMENT_AQUATIC` | 9 | `MANIPULATION_TOOL` |
| 3 | `SENSOR_CAMERA` | 10 | `COMMUNICATION_WIFI` |
| 4 | `SENSOR_LIDAR` | 11 | `COMMUNICATION_4G` |
| 5 | `SENSOR_GPS` | 12 | `CAPABILITY_PAYLOAD` |
| 6 | `SENSOR_IMU` | | |

The experiments draw from a pool of six: Ground, Camera, GPS, Gripper, Tool and Payload (thesis
Appendix C.4.2).

### Timing model

Every planner in the repository uses this model: C-IIRTS, PRRAH and the product automaton.

```
travel_time = (uint16_t)( floor( Euclidean distance(from, to) ) / velocity )
```

`Point::distance` is Euclidean and is truncated to an integer before dividing by the velocity
(default `1` grid cell per second). `getUpdatedTime(t, target)` returns `t + travel_time` from the
robot's *current* position. The comments in `Robot.cpp` call this "Manhattan distance"; that is
out of date, as the code is Euclidean.

`updateRobotTimesToGoal` computes the updated time of every robot to one target.
`updateAllocatedRobotTimes` does the same only for the robots set in an allocation mask. The
planners then raise every member of a coalition to the latest arrival among them, because a task
is not done until its whole team is present (thesis §3.5.2).

### Positions

Planners move the robots as they explore, so positions are mutable state on the shared team.
`resetRobotPositions()` puts every robot back at its start. Both planners call it at the start of
a run. Without it, a second planner run on the same team would start from wherever the first one
left the robots.

## Interface

```cpp
// Robot.h
Robot(uint32_t id, const std::string& robotName, const Point& startPos = Point());
uint32_t getRobotId() const;
const Point& getStartPosition() const;   const Point& getCurrentPosition() const;
void setCurrentPosition(const Point& position);
uint8_t getVelocity() const;             void setVelocity(uint8_t velocity);
const std::vector<bool>& getCapabilities() const;
bool hasCapability(RobotCapability cap) const;
void enableCapability(RobotCapability cap);   void disableCapability(RobotCapability cap);
void setCapability(RobotCapability cap, bool enabled);
void clearCapabilities();
uint16_t getTravelTime(const Point& startPosition, const Point& targetPosition) const;
uint16_t getUpdatedTime(uint16_t currentTime, const Point& targetPosition) const;

// MultiRobotSystem.h
MultiRobotSystem(uint8_t numRobots = 0);
void addRobot(Robot* robot);              // takes ownership
Robot* getRobot(uint8_t robotId) const;
const std::vector<Robot*>& getRobots() const;
uint8_t getNumRobots() const;
std::vector<Robot*>   getRobotsWithCapability(RobotCapability cap) const;
std::vector<uint8_t>  getRobotIdsWithCapability(RobotCapability cap) const;
std::vector<Robot*>   getRobotsWithAllCapabilities(const std::vector<RobotCapability>& caps) const;
std::vector<Robot*>   getRobotsWithAnyCapability(const std::vector<RobotCapability>& caps) const;
uint16_t getTotalRobotCapabilities() const;   // sum over robots
uint16_t getIndependentCapabilities() const;  // size of the union over robots
std::vector<uint16_t> updateRobotTimesToGoal(const std::vector<uint16_t>& currentTimes, const Point& target);
std::vector<uint16_t> updateAllocatedRobotTimes(const std::vector<uint16_t>& currentTimes,
                                                const std::vector<bool>& taskAllocation, const Point& target);
std::vector<Point> getRobotPositions() const;
void setRobotPositions(const std::vector<Point>& positions);
void resetRobotPositions();
std::string to_string() const;
```

Building a team the way the experiment factories do:

```cpp
MultiRobotSystem* mrs = new MultiRobotSystem();
for (int i = 1; i <= 6; ++i) {           // three-wide block at unit spacing (thesis C.4.1)
    Point start(180 + (i - 1) % 3, 140 + (i - 1) / 3);
    Robot* r = new Robot(i, "Rover_" + std::to_string(i), start);
    r->enableCapability(i % 3 == 1 ? RobotCapability::SENSOR_GPS
                      : i % 3 == 2 ? RobotCapability::MOVEMENT_GROUND
                                   : RobotCapability::SENSOR_CAMERA);
    mrs->addRobot(r);                    // the team now owns r
}
```

## Connections

- **Uses:** `Point` from [Environment](../Environment/README.md).
- **Used by:** [C-IIRTS](../README.md), whose greedy allocator walks robots in order of arrival
  time; [PRRAH](../RandomSamplingAlgo/README.md), for disjoint team assignment;
  [`ProductAutomaton`](../../../Automatons/README.md), which builds one TS copy per robot;
  `AlgorithmMetrics`, which records team size, total and independent capabilities, average
  capabilities per robot (`total / n`) and homogeneity (`independent / n`).

## Testing

| Command (from `MCTB-PDT/`) | Exercises |
|---|---|
| `make test-multicap` | `apps/Multi_Capability_Robot_Test.cpp`: multi-capability coalitions (asks on stdin: `1` finite, `2` infinite, `3` both) |
| `make test-sampling-task-alloc` | `apps/TestingSamplingTaskAllocation.cpp`: disjoint team assignment and travel-time updates through PRRAH |

`apps/TestMultiRobotSystem.cpp` contains unit tests for this module but has no make target.

## Known limitations

- `MultiRobotSystem` stores robot IDs and counts as `uint8_t`, so a team has at most 255 robots.
- **Robot IDs must be `1, 2, …, n` in the order the robots are added.** C-IIRTS indexes the team
  by position in `getRobots()`, as do allocation masks and time vectors. PRRAH and the product
  automaton call `getRobot(i + 1)` and `getRobotCapabilities(i + 1)` (lookup by ID) for the robot
  at position `i`. Every factory in the repository follows this convention. A team numbered from
  0, or out of order, makes the three planners disagree about which robot is which.
- Travel times are `uint16_t`, so a plan's makespan cannot exceed 65,535 s.
- Velocity is an integer, and division truncates.
- Capabilities are binary: no quantities or proficiency levels (thesis §6.5.6).

## See also

- [`LTLFormula`](../LTLFormula/README.md): requirement vectors use the same indices
- [`src/README.md`](../README.md): the greedy coalition allocator (thesis Algorithm 5)
