// Sampler budget study over the number_robots grid: 8 automata x {3,6,12,18,24,30,36,45} robots.
//
// The tree planner is not run; its recorded runtime sets each sampler budget.

#include <iostream>
#include <string>
#include <vector>

#include "budget_common.h"

using namespace std;

void createTestEnvironment3(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment6(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment12(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment18(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment24(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment30(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment36(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment45(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);

BuchiAutomaton* createTestInfiniteBuchiAutomaton1();
BuchiAutomaton* createTestInfiniteBuchiAutomaton2();
BuchiAutomaton* createTestInfiniteBuchiAutomaton3();
BuchiAutomaton* createTestInfiniteBuchiAutomaton4();
BuchiAutomaton* createTestInfiniteBuchiAutomaton5();
BuchiAutomaton* createTestInfiniteBuchiAutomaton6();
BuchiAutomaton* createTestInfiniteBuchiAutomaton7();
BuchiAutomaton* createTestInfiniteBuchiAutomaton8();

static void buildEnvironment(int robotCount, TS*& ts, GridWorld*& grid,
                             Environment*& env, MultiRobotSystem*& mrs) {
    if (robotCount == 3)       createTestEnvironment3(ts, grid, env, mrs);
    else if (robotCount == 6)  createTestEnvironment6(ts, grid, env, mrs);
    else if (robotCount == 12) createTestEnvironment12(ts, grid, env, mrs);
    else if (robotCount == 18) createTestEnvironment18(ts, grid, env, mrs);
    else if (robotCount == 24) createTestEnvironment24(ts, grid, env, mrs);
    else if (robotCount == 30) createTestEnvironment30(ts, grid, env, mrs);
    else if (robotCount == 36) createTestEnvironment36(ts, grid, env, mrs);
    else                       createTestEnvironment45(ts, grid, env, mrs);
}

int main(int argc, char** argv) {
    const int trials = budget::parseTrials(argc, argv);
    const bool append = budget::parseAppend(argc, argv);
    cout << "Sampler budget study: number_robots   (trials: " << trials << ")" << endl;

    budget::Study study("number_robots", {"automaton_id", "num_robots"});
    if (!study.loadTreeRecords("../organizedtests/number_robots/data")) return 1;
    if (!study.open("data/number_robots.csv", trials, append)) return 1;

    vector<BuchiAutomaton*(*)()> automatonFactories = {
        createTestInfiniteBuchiAutomaton1, createTestInfiniteBuchiAutomaton2,
        createTestInfiniteBuchiAutomaton3, createTestInfiniteBuchiAutomaton4,
        createTestInfiniteBuchiAutomaton5, createTestInfiniteBuchiAutomaton6,
        createTestInfiniteBuchiAutomaton7, createTestInfiniteBuchiAutomaton8
    };

    for (int automatonId = 1; automatonId <= 8; ++automatonId) {
        for (int robotCount : {3, 6, 12, 18, 24, 30, 36, 45}) {
            TS* ts = nullptr; GridWorld* grid = nullptr;
            Environment* env = nullptr; MultiRobotSystem* mrs = nullptr;
            buildEnvironment(robotCount, ts, grid, env, mrs);

            cout << "  automaton " << automatonId << ", " << robotCount << " robots... " << flush;
            try {
                BuchiAutomaton* buchi = automatonFactories[automatonId - 1]();
                if (buchi) {
                    const bool ok = study.run({to_string(automatonId), to_string(robotCount)},
                                              buchi, env, mrs);
                    cout << (ok ? "done" : "no recorded tree runtime, skipped") << endl;
                    delete buchi;
                } else {
                    cout << "automaton failed" << endl;
                }
            } catch (const exception& e) {
                cout << "ERROR: " << e.what() << endl;
            }
            delete mrs; delete env; delete grid; delete ts;
        }
    }

    study.close();
    return 0;
}
