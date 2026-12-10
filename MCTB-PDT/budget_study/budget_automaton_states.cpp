// Sampler budget study over the automaton_states grid: 16 automata x {3, 6, 15, 45} robots.
//
// The tree planner is not run. Its measured runtime for each configuration is read back out of
// organizedtests/automaton_states/data/, and the sampler is given five multiples of it.

#include <iostream>
#include <string>
#include <vector>

#include "budget_common.h"

using namespace std;

// Supplied by configs_automaton_states.cpp, extracted from the sweep itself
void createTestEnvironment3(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment6(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment15(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironment45(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);

BuchiAutomaton* createTestInfiniteBuchiAutomaton1();
BuchiAutomaton* createTestInfiniteBuchiAutomaton2();
BuchiAutomaton* createTestInfiniteBuchiAutomaton3();
BuchiAutomaton* createTestInfiniteBuchiAutomaton4();
BuchiAutomaton* createTestInfiniteBuchiAutomaton5();
BuchiAutomaton* createTestInfiniteBuchiAutomaton6();
BuchiAutomaton* createTestInfiniteBuchiAutomaton7();
BuchiAutomaton* createTestInfiniteBuchiAutomaton8();
BuchiAutomaton* createTestInfiniteBuchiAutomaton9();
BuchiAutomaton* createTestInfiniteBuchiAutomaton10();
BuchiAutomaton* createTestInfiniteBuchiAutomaton11();
BuchiAutomaton* createTestInfiniteBuchiAutomaton12();
BuchiAutomaton* createTestInfiniteBuchiAutomaton13();
BuchiAutomaton* createTestInfiniteBuchiAutomaton14();
BuchiAutomaton* createTestInfiniteBuchiAutomaton15();
BuchiAutomaton* createTestInfiniteBuchiAutomaton16();

int main(int argc, char** argv) {
    const int trials = budget::parseTrials(argc, argv);
    const bool append = budget::parseAppend(argc, argv);
    cout << "Sampler budget study: automaton_states   (trials: " << trials << ")" << endl;

    budget::Study study("automaton_states", {"automaton_id", "num_robots"});
    if (!study.loadTreeRecords("../organizedtests/automaton_states/data")) return 1;
    if (!study.open("data/automaton_states.csv", trials, append)) return 1;

    vector<BuchiAutomaton*(*)()> automatonFactories = {
        createTestInfiniteBuchiAutomaton1,  createTestInfiniteBuchiAutomaton2,
        createTestInfiniteBuchiAutomaton3,  createTestInfiniteBuchiAutomaton4,
        createTestInfiniteBuchiAutomaton5,  createTestInfiniteBuchiAutomaton6,
        createTestInfiniteBuchiAutomaton7,  createTestInfiniteBuchiAutomaton8,
        createTestInfiniteBuchiAutomaton9,  createTestInfiniteBuchiAutomaton10,
        createTestInfiniteBuchiAutomaton11, createTestInfiniteBuchiAutomaton12,
        createTestInfiniteBuchiAutomaton13, createTestInfiniteBuchiAutomaton14,
        createTestInfiniteBuchiAutomaton15, createTestInfiniteBuchiAutomaton16
    };

    for (int robotCount : {3, 6, 15, 45}) {
        TS* ts = nullptr; GridWorld* grid = nullptr;
        Environment* env = nullptr; MultiRobotSystem* mrs = nullptr;
        if (robotCount == 3)       createTestEnvironment3(ts, grid, env, mrs);
        else if (robotCount == 6)  createTestEnvironment6(ts, grid, env, mrs);
        else if (robotCount == 15) createTestEnvironment15(ts, grid, env, mrs);
        else                       createTestEnvironment45(ts, grid, env, mrs);

        for (int automatonId = 1; automatonId <= 16; ++automatonId) {
            cout << "  automaton " << automatonId << ", " << robotCount << " robots... "
                 << flush;
            try {
                BuchiAutomaton* buchi = automatonFactories[automatonId - 1]();
                if (!buchi) { cout << "automaton failed" << endl; continue; }
                const bool ok = study.run({to_string(automatonId), to_string(robotCount)},
                                          buchi, env, mrs);
                cout << (ok ? "done" : "no recorded tree runtime, skipped") << endl;
                delete buchi;
            } catch (const exception& e) {
                cout << "ERROR: " << e.what() << endl;
            }
        }
        delete mrs; delete env; delete grid; delete ts;
    }

    study.close();
    return 0;
}
