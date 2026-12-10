// Sampler budget study over the average_capabilities grid:
// 6 automata x {6,10,16} robots x average capabilities {0.5 .. 4.0}.
//
// The tree planner is not run; its recorded runtime sets each sampler budget.

#include <iostream>
#include <string>
#include <vector>

#include "budget_common.h"

using namespace std;

void createTestEnvironment(TS*& ts, GridWorld*& grid, Environment*& env,
                           MultiRobotSystem*& mrs, int robotCount, double aveCap);

BuchiAutomaton* createTestInfiniteBuchiAutomaton1();
BuchiAutomaton* createTestInfiniteBuchiAutomaton2();
BuchiAutomaton* createTestInfiniteBuchiAutomaton3();
BuchiAutomaton* createTestInfiniteBuchiAutomaton4();
BuchiAutomaton* createTestInfiniteBuchiAutomaton5();
BuchiAutomaton* createTestInfiniteBuchiAutomaton6();

int main(int argc, char** argv) {
    const int trials = budget::parseTrials(argc, argv);
    const bool append = budget::parseAppend(argc, argv);
    cout << "Sampler budget study: average_capabilities   (trials: " << trials << ")" << endl;

    budget::Study study("average_capabilities",
                        {"automaton_id", "num_robots", "average_capabilities"});
    if (!study.loadTreeRecords("../organizedtests/average_capabilities/data")) return 1;
    if (!study.open("data/average_capabilities.csv", trials, append)) return 1;

    vector<BuchiAutomaton*(*)()> automatonFactories = {
        createTestInfiniteBuchiAutomaton1, createTestInfiniteBuchiAutomaton2,
        createTestInfiniteBuchiAutomaton3, createTestInfiniteBuchiAutomaton4,
        createTestInfiniteBuchiAutomaton5, createTestInfiniteBuchiAutomaton6
    };

    for (int automatonId = 1; automatonId <= 6; ++automatonId) {
        for (int robotCount : {6, 10, 16}) {
            for (double aveCap : {0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0}) {
                TS* ts = nullptr; GridWorld* grid = nullptr;
                Environment* env = nullptr; MultiRobotSystem* mrs = nullptr;
                createTestEnvironment(ts, grid, env, mrs, robotCount, aveCap);

                cout << "  automaton " << automatonId << ", " << robotCount << " robots, aveCap "
                     << aveCap << "... " << flush;
                try {
                    BuchiAutomaton* buchi = automatonFactories[automatonId - 1]();
                    if (buchi) {
                        // to_string on a double gives six decimals, matching what the sweep
                        // wrote into the CSV - the lookup is on the exact text
                        const bool ok = study.run({to_string(automatonId), to_string(robotCount),
                                                   to_string(aveCap)}, buchi, env, mrs);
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
    }

    study.close();
    return 0;
}
