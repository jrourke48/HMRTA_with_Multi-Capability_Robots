// Sampler budget study over the robot_homogeneity grid:
// 6 automata x {6,10,16} robots, each with its own attainable homogeneity range.
//
// The tree planner is not run; its recorded runtime sets each sampler budget.

#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "budget_common.h"

using namespace std;

void createTestEnvironment(TS*& ts, GridWorld*& grid, Environment*& env,
                           MultiRobotSystem*& mrs, int robotCount, double homogeneity);

BuchiAutomaton* createTestInfiniteBuchiAutomaton1();
BuchiAutomaton* createTestInfiniteBuchiAutomaton2();
BuchiAutomaton* createTestInfiniteBuchiAutomaton3();
BuchiAutomaton* createTestInfiniteBuchiAutomaton4();
BuchiAutomaton* createTestInfiniteBuchiAutomaton5();
BuchiAutomaton* createTestInfiniteBuchiAutomaton6();

int main(int argc, char** argv) {
    const int trials = budget::parseTrials(argc, argv);
    const bool append = budget::parseAppend(argc, argv);
    cout << "Sampler budget study: robot_homogeneity   (trials: " << trials << ")" << endl;

    budget::Study study("robot_homogeneity",
                        {"automaton_id", "num_robots", "robot_homogeneity"});
    if (!study.loadTreeRecords("../organizedtests/robot_homogeneity/data")) return 1;
    if (!study.open("data/robot_homogeneity.csv", trials, append)) return 1;

    vector<BuchiAutomaton*(*)()> automatonFactories = {
        createTestInfiniteBuchiAutomaton1, createTestInfiniteBuchiAutomaton2,
        createTestInfiniteBuchiAutomaton3, createTestInfiniteBuchiAutomaton4,
        createTestInfiniteBuchiAutomaton5, createTestInfiniteBuchiAutomaton6
    };

    // Copied from the sweep: homogeneity is bounded above by |C| / N, so larger teams admit
    // fewer attainable levels and the grid is ragged rather than uniform.
    map<int, vector<double>> homogeneityRanges = {
        {6,  {0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0}},
        {10, {0.2, 0.4, 0.6, 0.8, 1.0, 1.2}},
        {16, {0.125, 0.25, 0.375, 0.5, 0.625, 0.75}}
    };

    for (int automatonId = 1; automatonId <= 6; ++automatonId) {
        for (int robotCount : {6, 10, 16}) {
            for (double homogeneity : homogeneityRanges[robotCount]) {
                TS* ts = nullptr; GridWorld* grid = nullptr;
                Environment* env = nullptr; MultiRobotSystem* mrs = nullptr;
                createTestEnvironment(ts, grid, env, mrs, robotCount, homogeneity);

                cout << "  automaton " << automatonId << ", " << robotCount
                     << " robots, homogeneity " << homogeneity << "... " << flush;
                try {
                    BuchiAutomaton* buchi = automatonFactories[automatonId - 1]();
                    if (buchi) {
                        const bool ok = study.run({to_string(automatonId), to_string(robotCount),
                                                   to_string(homogeneity)}, buchi, env, mrs);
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
