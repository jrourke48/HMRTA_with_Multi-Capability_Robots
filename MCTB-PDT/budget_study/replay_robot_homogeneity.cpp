// Re-plans and draws the showcased robot_homogeneity configurations:
// 6 automata x {6,10,16} robots, each robot count with its own attainable homogeneity range.

#include <iostream>
#include <map>
#include <string>
#include <vector>

#include "replay_common.h"

using namespace std;

void createTestEnvironment(TS*& ts, GridWorld*& grid, Environment*& env,
                           MultiRobotSystem*& mrs, int robotCount, double homogeneity);

BuchiAutomaton* createTestInfiniteBuchiAutomaton1();
BuchiAutomaton* createTestInfiniteBuchiAutomaton2();
BuchiAutomaton* createTestInfiniteBuchiAutomaton3();
BuchiAutomaton* createTestInfiniteBuchiAutomaton4();
BuchiAutomaton* createTestInfiniteBuchiAutomaton5();
BuchiAutomaton* createTestInfiniteBuchiAutomaton6();

int main() {
    cout << "Showcase replay: robot_homogeneity" << endl;

    replay::Showcase showcase("robot_homogeneity",
                              {"automaton_id", "num_robots", "robot_homogeneity"});
    if (!showcase.load("data/showcase_targets.csv")) return 1;
    if (!showcase.open("data/showcase_rendered_robot_homogeneity.csv", "plots/showcase")) {
        return 1;
    }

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
                const replay::Target* target = showcase.wanted(
                    {to_string(automatonId), to_string(robotCount), to_string(homogeneity)});
                if (!target) continue;

                cout << "  automaton " << automatonId << ", " << robotCount
                     << " robots, homogeneity " << homogeneity << endl;

                TS* ts = nullptr; GridWorld* grid = nullptr;
                Environment* env = nullptr; MultiRobotSystem* mrs = nullptr;
                createTestEnvironment(ts, grid, env, mrs, robotCount, homogeneity);
                try {
                    BuchiAutomaton* buchi = automatonFactories[automatonId - 1]();
                    if (buchi) {
                        showcase.render(*target, buchi, env, mrs);
                        delete buchi;
                    } else {
                        cout << "    automaton failed" << endl;
                    }
                } catch (const exception& e) {
                    cout << "    ERROR: " << e.what() << endl;
                }
                delete mrs; delete env; delete grid; delete ts;
            }
        }
    }

    showcase.close();
    return 0;
}
