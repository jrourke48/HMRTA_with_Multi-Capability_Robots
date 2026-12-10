// Re-plans and draws the showcased average_capabilities configurations: 6 automata x {6,10,16}
// robots x average capabilities {0.5 .. 4.0}.
//
// Only the configurations select_showcase.py listed are planned. The rest of the grid is walked
// so that a target is matched the same way the study keyed it, but nothing is built for it.

#include <iostream>
#include <string>
#include <vector>

#include "replay_common.h"

using namespace std;

void createTestEnvironment(TS*& ts, GridWorld*& grid, Environment*& env,
                           MultiRobotSystem*& mrs, int robotCount, double aveCap);

BuchiAutomaton* createTestInfiniteBuchiAutomaton1();
BuchiAutomaton* createTestInfiniteBuchiAutomaton2();
BuchiAutomaton* createTestInfiniteBuchiAutomaton3();
BuchiAutomaton* createTestInfiniteBuchiAutomaton4();
BuchiAutomaton* createTestInfiniteBuchiAutomaton5();
BuchiAutomaton* createTestInfiniteBuchiAutomaton6();

int main() {
    cout << "Showcase replay: average_capabilities" << endl;

    replay::Showcase showcase("average_capabilities",
                              {"automaton_id", "num_robots", "average_capabilities"});
    if (!showcase.load("data/showcase_targets.csv")) return 1;
    if (!showcase.open("data/showcase_rendered_average_capabilities.csv", "plots/showcase")) {
        return 1;
    }

    vector<BuchiAutomaton*(*)()> automatonFactories = {
        createTestInfiniteBuchiAutomaton1, createTestInfiniteBuchiAutomaton2,
        createTestInfiniteBuchiAutomaton3, createTestInfiniteBuchiAutomaton4,
        createTestInfiniteBuchiAutomaton5, createTestInfiniteBuchiAutomaton6
    };

    for (int automatonId = 1; automatonId <= 6; ++automatonId) {
        for (int robotCount : {6, 10, 16}) {
            for (double aveCap : {0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0}) {
                // to_string on a double gives six decimals, matching what the study wrote
                const replay::Target* target = showcase.wanted(
                    {to_string(automatonId), to_string(robotCount), to_string(aveCap)});
                if (!target) continue;

                cout << "  automaton " << automatonId << ", " << robotCount << " robots, aveCap "
                     << aveCap << endl;

                TS* ts = nullptr; GridWorld* grid = nullptr;
                Environment* env = nullptr; MultiRobotSystem* mrs = nullptr;
                createTestEnvironment(ts, grid, env, mrs, robotCount, aveCap);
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
