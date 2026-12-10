// Re-plans and draws the showcased automaton_states configurations:
// 16 automata x {3, 6, 15, 45} robots.
//
// The environment depends only on the robot count, so it is built once per robot count and only
// when something in that block was actually selected.

#include <iostream>
#include <string>
#include <vector>

#include "replay_common.h"

using namespace std;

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

int main() {
    cout << "Showcase replay: automaton_states" << endl;

    replay::Showcase showcase("automaton_states", {"automaton_id", "num_robots"});
    if (!showcase.load("data/showcase_targets.csv")) return 1;
    if (!showcase.open("data/showcase_rendered_automaton_states.csv", "plots/showcase")) return 1;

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
        // Nothing selected at this robot count means no reason to build its environment
        bool anyWanted = false;
        for (int automatonId = 1; automatonId <= 16 && !anyWanted; ++automatonId) {
            anyWanted =
                showcase.wanted({to_string(automatonId), to_string(robotCount)}) != nullptr;
        }
        if (!anyWanted) continue;

        TS* ts = nullptr; GridWorld* grid = nullptr;
        Environment* env = nullptr; MultiRobotSystem* mrs = nullptr;
        if (robotCount == 3)       createTestEnvironment3(ts, grid, env, mrs);
        else if (robotCount == 6)  createTestEnvironment6(ts, grid, env, mrs);
        else if (robotCount == 15) createTestEnvironment15(ts, grid, env, mrs);
        else                       createTestEnvironment45(ts, grid, env, mrs);

        for (int automatonId = 1; automatonId <= 16; ++automatonId) {
            const replay::Target* target =
                showcase.wanted({to_string(automatonId), to_string(robotCount)});
            if (!target) continue;

            cout << "  automaton " << automatonId << ", " << robotCount << " robots" << endl;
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
        }
        delete mrs; delete env; delete grid; delete ts;
    }

    showcase.close();
    return 0;
}
