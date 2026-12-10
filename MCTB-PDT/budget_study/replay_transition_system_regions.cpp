// Re-plans and draws the showcased transition_system_regions configurations:
// 8 automata x {6,12,18,24,30,36,38,40} regions.

#include <iostream>
#include <string>
#include <vector>

#include "replay_common.h"

using namespace std;

void createTestEnvironmentRegions6(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironmentRegions12(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironmentRegions18(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironmentRegions24(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironmentRegions30(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironmentRegions36(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironmentRegions38(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
void createTestEnvironmentRegions40(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);

BuchiAutomaton* createTestInfiniteBuchiAutomaton1();
BuchiAutomaton* createTestInfiniteBuchiAutomaton2();
BuchiAutomaton* createTestInfiniteBuchiAutomaton3();
BuchiAutomaton* createTestInfiniteBuchiAutomaton4();
BuchiAutomaton* createTestInfiniteBuchiAutomaton5();
BuchiAutomaton* createTestInfiniteBuchiAutomaton6();
BuchiAutomaton* createTestInfiniteBuchiAutomaton7();
BuchiAutomaton* createTestInfiniteBuchiAutomaton8();

static void buildEnvironment(int regionCount, TS*& ts, GridWorld*& grid,
                             Environment*& env, MultiRobotSystem*& mrs) {
    if (regionCount == 6)       createTestEnvironmentRegions6(ts, grid, env, mrs);
    else if (regionCount == 12) createTestEnvironmentRegions12(ts, grid, env, mrs);
    else if (regionCount == 18) createTestEnvironmentRegions18(ts, grid, env, mrs);
    else if (regionCount == 24) createTestEnvironmentRegions24(ts, grid, env, mrs);
    else if (regionCount == 30) createTestEnvironmentRegions30(ts, grid, env, mrs);
    else if (regionCount == 36) createTestEnvironmentRegions36(ts, grid, env, mrs);
    else if (regionCount == 38) createTestEnvironmentRegions38(ts, grid, env, mrs);
    else                        createTestEnvironmentRegions40(ts, grid, env, mrs);
}

int main() {
    cout << "Showcase replay: transition_system_regions" << endl;

    replay::Showcase showcase("transition_system_regions", {"automaton_id", "num_ts_regions"});
    if (!showcase.load("data/showcase_targets.csv")) return 1;
    if (!showcase.open("data/showcase_rendered_transition_system_regions.csv",
                       "plots/showcase")) {
        return 1;
    }

    vector<BuchiAutomaton*(*)()> automatonFactories = {
        createTestInfiniteBuchiAutomaton1, createTestInfiniteBuchiAutomaton2,
        createTestInfiniteBuchiAutomaton3, createTestInfiniteBuchiAutomaton4,
        createTestInfiniteBuchiAutomaton5, createTestInfiniteBuchiAutomaton6,
        createTestInfiniteBuchiAutomaton7, createTestInfiniteBuchiAutomaton8
    };

    for (int automatonId = 1; automatonId <= 8; ++automatonId) {
        for (int regionCount : {6, 12, 18, 24, 30, 36, 38, 40}) {
            const replay::Target* target =
                showcase.wanted({to_string(automatonId), to_string(regionCount)});
            if (!target) continue;

            cout << "  automaton " << automatonId << ", " << regionCount << " regions" << endl;

            TS* ts = nullptr; GridWorld* grid = nullptr;
            Environment* env = nullptr; MultiRobotSystem* mrs = nullptr;
            buildEnvironment(regionCount, ts, grid, env, mrs);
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

    showcase.close();
    return 0;
}
