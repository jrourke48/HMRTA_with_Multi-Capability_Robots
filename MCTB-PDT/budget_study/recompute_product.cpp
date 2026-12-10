/**
 * Recompute the product automaton makespan on the four configurations where it was ever solved.
 *
 * The sweeps no longer build the product automaton; their numbers are frozen in
 * organizedtests/comparison/product_archive.csv. That freeze was sound while the recorded values
 * were correct - the product is exact and deterministic, so a recorded value does not go stale.
 * It stopped being sound when ProductAutomaton::OptimalAcceptingPath was found to charge step 3's
 * trailing transition to the plan's makespan, which made every archived figure too large.
 *
 * This rebuilds exactly those four configurations - automata 1 to 4 at three robots over six
 * regions, from configs_automaton_states.cpp, the same builders the sweep used - and prints the
 * corrected makespan for each, so the archive can be updated without re-running the sweeps.
 *
 * Build and run from MCTB-PDT:  make recompute-product
 */

#include <iostream>
#include <iomanip>
#include <vector>

#include "../../Automatons/TS.h"
#include "../../Automatons/BuchiAutomaton.h"
#include "../../Automatons/ProductAutomaton.h"
#include "../include/Environment/Environment.h"
#include "../include/MultiRobotSystem/MultiRobotSystem.h"

// Defined in configs_automaton_states.cpp, the same builders the sweep used
void createTestEnvironment3(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
BuchiAutomaton* createTestInfiniteBuchiAutomaton1();
BuchiAutomaton* createTestInfiniteBuchiAutomaton2();
BuchiAutomaton* createTestInfiniteBuchiAutomaton3();
BuchiAutomaton* createTestInfiniteBuchiAutomaton4();

int main() {
    // Only these four ever produced a solved product build; every other configuration in the
    // sweeps either skipped the product on its size guard or found no accepting run
    std::vector<std::pair<int, BuchiAutomaton* (*)()>> automata = {
        {1, createTestInfiniteBuchiAutomaton1},
        {2, createTestInfiniteBuchiAutomaton2},
        {3, createTestInfiniteBuchiAutomaton3},
        {4, createTestInfiniteBuchiAutomaton4},
    };

    std::cout << "automaton_id,num_robots,product_nodes,product_edges,product_makespan_seconds\n";

    for (const auto& [id, build] : automata) {
        // A fresh environment per automaton, so a previous product cannot leave the team moved
        TS* ts = nullptr;
        GridWorld* grid = nullptr;
        Environment* env = nullptr;
        MultiRobotSystem* mrs = nullptr;
        createTestEnvironment3(ts, grid, env, mrs);
        mrs->resetRobotPositions();

        BuchiAutomaton* buchi = build();
        ProductAutomaton product(*env, *mrs, *buchi);
        auto [path, makespan] = product.OptimalAcceptingPath();

        std::cout << id << "," << mrs->getNumRobots()
                  << "," << product.getNumStates()
                  << "," << product.getNumEdges()
                  << "," << (path.empty() ? "" : std::to_string(makespan)) << "\n";
        std::cout.flush();

        delete buchi;
        delete env;
        delete mrs;
        delete ts;
        delete grid;
    }

    return 0;
}
