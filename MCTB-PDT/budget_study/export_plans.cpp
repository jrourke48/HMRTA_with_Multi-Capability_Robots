/**
 * Export the plan C-IIRTS returns for each of the sixteen task specifications.
 *
 * Appendix C gives each specification's formula and capability demand; this supplies the other
 * half, the plan the planner actually produced from it. Writing the plans out rather than
 * describing them lets a reader check that the plan discharges the propositions the formula
 * asks for, in an order the temporal operators allow.
 *
 * Every specification is planned on the three-robot, six-region environment of
 * configs_automaton_states.cpp, the same builders the automaton-size study used, so the plans
 * correspond to that study's three-robot slice.
 *
 * One row per plan step, written to organizedtests/comparison/appendix_c_plans.csv:
 *
 *   automaton_id, finite, step, progress, nba_state, ts_region, team, step_time, makespan
 *
 * progress is the step's position in the accepting run - PRE on the path to the first accepting
 * state, TRA and SUF around the repeating cycle - which is what makes the lasso readable. A
 * specification the three-robot fleet cannot serve is written as a single row with an empty
 * step and the reason in place of the team, rather than omitted.
 *
 * Build and run from MCTB-PDT:  make export-plans
 */

#include <algorithm>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "../../Automatons/TS.h"
#include "../../Automatons/BuchiAutomaton.h"
#include "../include/Environment/Environment.h"
#include "../include/MultiRobotSystem/MultiRobotSystem.h"
#include "../include/TaskAllocationAlgorithms.h"
#include "../include/Tree/PlanningDecisionTree.h"
#include "../include/Tree/Tree_Node.h"

// Defined in configs_automaton_states.cpp, the same builders the sweep used
void createTestEnvironment3(TS*& ts, GridWorld*& grid, Environment*& env, MultiRobotSystem*& mrs);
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

static const char* progressName(Tree_Node::TASK_PROGRESS progress) {
    switch (progress) {
        case Tree_Node::TASK_PROGRESS::PRE: return "PRE";
        case Tree_Node::TASK_PROGRESS::TRA: return "TRA";
        case Tree_Node::TASK_PROGRESS::SUF: return "SUF";
        case Tree_Node::TASK_PROGRESS::OTH: return "OTH";
    }
    return "?";
}

int main() {
    typedef BuchiAutomaton* (*Factory)();
    const std::vector<Factory> factories = {
        createTestInfiniteBuchiAutomaton1,  createTestInfiniteBuchiAutomaton2,
        createTestInfiniteBuchiAutomaton3,  createTestInfiniteBuchiAutomaton4,
        createTestInfiniteBuchiAutomaton5,  createTestInfiniteBuchiAutomaton6,
        createTestInfiniteBuchiAutomaton7,  createTestInfiniteBuchiAutomaton8,
        createTestInfiniteBuchiAutomaton9,  createTestInfiniteBuchiAutomaton10,
        createTestInfiniteBuchiAutomaton11, createTestInfiniteBuchiAutomaton12,
        createTestInfiniteBuchiAutomaton13, createTestInfiniteBuchiAutomaton14,
        createTestInfiniteBuchiAutomaton15, createTestInfiniteBuchiAutomaton16,
    };

    const std::string outPath = "organizedtests/comparison/appendix_c_plans.csv";
    std::ofstream out(outPath);
    if (!out.is_open()) {
        std::cerr << "Could not open " << outPath
                  << " - run this from the MCTB-PDT directory." << std::endl;
        return 1;
    }
    out << "automaton_id,finite,step,progress,nba_state,ts_region,team,step_time,makespan\n";

    for (size_t index = 0; index < factories.size(); ++index) {
        const int automatonId = static_cast<int>(index) + 1;

        // A fresh environment per specification, so a previous plan cannot leave the team parked
        // at its destinations and have the next one charged nothing for work already done
        TS* ts = nullptr;
        GridWorld* grid = nullptr;
        Environment* env = nullptr;
        MultiRobotSystem* mrs = nullptr;
        createTestEnvironment3(ts, grid, env, mrs);
        mrs->resetRobotPositions();

        BuchiAutomaton* buchi = factories[index]();
        const bool finite = buchi->isFinite();

        std::string failure;
        std::vector<Tree_Node*> plan;
        TaskAllocationAlgorithms* planner = nullptr;

        try {
            planner = new TaskAllocationAlgorithms(buchi, env, mrs);
            planner->intensiveInterTaskRelationshipTreeSearch(buchi, env, mrs);

            PlanningDecisionTree* tree = planner->getPlanningTree();
            Tree_Node* node = tree ? tree->getOptimalFrontierNode(finite) : nullptr;
            if (!node) {
                failure = "no accepting plan found";
            } else {
                // Trace back to the root, then reverse: the plan reads forwards
                size_t guard = 0;
                while (node != nullptr && guard < 1000) {
                    plan.push_back(node);
                    Tree_Node* parent = node->getParent();
                    if (parent == node) break;   // a circular parent would spin forever
                    node = parent;
                    ++guard;
                }
                std::reverse(plan.begin(), plan.end());
            }
        } catch (const std::exception& e) {
            failure = e.what();
        }

        if (!failure.empty() || plan.empty()) {
            out << automatonId << "," << (finite ? 1 : 0) << ",,,,,\""
                << (failure.empty() ? "no accepting plan found" : failure) << "\",,\n";
            std::cout << "automaton " << automatonId << ": " << failure << std::endl;
        } else {
            const uint16_t makespan = plan.back()->getMaxTime();
            uint16_t previous = 0;
            for (size_t step = 0; step < plan.size(); ++step) {
                Tree_Node* node = plan[step];

                std::string team;
                const std::vector<bool>& allocation = node->getRoboTaskAllocation();
                for (size_t r = 0; r < allocation.size(); ++r) {
                    if (!allocation[r]) continue;
                    if (!team.empty()) team += " ";
                    team += std::to_string(r + 1);   // robot ids are 1-based
                }

                const uint16_t now = node->getMaxTime();
                Node* tsState = node->getTSState();
                Node* nbaState = node->getAutomatonState();

                out << automatonId << "," << (finite ? 1 : 0)
                    << "," << step
                    << "," << progressName(node->getProgress())
                    << "," << (nbaState ? std::to_string(nbaState->getId()) : "")
                    << "," << (tsState ? std::to_string(tsState->getId()) : "")
                    << ",\"" << team << "\""
                    << "," << (now >= previous ? now - previous : 0)
                    << "," << now << "\n";
                previous = now;
            }
            std::cout << "automaton " << automatonId << ": " << plan.size()
                      << " steps, makespan " << makespan
                      << (finite ? " (finite)" : " (lasso)") << std::endl;
        }
        out.flush();

        delete planner;
        delete buchi;
        delete env;
        delete mrs;
        delete ts;
        delete grid;
    }

    out.close();
    std::cout << "\nWrote " << outPath << std::endl;
    return 0;
}
