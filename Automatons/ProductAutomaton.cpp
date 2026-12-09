#include "ProductAutomaton.h"
#include <sstream>
#include <map>
#include <set>
#include <stack>
#include <queue>
#include <algorithm>
#include <functional>
#include "TarjansAlgorithm.cpp"
#include <spot/twaalgos/dot.hh>
#include <iostream>
#include <vector>
#include <climits>
using namespace std;

ProductAutomaton::ProductAutomaton() {
}

ProductAutomaton::ProductAutomaton(spot::twa_graph_ptr spotAutomaton) {
    if (!spotAutomaton) return;
    this->spotAutomaton = spotAutomaton;
    
    // Generate DOT representation from Spot automaton
    std::ostringstream dotStream;
    spot::print_dot(dotStream, spotAutomaton);
    std::string dotContent = dotStream.str();
    initStateMapping(dotContent);  // Initialize state mapping from DOT content
    // Parse the DOT content to build the automaton edges and accepting states
    parseProductFromDot(dotContent);
}

/**
 * Constructor to initialize the product automaton from the transition system (TS),
 * multi-robot system (MRS), and Buchi automaton.
 * This constructor builds the synchronized product of the TS for each robot and the Buchi automaton.
 */
ProductAutomaton::ProductAutomaton(const Environment& env, const MultiRobotSystem& mrs, const BuchiAutomaton& buchiAutomaton) {
    // Store pointers to env, mrs, and Buchi automaton for later use
    envPtr = &env;
    mrsPtr = &mrs;
    buchiPtr = &buchiAutomaton;
    
    // Node ids are uint16_t, so refuse to build a product whose states cannot all be addressed.
    // The joint space is |S|^numRobots, discounted by the fraction of each robot's transition
    // system expected to survive filtering. The division must be done in floating point:
    // as an integer expression 5/6 is 0, which made this check unreachable
    const double statesPerRobot = (5.0 / 6.0) * env.getTransitionSystem()->getNumStates();
    if (buchiAutomaton.getNumStates() * std::pow(statesPerRobot, mrs.getNumRobots()) > UINT16_MAX) {
        std::cerr << "Product automaton too large to represent with uint16_t" << std::endl;
        return;
    }
    
    TS ts = *env.getTransitionSystem();

    // Get the number of robots in the multi-robot system 
    uint8_t numRobots = mrs.getNumRobots();
    
    // Convert the Buchi automaton to a Spot automaton
    spot::twa_graph_ptr buchiSpot = buchiAutomaton.getSpotAutomaton();
    // Retrieve the batch atomic proposition from the Buchi automaton
    std::vector<BatchAtomicProposition> batchAPs = buchiAutomaton.getLTLFormula()->getBatchAPs();
    
    // Initialize remaining TS states for each robot
    std::vector<std::vector<uint16_t>> robotStates;  // Robot r -> remaining state IDs
    std::vector<TS> allRobotTS;  // Store all robot TS objects
    
    for (uint8_t r = 0; r < numRobots; ++r) {
        // Create a copy of the TS for this robot
        TS ts_r = TS(ts);
        
        // Collect all state IDs for this robot (no pruning - infeasible edges filtered during parseProductFromDot)
        std::vector<uint16_t> remainingStates;
        for (const auto& nodePair : ts_r.getNodes()) {
            remainingStates.push_back(nodePair.first);
        }
        
        robotStates.push_back(remainingStates);
        allRobotTS.push_back(ts_r);  // Store for later use in transition building
    }

    // Build the joint state space as a cartesian product of all robot TS's
    std::vector<std::vector<uint16_t>> cartesianStates;
    
    // Generate cartesian product combinations directly from remaining states
    std::function<void(int, std::vector<uint16_t>&)> generateCombinations = 
        [&](int robotIdx, std::vector<uint16_t>& currentCombo) {
        if (robotIdx == numRobots) {
            cartesianStates.push_back(currentCombo);
            return;
        }
        for (uint16_t state : robotStates[robotIdx]) {
            currentCombo.push_back(state);
            generateCombinations(robotIdx + 1, currentCombo);
            currentCombo.pop_back();
        }
    };
    
    std::vector<uint16_t> emptyCombo;
    generateCombinations(0, emptyCombo);
    
    std::cout << "Generated " << cartesianStates.size() << " cartesian combinations" << std::endl;
    
    // Create a combined automaton that represents the cartesian product
    spot::twa_graph_ptr cartesianProduct = spot::make_twa_graph(buchiSpot->get_dict());
    
    // Create a state for each cartesian combination
    for (size_t i = 0; i < cartesianStates.size(); ++i) {
        cartesianProduct->new_state();
    }
    
    // Set the initial state (all robots at initial state 0)
    cartesianProduct->set_init_state(0);
    
    // Add transitions: for each cartesian state, enumerate possible moves
    // Robots can move in ANY COMBINATION (in parallel), not just one at a time
    for (size_t cartIdx = 0; cartIdx < cartesianStates.size(); ++cartIdx) {
        const auto& currentCombo = cartesianStates[cartIdx];
        
        // Generate all non-empty subsets of robots (each subset can move together)
        for (uint8_t mask = 1; mask < (1 << numRobots); ++mask) {
            // mask represents which robots move: bit i set means robot i moves
            
            // Lambda to recursively generate all destination combinations for the moving robots
            std::function<void(int, std::vector<uint16_t>&)> generateDestinations =
                [&](int robotIdx, std::vector<uint16_t>& nextCombo) {
                if (robotIdx == numRobots) {
                    // Found a complete destination combo - now create edge to it
                    auto it = std::find(cartesianStates.begin(), cartesianStates.end(), nextCombo);
                    if (it != cartesianStates.end()) {
                        uint16_t dstCartIdx = std::distance(cartesianStates.begin(), it);
                        
                        // Label edge with COMPLETE proposition evaluation at destination state
                        bdd edgeLabel = bddtrue;
                        
                        for (const auto& batchAP : batchAPs) {
                            uint16_t apNodeId = batchAP.getAP();
                            uint16_t apId = batchAP.getAPId();
                            bool apSatisfied = false;
                            
                            // Check if ANY robot is at the AP's node
                            for (uint16_t robotPos : nextCombo) {
                                if (robotPos == apNodeId) {
                                    apSatisfied = true;
                                    break;
                                }
                            }
                            
                            std::string apName = "p" + std::to_string(apId);
                            spot::formula ap_formula = spot::formula::ap(apName);
                            auto& vm = buchiSpot->get_dict()->var_map;
                            auto it_ap = vm.find(ap_formula);
                            
                            if (it_ap != vm.end()) {
                                int varNum = it_ap->second;
                                bdd apVar = bdd_ithvar(varNum);
                                
                                if (apSatisfied) {
                                    edgeLabel &= apVar;
                                } else {
                                    edgeLabel &= !apVar;
                                }
                            }
                        }
                        
                        cartesianProduct->new_edge(cartIdx, dstCartIdx, edgeLabel);
                    }
                    return;
                }
                
                if (mask & (1 << robotIdx)) {
                    // Robot robotIdx is in the moving set - try all its destination states
                    uint16_t srcRobotState = currentCombo[robotIdx];
                    for (uint16_t dstRobotState : robotStates[robotIdx]) {
                        if (dstRobotState == srcRobotState) continue;  // Skip staying in same state
                        nextCombo[robotIdx] = dstRobotState;
                        generateDestinations(robotIdx + 1, nextCombo);
                    }
                } else {
                    // Robot robotIdx is not moving - it stays in place
                    nextCombo[robotIdx] = currentCombo[robotIdx];
                    generateDestinations(robotIdx + 1, nextCombo);
                }
            };
            
            std::vector<uint16_t> nextCombo = currentCombo;
            generateDestinations(0, nextCombo);
        }
    }
    
    spot::twa_graph_ptr productSpot = cartesianProduct;
    
    // Initialize state mapping with cartesian states
    initCartesianStateMapping(cartesianStates);
    
    // do the final synchronization of the product automaton
    productSpot = spot::product(buchiSpot, productSpot);
    // Export and update state mapping for final product
    std::ostringstream finalDotStream;
    spot::print_dot(finalDotStream, productSpot);
    std::string finalDotContent = finalDotStream.str();
    updateStateMapping(finalDotContent);
    
    // Store the Spot automaton and parse it using the already-populated stateMapping
    this->spotAutomaton = productSpot;
    
    // Now parse to build the internal representation (nodes, edges, accepting states)
    // This will use the stateMapping we just populated above
    std::ostringstream dotStream;
    spot::print_dot(dotStream, productSpot);
    parseProductFromDot(dotStream.str());
}

// Add an edge's per-robot travel times to each robot's running finish time, then level up
// the robots that arrived in the same region on this step.
//
// Robots converging on one region are discharging that region's proposition together, and the
// task is not complete until the last of them is in place, so none of them is free any earlier.
// That is the rule both approximate planners use - RandomSamplingTaskAllocation::applyStep and
// TaskAllocationAlgorithms::updateAllocatedRobotsToMaxTime - and without it the product charges
// each robot only its own travel time, letting a fast one start its next leg before its team has
// finished the current one. The product would then be costing a plan neither approximate planner
// is allowed to produce, so its figure would not bound theirs.
//
// Robots that did not change region are left alone: their travel time is zero and they are not
// part of this step's arrival.
static std::vector<uint32_t> applyStepTimes(const std::vector<uint32_t>& robotTimes,
                                            const std::vector<uint16_t>& edgeTimes,
                                            const std::vector<uint16_t>& srcStates,
                                            const std::vector<uint16_t>& dstStates) {
    std::vector<uint32_t> result = robotTimes;
    for (size_t i = 0; i < result.size() && i < edgeTimes.size(); ++i) {
        result[i] += edgeTimes[i];
    }

    auto moved = [&](size_t i) {
        return i < dstStates.size() && (i >= srcStates.size() || srcStates[i] != dstStates[i]);
    };

    // Latest arrival per destination region, over the robots that travelled to it
    std::map<uint16_t, uint32_t> arrival;
    for (size_t i = 0; i < result.size(); ++i) {
        if (!moved(i)) continue;
        uint32_t& latest = arrival[dstStates[i]];
        if (result[i] > latest) latest = result[i];
    }
    for (size_t i = 0; i < result.size(); ++i) {
        if (!moved(i)) continue;
        result[i] = arrival[dstStates[i]];
    }
    return result;
}

// The ordinary case: the step's per-robot travel times are the edge's stored weights, which
// measure each leg from one region's grid centre to the next.
static std::vector<uint32_t> addEdgeTimes(const std::vector<uint32_t>& robotTimes, const Edge& edge,
                                          const std::vector<uint16_t>& srcStates,
                                          const std::vector<uint16_t>& dstStates) {
    return applyStepTimes(robotTimes, edge.getWeight(), srcStates, dstStates);
}

// Makespan is the finish time of the slowest robot
static uint32_t makespanOf(const std::vector<uint32_t>& robotTimes) {
    return robotTimes.empty() ? 0 : *std::max_element(robotTimes.begin(), robotTimes.end());
}

// a dominates b if every robot finishes no later in a than in b
static bool dominates(const std::vector<uint32_t>& a, const std::vector<uint32_t>& b) {
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i] > b[i]) return false;
    }
    return true;
}

// Returns the optimal accepting path and its makespan in the product automaton.
// For Product automata: finds path to accepting state, loops back to accepting state, then one additional node.
// Each robot keeps its own running finish time along the path, so the cost of a path is the latest robot
// finish time (makespan) rather than the sum of each step's slowest robot.
std::tuple<std::vector<uint16_t>, uint32_t> ProductAutomaton::OptimalAcceptingPath() {
    // Check if the product automaton has any accepting states
    if (acceptingStates.empty()) {
        std::cerr << "No accepting states in the product automaton!" << std::endl;
        return std::make_tuple(std::vector<uint16_t>(), UINT32_MAX);
    }

    if (nodeMap.empty()) {
        std::cerr << "Product automaton is empty!" << std::endl;
        return std::make_tuple(std::vector<uint16_t>(), UINT32_MAX);
    }

    // Map node IDs to indices for label tracking
    std::map<uint16_t, int> nodeIdToIndex;
    std::vector<uint16_t> indexToNodeId;
    int idx = 0;
    size_t numRobots = 0;
    for (const auto& pair : nodeMap) {
        nodeIdToIndex[pair.first] = idx;
        indexToNodeId.push_back(pair.first);
        idx++;
        // Number of robots is the length of the per-robot edge weights
        if (pair.second) {
            for (const auto& edge : pair.second->getEdges()) {
                numRobots = std::max(numRobots, edge.getWeight().size());
            }
        }
    }

    int numNodes = indexToNodeId.size();

    // A node is on a cycle if its strongly connected component has more than one node or it has a self-loop
    std::vector<std::vector<int>> adj(numNodes);
    std::vector<bool> onCycle(numNodes, false);
    for (int i = 0; i < numNodes; ++i) {
        Node* node = nodeMap[indexToNodeId[i]];
        if (!node) continue;
        for (const auto& edge : node->getEdges()) {
            if (nodeIdToIndex.find(edge.getDstId()) == nodeIdToIndex.end())
                continue;
            int dstIdx = nodeIdToIndex[edge.getDstId()];
            adj[i].push_back(dstIdx);
            if (dstIdx == i) onCycle[i] = true;
        }
    }
    for (const auto& scc : getSCCs(adj)) {
        if (scc.size() > 1) {
            for (int nodeIdx : scc) onCycle[nodeIdx] = true;
        }
    }

    // Step 1 targets: accepting states that can loop back to themselves
    std::vector<bool> acceptingOnCycle(numNodes, false);
    for (int i = 0; i < numNodes; ++i) {
        acceptingOnCycle[i] = onCycle[i] &&
            std::find(acceptingStates.begin(), acceptingStates.end(), indexToNodeId[i]) != acceptingStates.end();
    }

    // A label is one way of reaching a node: the node, every robot's finish time, and the label it came from.
    // Labels from both searches share this vector so the full path can be rebuilt by following parents.
    struct Label {
        int nodeIdx;
        std::vector<uint32_t> robotTimes;
        int parent;
        bool alive;  // false once another label at the same node dominates it
    };
    std::vector<Label> labels;

    // Helper lambda: label-setting search from rootLabel to the target node with the lowest makespan.
    // Each node keeps every label whose robot times are not dominated by another label at that node,
    // because a label with a higher makespan now may still finish sooner if its slow robot is done working.
    // Labels are expanded in order of makespan, and makespan never decreases along a path,
    // so the first target label popped has the lowest makespan.
    // If skipStartNode=true, at least one transition is taken before a target counts,
    // so the start node itself only counts if it is reached again through a cycle.
    // Returns: index of the target label found, or -1
    // Where the robots actually are, as opposed to the centre of the region they are in. Used
    // for the first leg only; after that an arriving robot is on the centre in all three
    // planners, so the stored edge weights are right.
    const std::vector<Point> startPositions = mrsPtr ? mrsPtr->getRobotPositions()
                                                     : std::vector<Point>();

    // originsApply is set only for the search out of the initial product state. Elsewhere the
    // robots reached their region by travelling to its centre, which the edge weights assume.
    auto searchToTarget = [&](int rootLabel, bool skipStartNode, const std::vector<bool>& isTarget,
                              bool originsApply = false) -> int {
        std::vector<std::vector<int>> nodeLabels(numNodes);
        std::priority_queue<std::pair<uint32_t, int>, std::vector<std::pair<uint32_t, int>>, std::greater<>> pq;

        // When skipping, the root is not registered at its node, so a cycle back to it is not
        // rejected as dominated by the root's earlier times
        if (!skipStartNode) {
            nodeLabels[labels[rootLabel].nodeIdx].push_back(rootLabel);
        }
        pq.push({makespanOf(labels[rootLabel].robotTimes), rootLabel});

        while (!pq.empty()) {
            auto [currMakespan, currLabel] = pq.top();
            pq.pop();

            if (!labels[currLabel].alive)
                continue;

            // Check if current node is a target
            int currIdx = labels[currLabel].nodeIdx;
            if (!(skipStartNode && currLabel == rootLabel) && isTarget[currIdx]) {
                return currLabel;  // Found target
            }

            // Explore neighbors
            Node* currNode = nodeMap[indexToNodeId[currIdx]];
            if (!currNode) continue;
            for (const auto& edge : currNode->getEdges()) {
                if (nodeIdToIndex.find(edge.getDstId()) == nodeIdToIndex.end())
                    continue;
                int neighborIdx = nodeIdToIndex[edge.getDstId()];
                Node* neighborNode = nodeMap[indexToNodeId[neighborIdx]];
                if (!neighborNode) continue;
                const std::vector<uint16_t>& srcStates = currNode->getProductStates().second;
                const std::vector<uint16_t>& dstStates = neighborNode->getProductStates().second;
                std::vector<uint32_t> newTimes;
                if (originsApply && currLabel == rootLabel && !startPositions.empty()) {
                    // First leg: from each robot's own coordinates, not its region's centre
                    std::vector<uint16_t> firstTimes(numRobots, 0);
                    for (size_t i = 0; i < srcStates.size() && i < dstStates.size()
                                       && i < startPositions.size(); ++i) {
                        if (srcStates[i] == dstStates[i]) continue;
                        Robot* robot = mrsPtr->getRobot(i + 1);
                        if (!robot) continue;
                        firstTimes[i] = robot->getTravelTime(
                            startPositions[i], envPtr->TSStateIdToGridCenter(dstStates[i]));
                    }
                    newTimes = applyStepTimes(labels[currLabel].robotTimes, firstTimes,
                                              srcStates, dstStates);
                } else {
                    newTimes = addEdgeTimes(labels[currLabel].robotTimes, edge,
                                            srcStates, dstStates);
                }

                // Skip if an existing label at the neighbor is at least as good for every robot
                bool isDominated = false;
                for (int other : nodeLabels[neighborIdx]) {
                    if (dominates(labels[other].robotTimes, newTimes)) {
                        isDominated = true;
                        break;
                    }
                }
                if (isDominated) continue;

                // Remove existing labels at the neighbor that the new label beats for every robot
                auto& existing = nodeLabels[neighborIdx];
                existing.erase(std::remove_if(existing.begin(), existing.end(), [&](int other) {
                    if (dominates(newTimes, labels[other].robotTimes)) {
                        labels[other].alive = false;
                        return true;
                    }
                    return false;
                }), existing.end());

                labels.push_back({neighborIdx, newTimes, currLabel, true});
                int newLabel = labels.size() - 1;
                existing.push_back(newLabel);
                pq.push({makespanOf(newTimes), newLabel});
            }
        }
        return -1;
    };

    // Step 1: Find path from initial state (0) to the first accepting state that lies on a cycle
    // Take at least one transition so an accepting initial state still gets a full loop
    int startIdx = nodeIdToIndex[0];
    labels.push_back({startIdx, std::vector<uint32_t>(numRobots, 0), -1, true});
    int firstAcceptingLabel = searchToTarget(0, true, acceptingOnCycle, true);
    if (firstAcceptingLabel == -1) {
        std::cerr << "No path to accepting state found!" << std::endl;
        return std::make_tuple(std::vector<uint16_t>(), UINT32_MAX);
    }

    // Step 2: Find the cycle from the first accepting state back to that same accepting state,
    // continuing from the robot times at the end of step 1
    std::vector<bool> loopTarget(numNodes, false);
    loopTarget[labels[firstAcceptingLabel].nodeIdx] = true;
    int secondAcceptingLabel = searchToTarget(firstAcceptingLabel, true, loopTarget);
    if (secondAcceptingLabel == -1) {
        std::cerr << "No path to second accepting state found!" << std::endl;
        return std::make_tuple(std::vector<uint16_t>(), 0);
    }

    // Step 3: Get one additional node from second accepting state, the one with the lowest resulting makespan
    int finalLabel = secondAcceptingLabel;
    Node* secondNode = nodeMap[indexToNodeId[labels[secondAcceptingLabel].nodeIdx]];
    if (secondNode) {
        uint32_t bestMakespan = UINT32_MAX;
        int bestNeighborIdx = -1;
        std::vector<uint32_t> bestTimes;
        for (const auto& edge : secondNode->getEdges()) {
            if (nodeIdToIndex.find(edge.getDstId()) == nodeIdToIndex.end())
                continue;
            Node* nextNode = nodeMap[edge.getDstId()];
            if (!nextNode) continue;
            std::vector<uint32_t> newTimes = addEdgeTimes(
                labels[secondAcceptingLabel].robotTimes, edge,
                secondNode->getProductStates().second,
                nextNode->getProductStates().second);
            if (makespanOf(newTimes) < bestMakespan) {
                bestMakespan = makespanOf(newTimes);
                bestNeighborIdx = nodeIdToIndex[edge.getDstId()];
                bestTimes = newTimes;
            }
        }
        if (bestNeighborIdx != -1) {
            labels.push_back({bestNeighborIdx, bestTimes, secondAcceptingLabel, true});
            finalLabel = labels.size() - 1;
        }
    }

    // Reconstruct full path: initial → first accepting → around the cycle back to it → +1 node
    std::vector<int> pathLabels;
    for (int current = finalLabel; current != -1; current = labels[current].parent) {
        pathLabels.push_back(current);
    }
    std::reverse(pathLabels.begin(), pathLabels.end());

    std::vector<uint16_t> result;
    for (int label : pathLabels) {
        result.push_back(indexToNodeId[labels[label].nodeIdx]);
    }

    // Output path with the slowest robot's time for each step
    std::cout << "\nOptimal Accepting Path (with slowest robot time per step):" << std::endl;
    std::cout << "  Accepting states found: " << indexToNodeId[labels[firstAcceptingLabel].nodeIdx]
              << ", " << indexToNodeId[labels[secondAcceptingLabel].nodeIdx] << std::endl;
    std::cout << "  Path: ";
    for (size_t i = 0; i < pathLabels.size(); ++i) {
        if (i > 0) {
            const auto& prevTimes = labels[pathLabels[i - 1]].robotTimes;
            const auto& currTimes = labels[pathLabels[i]].robotTimes;
            uint32_t stepTime = 0;
            for (size_t r = 0; r < currTimes.size(); ++r) {
                stepTime = std::max(stepTime, currTimes[r] - prevTimes[r]);
            }
            std::cout << " -(" << stepTime << ")-> ";
        }
        std::cout << result[i];

        // Also show product states (robot positions)
        Node* node = nodeMap[result[i]];
        if (node) {
            auto productStates = node->getProductStates().second;
            std::cout << "[";
            for (size_t j = 0; j < productStates.size(); ++j) {
                if (j > 0) std::cout << ",";
                std::cout << productStates[j];
            }
            std::cout << "]";
        }
    }
    std::cout << std::endl;

    // The lasso is complete at the end of step 2: the robots run the prefix, then the cycle,
    // and repeat that cycle forever. Step 3's node is a continuation the plan never has to
    // reach, so its cost is not part of the plan's makespan. This mirrors the tree planner,
    // which reads its makespan off the optimal frontier node's PARENT for the same reason.
    // Charging it made the returned figure exceed what both approximate planners achieved,
    // which is impossible for an exact search and was how the defect was found.
    const auto& finalTimes = labels[secondAcceptingLabel].robotTimes;
    std::cout << "  Robot finish times: [";
    for (size_t r = 0; r < finalTimes.size(); ++r) {
        if (r > 0) std::cout << ",";
        std::cout << finalTimes[r];
    }
    std::cout << "]" << std::endl;
    uint32_t makespan = makespanOf(finalTimes);
    std::cout << "  Makespan: " << makespan << std::endl;

    return std::make_tuple(result, makespan);
}


// Parse product automaton from DOT representation (uses member variables envPtr and mrsPtr)
void ProductAutomaton::parseProductFromDot(const std::string& dotContent) {
    std::istringstream stream(dotContent);
    std::string line;
    std::map<unsigned, std::vector<std::pair<unsigned, std::string>>> edges;
    std::set<unsigned> acceptingNodeIds;

    // Create nodes based on all entries in stateMapping (already populated)
    for (const auto& mappingPair : stateMapping) {
        uint16_t nodeId = mappingPair.first;
        const std::string& label = mappingPair.second;
        Node* node = new Node(nodeId, label, true);
        add_Node(node);
    }

    while (std::getline(stream, line)) {
        
        // Trim line
        line.erase(0, line.find_first_not_of(" \t"));
        line.erase(line.find_last_not_of(" \t") + 1);
        
        if (line.empty() || line[0] == '}' || line[0] == '#') continue;
        
        // Check for accepting state marker: peripheries=2
        size_t bracket_start = line.find('[');
        if (bracket_start != std::string::npos && line.find("->") == std::string::npos) {
            unsigned nodeId;
            std::istringstream iss(line);
            if (iss >> nodeId) {
                if (nodeId != UINT_MAX && line.find("peripheries=2") != std::string::npos) {
                    acceptingNodeIds.insert(nodeId);
                }
            }
            continue;
        }
        
        // Check for edge definition: <src> -> <dst> [label="..."]
        size_t arrow_pos = line.find("->");
        if (arrow_pos != std::string::npos) {
            // Extract source
            unsigned src;
            std::istringstream src_stream(line.substr(0, arrow_pos));
            if (!(src_stream >> src)) continue;
            
            // Extract destination
            size_t after_arrow = arrow_pos + 2;
            size_t bracket_start = line.find('[', after_arrow);
            if (bracket_start == std::string::npos) continue;
            
            std::string dst_str = line.substr(after_arrow, bracket_start - after_arrow);
            dst_str.erase(0, dst_str.find_first_not_of(" \t"));
            dst_str.erase(dst_str.find_last_not_of(" \t") + 1);
            
            unsigned dst;
            if (!(std::istringstream(dst_str) >> dst)) continue;
            
            // Skip initial edge (I -> state)
            if (src == UINT_MAX) continue;
            
            // Extract edge label
            size_t bracket_end = line.find(']', bracket_start);
            if (bracket_end == std::string::npos) bracket_end = line.length();
            
            std::string bracket_content = line.substr(bracket_start + 1, bracket_end - bracket_start - 1);
            std::string edgeLabel = extractLabelFromDotBrackets(bracket_content);
            
            edges[src].push_back(std::make_pair(dst, edgeLabel));
        }
    }
    
    // Add edges - use member variables (envPtr and mrsPtr must be valid)
    if (envPtr == nullptr || mrsPtr == nullptr) {
        std::cerr << "ERROR: Environment or MultiRobotSystem pointers are null in parseProductFromDot!" << std::endl;
        return;
    }
    
    for (const auto& srcEntry : edges) {
        Node* srcNode = getNode(static_cast<uint16_t>(srcEntry.first));
        if (srcNode != nullptr) {
            for (const auto& dstLabelPair : srcEntry.second) {
                unsigned dst = dstLabelPair.first;
                const std::string& edgeLabel = dstLabelPair.second;
                if (dst <= UINT16_MAX) {
                    Node* dstNode = getNode(static_cast<uint16_t>(dst));
                    if (dstNode != nullptr) {
                        // Create edge object with trueAPs set to true
                        Edge edge_obj(static_cast<uint16_t>(dst), edgeLabel, true);
                        // Get the true atomic propositions for this edge. 
                        //the inner vectors represent conjunctions (AND) of APs that must all be satisfied.
                        // the outer vector represents disjunctions (OR) of these conjunctions
                        std::vector<std::vector<uint16_t>> trueAPs = edge_obj.getTrueAPs();
                        // Retrieve destination product states
                        std::vector<uint16_t> dstProductStates = dstNode->getProductStates().second;
                        //need to make sure the destination product states satisfy the trueAPs
                        // trueAPs is a disjunction (OR) of conjunctions (AND)
                        // At least one conjunction must be fully satisfied
                        bool satisfiesTrueAPs = false;
                        for (const auto& apSet : trueAPs) {
                            // For this conjunction, count how many APs are satisfied
                            int numSatisfied = 0;
                            for (uint16_t ap : apSet) {
                                std::vector<bool> requiredCapabilities = buchiPtr->getLTLFormula()->getRequiredCapabilities(ap);
                                // Collect capabilities from all robots at this AP location
                                std::vector<bool> teamCapabilities(requiredCapabilities.size(), false);
                                uint8_t robotIdx = 1;
                                for (uint16_t robotstate : dstProductStates) {
                                    if (robotstate == ap) {
                                        std::vector<bool> roboCaps = mrsPtr->getRobotCapabilities(robotIdx);
                                        // OR the capabilities together element-wise
                                        for (size_t j = 0; j < teamCapabilities.size() && j < roboCaps.size(); ++j) {
                                            teamCapabilities[j] = teamCapabilities[j] || roboCaps[j];
                                        }
                                    }
                                    robotIdx++;
                                }
                                // Check if team capabilities satisfy required capabilities (superset)
                                bool satisfiesRequired = true;
                                for (size_t j = 0; j < requiredCapabilities.size(); ++j) {
                                    if (requiredCapabilities[j] && !teamCapabilities[j]) {
                                        satisfiesRequired = false;
                                        break;
                                    }
                                }
                                if (satisfiesRequired) {
                                    numSatisfied++;
                                }
                            }
                            // If all APs in this conjunction are satisfied, this conjunction is true
                            if (numSatisfied == static_cast<int>(apSet.size())) {
                                satisfiesTrueAPs = true;
                                break;  // Found one satisfied conjunction, can add the edge
                            }
                        }
                        if (satisfiesTrueAPs) {
                            //set the weight for the edge object
                            edge_obj.setWeight(getEdgeWeight(srcNode, dstNode));
                            srcNode->addEdge(edge_obj);
                            numEdges++;
                            
                        }
                    }
                }
            }
        }
    }
    // Mark accepting states (peripheries=2 in DOT)
    for (unsigned nodeId : acceptingNodeIds) {
        if (nodeId <= UINT16_MAX) {
            setAccepting(static_cast<uint16_t>(nodeId));
        }
    }
}

// Extract label from DOT bracket content
std::string ProductAutomaton::extractLabelFromDotBrackets(const std::string& content) const {
    size_t label_pos = content.find("label=");
    if (label_pos == std::string::npos) return "true";
    
    label_pos += 6;  // strlen("label=")
    
    // Skip whitespace and opening quote
    while (label_pos < content.length() && (content[label_pos] == ' ' || content[label_pos] == '"')) {
        label_pos++;
    }
    
    std::string label;
    while (label_pos < content.length()) {
        char c = content[label_pos];
        
        if (c == '\\' && label_pos + 1 < content.length()) {
            char next = content[label_pos + 1];
            if (next == '"') {
                label += '"';
                label_pos += 2;
            } else if (next == 'n') {
                label += ':';
                label_pos += 2;
                
                // Skip whitespace after newline
                while (label_pos < content.length() && (content[label_pos] == ' ' || content[label_pos] == '\t')) {
                    label_pos++;
                }
                
                // Grab acceptance marks
                while (label_pos < content.length()) {
                    char c = content[label_pos];
                    if (c == '"') break;
                    label += c;
                    label_pos++;
                }
                break;
            } else {
                label += c;
                label_pos++;
            }
        } else if (c == '"') {
            break;
        } else {
            label += c;
            label_pos++;
        }
    }
    
    // Clean up label
    label.erase(label.find_last_not_of(" \t") + 1);
    return label.empty() ? "true" : label;
}

ProductAutomaton::~ProductAutomaton() {
    // Clean up dynamically allocated nodes
    for (auto& pair : nodeMap) {
        delete pair.second;
    }
    nodeMap.clear();
}

void ProductAutomaton::setAccepting(uint16_t stateId) {
    // Add to accepting states if not already present
    auto it = std::find(acceptingStates.begin(), acceptingStates.end(), stateId);
    if (it == acceptingStates.end()) {
        acceptingStates.push_back(stateId);
    }
}

bool ProductAutomaton::isAccepting(uint16_t stateId) const {
    auto it = std::find(acceptingStates.begin(), acceptingStates.end(), stateId);
    return it != acceptingStates.end();
}

const std::vector<uint16_t>& ProductAutomaton::getAcceptingStates() const {
    return acceptingStates;
}

void ProductAutomaton::add_Node(Node* node) {
    if (node == nullptr) return;
    
    uint16_t nodeId = node->getId();
    
    // Add to nodeMap for quick access
    nodeMap[nodeId] = node;
    
    // Increment node count
    numNodes++;
}

bool ProductAutomaton::isAdjacent(uint16_t srcId, uint16_t dstId) const {
    // Find source node
    auto it = nodeMap.find(srcId);
    if (it == nodeMap.end()) return false;
    
    Node* srcNode = it->second;
    
    // Check if there's an edge from srcNode to dstId
    return srcNode->isAdjacent(dstId);
}
void ProductAutomaton::addStateMapping(uint16_t productState, const std::string& label) {
    // Store the label string at this product state key
    stateMapping[productState] = label;
}

void ProductAutomaton::initStateMapping(const std::string& dotContent) {
    std::istringstream stream(dotContent);
    std::string line;
    
    while (std::getline(stream, line)) {
        // Trim line
        line.erase(0, line.find_first_not_of(" \t"));
        line.erase(line.find_last_not_of(" \t") + 1);
        
        if (line.empty() || line[0] == '}' || line[0] == '#') continue;
        
        // Check for node definition: <id> [label="..." peripheries=2 ...]
        size_t bracket_start = line.find('[');
        if (bracket_start != std::string::npos && line.find("->") == std::string::npos) {
            unsigned nodeId;
            std::istringstream iss(line);
            if (iss >> nodeId) {
                if (nodeId != UINT_MAX) {
                    // Extract label from node definition
                    size_t bracket_end = line.find(']', bracket_start);
                    if (bracket_end == std::string::npos) bracket_end = line.length();
                    
                    std::string bracket_content = line.substr(bracket_start + 1, bracket_end - bracket_start - 1);
                    std::string nodeLabel = extractLabelFromDotBrackets(bracket_content);
                    
                    stateMapping[static_cast<uint16_t>(nodeId)] = nodeLabel;
                }
            }
            continue;
        }
    }
}
void ProductAutomaton::updateStateMapping(const std::string& dotContent) {
    // Save a copy of the current stateMapping to reference old labels
    std::map<uint16_t, std::string> oldStateMapping = stateMapping;
    
    std::istringstream stream(dotContent);
    std::string line;
    std::set<unsigned> seenNodes;
    
     while (std::getline(stream, line)) {
        // Trim line
        line.erase(0, line.find_first_not_of(" \t"));
        line.erase(line.find_last_not_of(" \t") + 1);
        
        if (line.empty() || line[0] == '}' || line[0] == '#') continue;
        
        // Check for node definition: <id> [label="..." peripheries=2 ...]
        size_t bracket_start = line.find('[');
        if (bracket_start != std::string::npos && line.find("->") == std::string::npos) {
            unsigned nodeId;
            std::istringstream iss(line);
            if (iss >> nodeId) {
                if (nodeId != UINT_MAX) {
                    seenNodes.insert(nodeId);
                    
                    // Extract label from node definition
                    size_t bracket_end = line.find(']', bracket_start);
                    if (bracket_end == std::string::npos) bracket_end = line.length();
                    
                    std::string bracket_content = line.substr(bracket_start + 1, bracket_end - bracket_start - 1);
                    std::string nodeLabel = extractLabelFromDotBrackets(bracket_content);
                    
                    // The node label needs to be updated in the mapping
                    // Look up the old ID from the saved oldStateMapping
                    uint16_t oldId = getIdFromLabel(nodeLabel);
                    if (oldStateMapping.find(oldId) != oldStateMapping.end()) {
                        std::string oldLabel = oldStateMapping[oldId];
                        std::string expanded = replaceLabel(nodeLabel, oldLabel);
                        stateMapping[nodeId] = expanded;
                    } else {
                        stateMapping[nodeId] = nodeLabel;
                    }
                }
            }
            continue;
        }
        
    }
}

uint16_t ProductAutomaton::getIdFromLabel(const std::string& label) const {
    // The ID is the number after the comma
    size_t commaPos = label.find(',');
    if (commaPos != std::string::npos) {
        // Extract everything after the comma
        std::string afterComma = label.substr(commaPos + 1);
        // Trim whitespace
        afterComma.erase(0, afterComma.find_first_not_of(" \t"));
        afterComma.erase(afterComma.find_last_not_of(" \t") + 1);
        return static_cast<uint16_t>(std::stoi(afterComma));
    } else {
        // No comma found, return the whole label as the ID
        return static_cast<uint16_t>(std::stoi(label));
    }
}

std::string ProductAutomaton::replaceLabel(const std::string& oldLabel, const std::string& additionalLabel) {
    // Find the first comma
    size_t commaPos = oldLabel.find(',');
    if (commaPos != std::string::npos) {
        // Keep everything up to and including the comma, replace everything after
        return oldLabel.substr(0, commaPos + 1) + additionalLabel;
    } else {
        // No comma found, append with comma
        std::string newLabel = oldLabel;
        if (!newLabel.empty()) {
            newLabel += ",";
        }
        newLabel += additionalLabel;
        return newLabel;
    }
}


std::string ProductAutomaton::getStateMapping(uint16_t productState) const {
    auto it = stateMapping.find(productState);
    if (it != stateMapping.end()) {
        return it->second;
    }
    
    // Return empty string if state not found
    return "";
}

void ProductAutomaton::initCartesianStateMapping(std::vector<std::vector<uint16_t>> cartesianStates) {
    for (const auto& stateVector : cartesianStates) {
        std::ostringstream labelStream;
        for (size_t i = 0; i < stateVector.size(); ++i) {
            if (i > 0) {
                labelStream << ",";
            }
            labelStream << stateVector[i];
        }
        std::string label = labelStream.str();
        uint16_t productState = static_cast<uint16_t>(stateMapping.size());
        stateMapping[productState] = label;
    }
}
std::vector<uint16_t> ProductAutomaton::getEdgeWeight(Node* srcNode, Node* dstNode) const {
    // Defensive checks
    if (srcNode == nullptr || dstNode == nullptr) {
        std::cerr << "ERROR: getEdgeWeight called with null node!" << std::endl;
        return {0};
    }
    
    // MUST use member variables - env and mrs must be valid at this point
    if (envPtr == nullptr || mrsPtr == nullptr) {
        std::cerr << "ERROR: Environment or MultiRobotSystem pointers are null in getEdgeWeight!" << std::endl;
        return {0};
    }
    
    // One travel time per robot, robots that do not move stay at 0
    std::vector<uint16_t> times(mrsPtr->getNumRobots(), 0);

    try {
        std::vector<uint16_t> srcProductStates = srcNode->getProductStates().second;
        std::vector<uint16_t> dstProductStates = dstNode->getProductStates().second;

        // If product states are empty, return all zeros (no weight can be computed)
        if (srcProductStates.empty() || dstProductStates.empty()) {
            return times;
        }

        for (size_t i = 0; i < srcProductStates.size(); ++i) {
            uint16_t srcState = srcProductStates[i];
            uint16_t dstState = (i < dstProductStates.size()) ? dstProductStates[i] : srcState;
            
            if (srcState != dstState) {
                // Bounds check on robot index
                if (i >= mrsPtr->getNumRobots()) {
                    std::cerr << "ERROR: Robot index " << i << " exceeds " << mrsPtr->getNumRobots() << " robots!" << std::endl;
                    continue;
                }
                
                auto robot = mrsPtr->getRobot(i + 1);
                if (robot == nullptr) {
                    std::cerr << "ERROR: getRobot returned nullptr for robot " << i << std::endl;
                    continue;
                }
                
                auto srcGridCenter = envPtr->TSStateIdToGridCenter(srcState);
                auto dstGridCenter = envPtr->TSStateIdToGridCenter(dstState);
                
                times[i] = robot->getTravelTime(srcGridCenter, dstGridCenter);
            }
        }
    } catch (const std::exception& e_ex) {
        std::cerr << "ERROR in getEdgeWeight: " << e_ex.what() << std::endl;
        return std::vector<uint16_t>(mrsPtr->getNumRobots(), 0);
    } catch (...) {
        std::cerr << "ERROR in getEdgeWeight: Unknown exception!" << std::endl;
        return std::vector<uint16_t>(mrsPtr->getNumRobots(), 0);
    }

    return times;
}


