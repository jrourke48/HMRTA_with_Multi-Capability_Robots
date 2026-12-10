#include "replay_common.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "../include/TaskAllocationAlgorithms.h"
#include "../include/RandomSamplingAlgo/RandomSamplingTaskAllocation.h"

namespace replay {
namespace {

double nowSeconds() {
    return std::chrono::duration<double>(
               std::chrono::high_resolution_clock::now().time_since_epoch()).count();
}

/** Split a CSV line on commas. No field this file reads is ever quoted. */
std::vector<std::string> splitCSV(const std::string& line) {
    std::vector<std::string> fields;
    std::string field;
    std::istringstream stream(line);
    while (std::getline(stream, field, ',')) {
        if (!field.empty() && field.back() == '\r') field.pop_back();
        fields.push_back(field);
    }
    return fields;
}

double toDouble(const std::string& text) {
    if (text.empty()) return 0.0;
    return std::strtod(text.c_str(), nullptr);
}

/** Column index by name, or -1 when the column is absent. */
int columnOf(const std::vector<std::string>& header, const std::string& name) {
    const auto it = std::find(header.begin(), header.end(), name);
    return it == header.end() ? -1 : static_cast<int>(it - header.begin());
}

}  // namespace

std::string paramsText(const std::vector<std::string>& parameterColumns,
                       const std::vector<std::string>& key) {
    std::string text;
    for (size_t i = 0; i < parameterColumns.size() && i < key.size(); ++i) {
        if (i) text += ";";
        text += parameterColumns[i] + "=" + key[i];
    }
    return text;
}

Showcase::Showcase(const std::string& sweepName,
                   const std::vector<std::string>& parameterColumns)
    : sweep_(sweepName), parameterColumns_(parameterColumns) {}

Showcase::~Showcase() {
    delete static_cast<std::ofstream*>(out_);
}

size_t Showcase::load(const std::string& targetsCsv) {
    std::ifstream in(targetsCsv);
    if (!in) {
        std::cout << "  Could not open " << targetsCsv
                  << " - run select_showcase.py first" << std::endl;
        return 0;
    }

    std::string line;
    if (!std::getline(in, line)) return 0;
    const std::vector<std::string> header = splitCSV(line);

    const int sideCol = columnOf(header, "side");
    const int rankCol = columnOf(header, "rank");
    const int sweepCol = columnOf(header, "sweep");
    const int paramsCol = columnOf(header, "params");
    const int multCol = columnOf(header, "budget_multiplier");
    const int budgetCol = columnOf(header, "budget_seconds");
    const int treeSpanCol = columnOf(header, "tree_makespan");
    const int treeTimeCol = columnOf(header, "tree_time_ms");
    const int samplerSpanCol = columnOf(header, "sampler_makespan_median");
    const int gapCol = columnOf(header, "median_gap_pct");
    const int wonCol = columnOf(header, "trials_won");
    const int trialsCol = columnOf(header, "trials");

    const int needed = std::max({sideCol, rankCol, sweepCol, paramsCol, multCol, budgetCol,
                                 treeSpanCol, treeTimeCol, samplerSpanCol, gapCol, wonCol,
                                 trialsCol});
    if (sideCol < 0 || rankCol < 0 || sweepCol < 0 || paramsCol < 0 || budgetCol < 0 ||
        treeSpanCol < 0 || samplerSpanCol < 0) {
        std::cout << "  " << targetsCsv << " is missing expected columns" << std::endl;
        return 0;
    }

    while (std::getline(in, line)) {
        if (line.empty()) continue;
        const std::vector<std::string> fields = splitCSV(line);
        if (static_cast<int>(fields.size()) <= needed) continue;
        if (fields[sweepCol] != sweep_) continue;

        Target target;
        target.side = fields[sideCol];
        target.rank = std::atoi(fields[rankCol].c_str());
        target.sweep = fields[sweepCol];
        target.params = fields[paramsCol];
        target.budget_multiplier = toDouble(fields[multCol]);
        target.budget_seconds = toDouble(fields[budgetCol]);
        target.recorded_tree_makespan = toDouble(fields[treeSpanCol]);
        target.recorded_tree_time_ms = toDouble(fields[treeTimeCol]);
        target.recorded_sampler_makespan = toDouble(fields[samplerSpanCol]);
        target.recorded_gap_pct = toDouble(fields[gapCol]);
        target.trials_won = std::atoi(fields[wonCol].c_str());
        target.trials = std::atoi(fields[trialsCol].c_str());
        targets_[target.params] = target;
    }

    std::cout << "  " << targets_.size() << " showcase targets for " << sweep_ << std::endl;
    return targets_.size();
}

bool Showcase::open(const std::string& renderedCsv, const std::string& imageDir) {
    imageDir_ = imageDir;
    const std::string make = "mkdir -p \"" + imageDir + "\"";
    if (system(make.c_str()) != 0) {
        std::cout << "  Could not create " << imageDir << std::endl;
        return false;
    }

    std::ofstream* file = new std::ofstream(renderedCsv);
    if (!file->is_open()) {
        std::cout << "  Could not write " << renderedCsv << std::endl;
        delete file;
        return false;
    }
    out_ = file;

    *file << "side,rank,sweep,params,budget_multiplier,budget_seconds,"
          << "recorded_tree_makespan,recorded_sampler_makespan,recorded_gap_pct,"
          << "trials_won,trials,"
          << "replay_tree_makespan,replay_tree_time_ms,replay_sampler_makespan,"
          << "replay_sampler_iterations,replay_gap_pct,tree_reproduced,outcome_reproduced,"
          << "tree_image,sampler_image\n";
    return true;
}

const Target* Showcase::wanted(const std::vector<std::string>& key) const {
    const auto found = targets_.find(paramsText(parameterColumns_, key));
    return found == targets_.end() ? nullptr : &found->second;
}

bool Showcase::render(const Target& target,
                      BuchiAutomaton* buchi, Environment* env, MultiRobotSystem* mrs) {
    std::ofstream* file = static_cast<std::ofstream*>(out_);
    if (!file || !buchi || !env || !mrs) return false;

    std::ostringstream stem;
    stem << target.side << "_" << std::setw(2) << std::setfill('0') << target.rank
         << "_" << target.sweep;
    const std::string treeImage = stem.str() + "_tree";
    const std::string samplerImage = stem.str() + "_sampler";

    // ---- tree planner -------------------------------------------------------------------
    // Either planner leaves the team parked wherever its plan ended, and planning from there
    // charges nothing for work already done - that was this project's makespan-of-1 bug. So both
    // planners here start from the team's declared initial positions.
    mrs->resetRobotPositions();
    TaskAllocationAlgorithms tree(buchi, env, mrs);
    const double treeStart = nowSeconds();
    tree.intensiveInterTaskRelationshipTreeSearch(buchi, env, mrs);
    const double treeMs = (nowSeconds() - treeStart) * 1000.0;
    const double treeMakespan = tree.getMetrics().solution_quality_.tree_makespan_seconds;
    tree.visualizeOptimalPath(imageDir_ + "/" + treeImage);

    // ---- sampler ------------------------------------------------------------------------
    // Several attempts, drawing whichever lands closest to the median the study recorded. Best-of
    // would flatter the sampler and worst-of would libel it; closest-to-median is the run the
    // reader is actually being told about. Each improvement redraws, so one plan survives on disk.
    double bestDiff = -1.0;
    double samplerMakespan = 0.0;
    unsigned samplerIterations = 0;
    for (int attempt = 0; attempt < kSamplerAttempts; ++attempt) {
        RandomSamplingTaskAllocation sampler(buchi, env, mrs, target.budget_seconds);
        sampler.run();
        const double makespan = static_cast<double>(sampler.getOptimalMakespan());
        if (makespan <= 0.0) continue;          // found nothing, so there is nothing to draw
        const double diff = std::fabs(makespan - target.recorded_sampler_makespan);
        if (bestDiff < 0.0 || diff < bestDiff) {
            bestDiff = diff;
            samplerMakespan = makespan;
            samplerIterations = static_cast<unsigned>(sampler.getIterations());
            sampler.visualizeOptimalPath(imageDir_ + "/" + samplerImage);
        }
    }

    const double gap = treeMakespan > 0.0
        ? 100.0 * (samplerMakespan - treeMakespan) / treeMakespan : 0.0;
    // The tree planner is deterministic, so anything other than its recorded makespan means the
    // configuration was not rebuilt faithfully, and every number on the drawing is then suspect
    const bool treeReproduced = std::fabs(treeMakespan - target.recorded_tree_makespan) < 0.5;
    const bool outcomeReproduced = (target.side == "tree") ? gap > 0.0 : gap < 0.0;
    if (!treeReproduced) ++mismatched_;

    *file << target.side << "," << target.rank << "," << target.sweep << ","
          << target.params << "," << target.budget_multiplier << ","
          << target.budget_seconds << "," << target.recorded_tree_makespan << ","
          << target.recorded_sampler_makespan << "," << target.recorded_gap_pct << ","
          << target.trials_won << "," << target.trials << ","
          << treeMakespan << "," << treeMs << "," << samplerMakespan << ","
          << samplerIterations << "," << gap << ","
          << (treeReproduced ? "yes" : "NO") << ","
          << (outcomeReproduced ? "yes" : "NO") << ","
          << treeImage << ".png," << samplerImage << ".png\n";
    file->flush();
    ++rendered_;

    std::cout << "    drawn: " << target.side << " #" << target.rank
              << "  tree " << treeMakespan << "s (recorded " << target.recorded_tree_makespan
              << "s)  sampler " << samplerMakespan << "s (recorded "
              << target.recorded_sampler_makespan << "s)";
    if (!treeReproduced) std::cout << "  [TREE MAKESPAN MISMATCH]";
    if (!outcomeReproduced) std::cout << "  [outcome not reproduced]";
    std::cout << std::endl;
    return true;
}

void Showcase::close() {
    std::ofstream* file = static_cast<std::ofstream*>(out_);
    if (file) {
        file->close();
        delete file;
        out_ = nullptr;
    }
    std::cout << "\n  " << sweep_ << ": drew " << rendered_ << " of " << targets_.size()
              << " targets." << std::endl;
    if (rendered_ < targets_.size()) {
        std::cout << "  " << (targets_.size() - rendered_) << " targets were never reached - "
                  << "the grid in this binary no longer matches the one the study swept."
                  << std::endl;
    }
    if (mismatched_) {
        std::cout << "  " << mismatched_ << " tree makespans did not match the recorded value. "
                  << "The tree planner is deterministic, so investigate before quoting these."
                  << std::endl;
    }
}

}  // namespace replay
