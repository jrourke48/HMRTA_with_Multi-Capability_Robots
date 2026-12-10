#ifndef BUDGET_STUDY_REPLAY_COMMON_H
#define BUDGET_STUDY_REPLAY_COMMON_H

#include <map>
#include <string>
#include <vector>

#include "../include/Environment/Environment.h"
#include "../include/MultiRobotSystem/MultiRobotSystem.h"
#include "../../Automatons/BuchiAutomaton.h"

/**
 * @file replay_common.h
 * @brief Re-plans the configurations where one planner clearly beat the other, and draws both.
 *
 * The budget study records makespans and then throws the planners away, so no plan survives a
 * run. To look at *why* a planner won a case, that case has to be rebuilt and planned again.
 * select_showcase.py picks the cases and writes data/showcase_targets.csv; this driver reads the
 * lines belonging to its own sweep, and the per-sweep binaries rebuild the configurations from
 * the same configs_*.cpp factories the study used, so a replay is the same problem.
 *
 * The tree planner is deterministic, so a replay must reproduce its recorded makespan exactly -
 * a mismatch is recorded rather than smoothed over, because it would mean the configuration is
 * not being rebuilt faithfully. The sampler is not deterministic, so it is run several times and
 * the run closest to the study's median is the one drawn; the drawing is labelled with its own
 * measured makespan, never the recorded one.
 */
namespace replay {

/** One line of data/showcase_targets.csv: a configuration to rebuild, plan and draw. */
struct Target {
    std::string side;                       // "tree" or "sampler" - which planner won it
    int rank = 0;                           // 1 is the largest margin on that side
    std::string sweep;
    std::string params;                     // "name=value;name=value", the join key
    double budget_multiplier = 0.0;
    double budget_seconds = 0.0;            // what the sampler is given, floor already applied
    double recorded_tree_makespan = 0.0;
    double recorded_tree_time_ms = 0.0;
    double recorded_sampler_makespan = 0.0; // median over the study's trials
    double recorded_gap_pct = 0.0;
    int trials_won = 0;
    int trials = 0;
};

class Showcase {
public:
    /**
     * @param sweepName        Must match the `sweep` column of the targets file.
     * @param parameterColumns This sweep's parameter names, in the order its driver passes them -
     *                         the same order budget_common.cpp wrote them to the study CSV, which
     *                         is what select_showcase.py built the join key from.
     */
    Showcase(const std::string& sweepName, const std::vector<std::string>& parameterColumns);
    ~Showcase();

    /** Read the targets belonging to this sweep. Returns how many were found. */
    size_t load(const std::string& targetsCsv);

    /** Open the per-sweep output CSV and make sure the image directory exists. */
    bool open(const std::string& renderedCsv, const std::string& imageDir);

    /**
     * @brief The target for this configuration, or nullptr when it was not selected.
     *
     * The per-sweep binaries walk their whole grid, so this is the cheap test that keeps planning
     * off the configurations nobody asked to see.
     */
    const Target* wanted(const std::vector<std::string>& key) const;

    /** Plan the configuration with both planners and draw both plans. */
    bool render(const Target& target,
                BuchiAutomaton* buchi, Environment* env, MultiRobotSystem* mrs);

    /** Close the file and report what was drawn, missed, and failed to reproduce. */
    void close();

    size_t rendered() const { return rendered_; }

private:
    std::string sweep_;
    std::vector<std::string> parameterColumns_;
    std::map<std::string, Target> targets_;   // params text -> target
    std::string imageDir_;
    void* out_ = nullptr;                     // std::ofstream, kept out of the header
    size_t rendered_ = 0;
    size_t mismatched_ = 0;

    /** How many sampler runs to take before drawing the most representative one. */
    static const int kSamplerAttempts = 3;
};

/** The configuration key as select_showcase.py wrote it: `name=value;name=value`. */
std::string paramsText(const std::vector<std::string>& parameterColumns,
                       const std::vector<std::string>& key);

}  // namespace replay

#endif  // BUDGET_STUDY_REPLAY_COMMON_H
