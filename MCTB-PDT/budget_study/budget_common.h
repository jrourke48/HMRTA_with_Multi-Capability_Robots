#ifndef BUDGET_STUDY_COMMON_H
#define BUDGET_STUDY_COMMON_H

#include <map>
#include <string>
#include <vector>

#include "../include/Environment/Environment.h"
#include "../include/MultiRobotSystem/MultiRobotSystem.h"
#include "../../Automatons/BuchiAutomaton.h"

/**
 * @file budget_common.h
 * @brief Shared driver for the sampler budget study.
 *
 * The random sampler is an anytime method, so the only honest way to report its quality is
 * against a stated search budget. This study runs it at five multiples of the tree planner's
 * runtime and repeats each one, so the spread as well as the mean is available.
 *
 * The tree planner is never run here. Its measured runtime and makespan are read back out of the
 * CSVs the sweeps already wrote, which keeps hours of compute off the clock and, more
 * importantly, keys every budget to exactly the tree numbers already plotted in the trend
 * figures - the two sets of figures cannot disagree about what the tree did.
 */
namespace budget {

/** Search budgets, as multiples of the tree planner's measured runtime. */
const std::vector<double>& multipliers();

/** Peak resident set size in MB. */
double memoryUsageMB();

/** What the sweep recorded for one configuration. */
struct TreeRecord {
    double computation_time_ms = 0.0;
    double makespan_seconds = 0.0;
};

/**
 * @brief One sweep's budget study: reads its tree timings, runs the sampler, writes the rows.
 *
 * A configuration is identified by the same parameter columns the sweep wrote, in the same
 * order, so the lookup key is just those values as strings. Build the key with the same
 * formatting the sweep used (`std::to_string` on a double yields six decimals) or the join
 * will silently miss.
 */
class Study {
public:
    Study(const std::string& sweepName, const std::vector<std::string>& parameterColumns);
    ~Study();

    /** Read every per-configuration CSV in @p dataDir. Returns the number of rows indexed. */
    size_t loadTreeRecords(const std::string& dataDir);

    /**
     * @brief Open the output CSV.
     *
     * @param append When true, rows are added to whatever is already in the file and the header
     *               is written only if the file is new or empty. Repeat trials from a later run
     *               therefore accumulate rather than replacing the earlier ones. The `trial`
     *               column restarts at 1 in each run, so it identifies a trial within its run,
     *               not across the file; the analysis counts rows per configuration rather than
     *               distinct trial numbers, so that is harmless.
     */
    bool open(const std::string& outputPath, int trials, bool append = false);

    /**
     * @brief Run the sampler at every budget, @p trials times each, and write the rows.
     *
     * Skips the configuration and records a miss when @p key is absent from the loaded CSVs,
     * since without a recorded tree runtime there is no budget to derive.
     * @return True when the configuration was found and sampled.
     */
    bool run(const std::vector<std::string>& key,
             BuchiAutomaton* buchi, Environment* env, MultiRobotSystem* mrs);

    /** Close the file and print how many configurations were sampled, missed and written. */
    void close();

    size_t sampled() const { return sampled_; }
    size_t missed() const { return missed_; }

private:
    std::string sweep_;
    std::vector<std::string> parameterColumns_;
    std::map<std::vector<std::string>, TreeRecord> records_;
    void* out_ = nullptr;          // std::ofstream, hidden to keep this header light
    int trials_ = 1;
    size_t sampled_ = 0;
    size_t missed_ = 0;
    size_t rows_ = 0;
};

/** How many trials to average, from `--trials=N`. Defaults to 1. */
int parseTrials(int argc, char** argv);

/** True when `--append` was given: add to the existing CSV instead of replacing it. */
bool parseAppend(int argc, char** argv);

}  // namespace budget

#endif  // BUDGET_STUDY_COMMON_H
