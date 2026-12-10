#include "budget_common.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <dirent.h>
#include <fstream>
#include <iostream>
#include <sstream>
#include <sys/resource.h>

#include "../include/RandomSamplingAlgo/RandomSamplingTaskAllocation.h"

namespace budget {
namespace {

// A tree search too fast to measure would leave the budget at zero, which the sampler reads as
// "no limit" and would never stop on.
const double kMinSeconds = 0.01;

double nowSeconds() {
    return std::chrono::duration<double>(
               std::chrono::high_resolution_clock::now().time_since_epoch()).count();
}

/** Split a CSV line on commas. The sweeps never quote a field, so this is sufficient. */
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

bool endsWith(const std::string& text, const std::string& suffix) {
    return text.size() >= suffix.size() &&
           text.compare(text.size() - suffix.size(), suffix.size(), suffix) == 0;
}

}  // namespace

const std::vector<double>& multipliers() {
    static const std::vector<double> kMultipliers = {5.0, 20.0, 40.0, 70.0, 100.0};
    return kMultipliers;
}

double memoryUsageMB() {
    struct rusage usage;
    getrusage(RUSAGE_SELF, &usage);
    return static_cast<double>(usage.ru_maxrss) / 1024.0;
}

Study::Study(const std::string& sweepName, const std::vector<std::string>& parameterColumns)
    : sweep_(sweepName), parameterColumns_(parameterColumns) {}

Study::~Study() {
    delete static_cast<std::ofstream*>(out_);
}

size_t Study::loadTreeRecords(const std::string& dataDir) {
    DIR* dir = opendir(dataDir.c_str());
    if (!dir) {
        std::cout << "  Could not open " << dataDir << std::endl;
        return 0;
    }

    std::vector<std::string> files;
    while (struct dirent* entry = readdir(dir)) {
        const std::string name = entry->d_name;
        if (!endsWith(name, ".csv")) continue;
        // Aggregates, not per-configuration rows
        if (name == "statistics.csv" || name == "combined_long.csv") continue;
        files.push_back(dataDir + "/" + name);
    }
    closedir(dir);
    std::sort(files.begin(), files.end());

    size_t indexed = 0;
    for (const std::string& path : files) {
        std::ifstream in(path);
        if (!in) continue;

        std::string line;
        if (!std::getline(in, line)) continue;
        const std::vector<std::string> header = splitCSV(line);

        // Locate this sweep's parameter columns plus the two tree metrics
        std::vector<int> keyIndex;
        for (const std::string& column : parameterColumns_) {
            const auto it = std::find(header.begin(), header.end(), column);
            keyIndex.push_back(it == header.end() ? -1
                                                  : static_cast<int>(it - header.begin()));
        }
        const auto timeIt = std::find(header.begin(), header.end(), "total_computation_time_ms");
        const auto spanIt = std::find(header.begin(), header.end(), "tree_makespan_seconds");
        if (timeIt == header.end() || spanIt == header.end()) continue;
        if (std::find(keyIndex.begin(), keyIndex.end(), -1) != keyIndex.end()) continue;

        const int timeCol = static_cast<int>(timeIt - header.begin());
        const int spanCol = static_cast<int>(spanIt - header.begin());

        while (std::getline(in, line)) {
            if (line.empty()) continue;
            const std::vector<std::string> fields = splitCSV(line);
            if (static_cast<int>(fields.size()) <= std::max(timeCol, spanCol)) continue;

            std::vector<std::string> key;
            for (int column : keyIndex) {
                if (column >= static_cast<int>(fields.size())) { key.clear(); break; }
                key.push_back(fields[column]);
            }
            if (key.size() != parameterColumns_.size()) continue;

            // A configuration may appear more than once (the sampler was briefly swept over
            // several budgets, writing a row each). The tree figures are identical across those
            // rows, so the first one is as good as any.
            if (records_.count(key)) continue;

            TreeRecord record;
            record.computation_time_ms = toDouble(fields[timeCol]);
            record.makespan_seconds = toDouble(fields[spanCol]);
            records_[key] = record;
            ++indexed;
        }
    }

    std::cout << "  Indexed " << indexed << " configurations from " << files.size()
              << " CSV files in " << dataDir << std::endl;
    return indexed;
}

bool Study::open(const std::string& outputPath, int trials, bool append) {
    trials_ = trials < 1 ? 1 : trials;

    // Decided before opening: opening in append mode would itself create the file
    bool needHeader = true;
    if (append) {
        std::ifstream existing(outputPath, std::ios::ate | std::ios::binary);
        if (existing.is_open() && existing.tellg() > 0) needHeader = false;
    }

    std::ofstream* file = new std::ofstream(
        outputPath, append ? (std::ios::out | std::ios::app) : std::ios::out);
    if (!file->is_open()) {
        std::cout << "  Could not write " << outputPath << std::endl;
        delete file;
        return false;
    }
    out_ = file;

    if (needHeader) {
        *file << "sweep";
        for (const std::string& column : parameterColumns_) *file << "," << column;
        *file << ",budget_multiplier,trial,sampler_makespan,sampler_time_s,sampler_iterations"
              << ",sampler_memory_MB,tree_makespan,tree_time_ms\n";
    } else {
        std::cout << "  Appending to the existing " << outputPath << std::endl;
    }
    return true;
}

bool Study::run(const std::vector<std::string>& key,
                BuchiAutomaton* buchi, Environment* env, MultiRobotSystem* mrs) {
    std::ofstream* file = static_cast<std::ofstream*>(out_);
    if (!file || !buchi || !env || !mrs) return false;

    const auto found = records_.find(key);
    if (found == records_.end()) {
        // No recorded tree runtime means no budget to derive, so there is nothing to run
        ++missed_;
        return false;
    }
    const TreeRecord& tree = found->second;

    for (double multiplier : multipliers()) {
        double seconds = multiplier * tree.computation_time_ms / 1000.0;
        if (seconds < kMinSeconds) seconds = kMinSeconds;

        for (int trial = 1; trial <= trials_; ++trial) {
            const double memoryBefore = memoryUsageMB();
            const double start = nowSeconds();
            // Must stay a double: the uint16_t overload would be selected by an integral type
            // and silently turn the budget into an iteration cap.
            RandomSamplingTaskAllocation sampler(buchi, env, mrs, seconds);
            sampler.run();
            const double elapsed = nowSeconds() - start;

            *file << sweep_;
            for (const std::string& value : key) *file << "," << value;
            *file << "," << multiplier
                  << "," << trial
                  << "," << static_cast<double>(sampler.getOptimalMakespan())
                  << "," << elapsed
                  << "," << static_cast<unsigned>(sampler.getIterations())
                  << "," << (memoryUsageMB() - memoryBefore)
                  << "," << tree.makespan_seconds
                  << "," << tree.computation_time_ms << "\n";
            ++rows_;
        }
    }
    file->flush();
    ++sampled_;
    return true;
}

void Study::close() {
    std::ofstream* file = static_cast<std::ofstream*>(out_);
    if (file) {
        file->close();
        delete file;
        out_ = nullptr;
    }
    std::cout << "\n  " << sweep_ << ": sampled " << sampled_ << " configurations, wrote "
              << rows_ << " rows (" << multipliers().size() << " budgets x " << trials_
              << " trials)." << std::endl;
    if (missed_) {
        std::cout << "  " << missed_ << " configurations had no recorded tree runtime and were "
                  << "skipped. Re-run that sweep first if this is unexpected." << std::endl;
    }
}

bool parseAppend(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--append") return true;
    }
    return false;
}

int parseTrials(int argc, char** argv) {
    const std::string prefix = "--trials=";
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument.rfind(prefix, 0) == 0) {
            const int value = std::atoi(argument.substr(prefix.size()).c_str());
            return value < 1 ? 1 : value;
        }
    }
    return 1;
}

}  // namespace budget
