// Helpers shared by the motor test tools (motor_probe, motor_step_probe).
#pragma once
#include "../pineapple_hardware/motor_config.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <vector>

namespace probe {

using Clock = std::chrono::steady_clock;

inline double toMs(Clock::duration d) { return std::chrono::duration<double, std::milli>(d).count(); }

struct Stats {
    std::vector<double> samples;
    size_t lost = 0;

    double min() const { return samples.empty() ? NAN : *std::min_element(samples.begin(), samples.end()); }
    double max() const { return samples.empty() ? NAN : *std::max_element(samples.begin(), samples.end()); }
    double mean() const
    {
        return samples.empty() ? NAN
                               : std::accumulate(samples.begin(), samples.end(), 0.0) / samples.size();
    }
    // Nearest-rank percentile, p in (0, 1].
    double percentile(double p) const
    {
        if (samples.empty()) return NAN;
        std::vector<double> sorted = samples;
        std::sort(sorted.begin(), sorted.end());
        size_t rank = static_cast<size_t>(std::ceil(p * sorted.size()));
        return sorted[std::max<size_t>(rank, 1) - 1];
    }
};

inline const char* motorTypeName(int type)
{
    for (const auto& entry : kMotorTypeByName)
        if (entry.second == type) return entry.first.c_str();
    return "?";
}

} // namespace probe
