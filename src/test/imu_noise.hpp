// Noise statistics for imu_noise_probe. No hardware access, so the math can be
// checked against synthetic data.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace probe {

struct BasicStats {
    size_t n = 0;
    double mean = NAN;
    double stddev = NAN;
    double min = NAN;
    double max = NAN;
};

// Two-pass mean/std, so a large offset (e.g. gravity) does not eat precision.
inline BasicStats basicStats(const std::vector<double>& v)
{
    BasicStats s;
    s.n = v.size();
    if (v.empty()) return s;
    double sum = 0;
    for (double x : v) sum += x;
    s.mean = sum / v.size();
    double sq = 0;
    for (double x : v) sq += (x - s.mean) * (x - s.mean);
    s.stddev = std::sqrt(sq / v.size());
    const auto mm = std::minmax_element(v.begin(), v.end());
    s.min = *mm.first;
    s.max = *mm.second;
    return s;
}

// Overlapping Allan deviation of a rate signal sampled at a fixed rate, for an
// averaging time of m samples. White noise with standard deviation sigma gives
// sigma / sqrt(m), so the value at tau = 1 s is the noise density per sqrt(Hz).
// Returns NaN when there are not enough samples (needs 2m < n).
inline double allanDeviation(const std::vector<double>& v, size_t m)
{
    const size_t n = v.size();
    if (m == 0 || 2 * m >= n) return NAN;
    double mean = 0;
    for (double x : v) mean += x;
    mean /= n;
    // theta[k] = sum of the first k samples, offset removed (does not change ADEV).
    std::vector<double> theta(n + 1, 0.0);
    for (size_t i = 0; i < n; ++i) theta[i + 1] = theta[i] + (v[i] - mean);
    const size_t terms = n - 2 * m + 1;
    double sum = 0;
    for (size_t k = 0; k < terms; ++k) {
        const double d = theta[k + 2 * m] - 2 * theta[k + m] + theta[k];
        sum += d * d;
    }
    return std::sqrt(sum / (2.0 * m * m * terms));
}

// Least-squares slope of v over t (units of v per unit of t).
inline double linearSlope(const std::vector<double>& t, const std::vector<double>& v)
{
    const size_t n = std::min(t.size(), v.size());
    if (n < 2) return NAN;
    double mt = 0, mv = 0;
    for (size_t i = 0; i < n; ++i) { mt += t[i]; mv += v[i]; }
    mt /= n;
    mv /= n;
    double num = 0, den = 0;
    for (size_t i = 0; i < n; ++i) {
        num += (t[i] - mt) * (v[i] - mv);
        den += (t[i] - mt) * (t[i] - mt);
    }
    return den > 0 ? num / den : NAN;
}

// Removes +-360 deg jumps, e.g. yaw crossing +-180 deg.
inline std::vector<double> unwrapDegrees(std::vector<double> v)
{
    double offset = 0;
    for (size_t i = 1; i < v.size(); ++i) {
        const double raw_prev = v[i - 1] - offset;
        const double d = v[i] - raw_prev;
        if (d > 180) offset -= 360;
        else if (d < -180) offset += 360;
        v[i] += offset;
    }
    return v;
}

} // namespace probe
