// imu_noise_probe: noise of the Xsens IMU while the robot stands still.
//
// Configures the IMU with an output profile, records every packet for a fixed
// time and reports, per axis: bias (mean), standard deviation, peak-to-peak,
// Allan deviation (the value at tau = 1 s is the noise density) and, for the
// orientation, the drift. If the data shows the robot moved, the result is
// marked invalid.
#include "../imu/configure_xsens.hpp"
#include "imu_noise.hpp"
#include <algorithm>
#include <atomic>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

Journaller* gJournal = nullptr;

namespace {

using probe::BasicStats;
using probe::allanDeviation;
using probe::basicStats;
using probe::linearSlope;
using probe::unwrapDegrees;

constexpr double kSettleSeconds = 2.0;      // let the filter settle before recording
constexpr double kMinSeconds = 10;
constexpr double kMaxSeconds = 600;
constexpr double kStillGyroLimit = 0.1;     // rad/s; any sample above means the robot moved
constexpr double kStillTiltLimitDeg = 0.5;  // gravity direction (1 s accel means) may not turn more
constexpr double kGravity = 9.80665;
constexpr double kRadToDeg = 180.0 / M_PI;

std::atomic<bool> running(true);

struct Options {
    double seconds = 60;
    std::string profile = "fast";
    std::string csv;
};

void printUsage()
{
    std::cout
        << "Usage: imu_noise_probe [--seconds S] [--profile NAME] [--csv FILE]\n"
        << "Records the IMU while the robot stands still and reports the noise of the\n"
        << "gyro, accelerometer and orientation. Do not touch the robot while it runs.\n"
        << "Stop the hardware interface first so only one process owns the IMU.\n\n"
        << "Options:\n"
        << "  --seconds S     recording time, " << kMinSeconds << "-" << kMaxSeconds
        << " s (default 60)\n"
        << "  --profile NAME  IMU output profile: baseline, fast, fast500 or fast250\n"
        << "                  (default fast, as in config_v3.yaml)\n"
        << "  --csv FILE      write every packet (device time, gyro, accel, roll/pitch/yaw)\n";
}

// Returns 0 to run, 1 for --help, 2 on a usage error.
int parseArgs(int argc, char** argv, Options& o)
{
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") return 1;
        if (i + 1 >= argc || arg.rfind("--", 0) != 0) {
            std::cerr << (arg.rfind("--", 0) == 0 ? arg + " needs a value" : "Unexpected argument " + arg)
                      << '\n';
            return 2;
        }
        const std::string value = argv[++i];
        try {
            size_t used = value.size();
            if (arg == "--seconds") o.seconds = std::stod(value, &used);
            else if (arg == "--profile") o.profile = value;
            else if (arg == "--csv") o.csv = value;
            else {
                std::cerr << "Unknown option " << arg << '\n';
                return 2;
            }
            if (used != value.size()) throw std::invalid_argument(value);
        } catch (const std::exception&) {
            std::cerr << "Invalid value for " << arg << ": " << value << '\n';
            return 2;
        }
    }
    if (!(o.seconds >= kMinSeconds && o.seconds <= kMaxSeconds)) {
        std::cerr << "--seconds must be " << kMinSeconds << "-" << kMaxSeconds << '\n';
        return 2;
    }
    return 0;
}

// One packet. Fields the packet did not carry are NaN.
struct Record {
    double t = NAN;  // device time (SampleTimeFine), s, from the first record
    double gyro[3] = {NAN, NAN, NAN};
    double accel[3] = {NAN, NAN, NAN};
    double rpy[3] = {NAN, NAN, NAN};
};

// Keeps every packet while recording is on (ImuSharedData keeps only the latest).
class Recorder : public XsCallback {
public:
    void reserve(size_t n) { records_.reserve(n); }
    void start() { std::lock_guard<std::mutex> lock(mutex_); recording_ = true; }
    void stop() { std::lock_guard<std::mutex> lock(mutex_); recording_ = false; }
    std::vector<Record> take()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return std::move(records_);
    }
    uint64_t packets() const { std::lock_guard<std::mutex> lock(mutex_); return packets_; }
    uint64_t missing() const { std::lock_guard<std::mutex> lock(mutex_); return missing_; }
    uint64_t noTime() const { std::lock_guard<std::mutex> lock(mutex_); return no_time_; }
    uint64_t backward() const { std::lock_guard<std::mutex> lock(mutex_); return backward_; }
    double maxBackwardMs() const { std::lock_guard<std::mutex> lock(mutex_); return max_backward_ * 0.1; }

protected:
    void onLiveDataAvailable(XsDevice*, const XsDataPacket* packet) override
    {
        if (!packet) return;
        std::lock_guard<std::mutex> lock(mutex_);
        if (!recording_) return;
        ++packets_;
        if (packet->containsPacketCounter()) {
            const uint16_t counter = packet->packetCounter();
            const uint16_t delta = static_cast<uint16_t>(counter - previous_counter_);
            if (have_counter_ && delta > 1 && delta < 32768) missing_ += delta - 1;
            previous_counter_ = counter;
            have_counter_ = true;
        }
        Record r;
        if (packet->containsSampleTimeFine()) {
            const uint32_t ticks = packet->sampleTimeFine();  // 10 kHz, wraps after ~5 days
            if (have_ticks_) {
                // Signed step: packets can arrive with a slightly earlier time than the
                // one before (e.g. orientation vs high-rate packets); as an unsigned
                // difference that would be a jump of ~5 days. Also handles the wrap.
                const int32_t step = static_cast<int32_t>(ticks - previous_ticks_);
                device_ticks_ += step;
                if (step < 0) {
                    ++backward_;
                    max_backward_ = std::max<int64_t>(max_backward_, -static_cast<int64_t>(step));
                }
            }
            previous_ticks_ = ticks;
            have_ticks_ = true;
            r.t = device_ticks_ * 1e-4;
        } else {
            ++no_time_;
        }
        if (packet->containsRateOfTurnHR()) {
            const auto g = packet->rateOfTurnHR();
            for (int i = 0; i < 3; ++i) r.gyro[i] = g[i];
        }
        if (packet->containsAccelerationHR()) {
            const auto a = packet->accelerationHR();
            for (int i = 0; i < 3; ++i) r.accel[i] = a[i];
        }
        if (packet->containsOrientation()) {
            const auto e = packet->orientationEuler();  // degrees
            r.rpy[0] = e.roll();
            r.rpy[1] = e.pitch();
            r.rpy[2] = e.yaw();
        }
        records_.push_back(r);
    }

private:
    mutable std::mutex mutex_;
    bool recording_ = false;
    std::vector<Record> records_;
    uint64_t packets_ = 0, missing_ = 0, no_time_ = 0;
    uint16_t previous_counter_ = 0;
    uint32_t previous_ticks_ = 0;
    int64_t device_ticks_ = 0;
    uint64_t backward_ = 0;
    int64_t max_backward_ = 0;
    bool have_counter_ = false, have_ticks_ = false;
};

// Samples of one axis, with their device times.
struct Axis {
    std::vector<double> t, v;
};

template <typename Get>
Axis collect(const std::vector<Record>& records, Get get)
{
    Axis a;
    for (const auto& r : records) {
        const double x = get(r);
        if (std::isnan(x) || std::isnan(r.t)) continue;
        a.t.push_back(r.t);
        a.v.push_back(x);
    }
    return a;
}

// Sample rate from the device clock.
double rateHz(const Axis& a)
{
    if (a.t.size() < 2 || a.t.back() <= a.t.front()) return NAN;
    return (a.t.size() - 1) / (a.t.back() - a.t.front());
}

void printRow(const char* label, const double (&v)[3], const char* fmt = "%12.4f")
{
    std::printf("  %-26s", label);
    for (double x : v) {
        if (std::isnan(x)) std::printf("%12s", "-");
        else std::printf(fmt, x);
    }
    std::printf("\n");
}

// Mean, std, peak-to-peak and ADEV(1 s) of three axes, printed in display units.
void printSensor(const char* title, const Axis (&axes)[3], double fs, double unit, const char* unit_name,
                 double density_unit, const char* density_name)
{
    double mean[3], sd[3], p2p[3], density[3];
    for (int i = 0; i < 3; ++i) {
        const BasicStats s = basicStats(axes[i].v);
        mean[i] = s.mean * unit;
        sd[i] = s.stddev * unit;
        p2p[i] = (s.max - s.min) * unit;
        const size_t m = static_cast<size_t>(std::lround(fs));
        density[i] = allanDeviation(axes[i].v, m) * density_unit;
    }
    const std::string heading = std::string(title) + " (" + unit_name + ")";
    std::printf("\n%-28s%12s%12s%12s\n", heading.c_str(), "x", "y", "z");
    printRow("mean (bias)", mean);
    printRow("std", sd);
    printRow("peak-to-peak", p2p);
    const std::string label = std::string("ADEV@1s ") + density_name;
    printRow(label.c_str(), density);
}

// tau is set from the gyro rate; accel uses the same tau at its own rate.
void printAllanTable(const Axis (&gyro)[3], const Axis (&accel)[3], double fs, double accel_fs,
                     double seconds)
{
    std::printf("\nAllan deviation (gyro mrad/s, accel mm/s^2)\n");
    std::printf("  %10s%10s%10s%10s%10s%10s%10s\n", "tau_s", "gx", "gy", "gz", "ax", "ay", "az");
    size_t last_m = 0;
    for (double tau : {0.0, 0.003, 0.01, 0.03, 0.1, 0.3, 1.0, 3.0, 10.0, 30.0, 100.0}) {
        const size_t m = std::max<size_t>(1, static_cast<size_t>(std::lround(tau * fs)));
        if (m == last_m || m / fs > seconds / 4) continue;  // too few averages past T/4
        last_m = m;
        std::printf("  %10.3f", m / fs);
        for (const auto& a : gyro) std::printf("%10.4f", allanDeviation(a.v, m) * 1e3);
        const size_t ma = std::max<size_t>(1, static_cast<size_t>(std::lround(m / fs * accel_fs)));
        for (const auto& a : accel) std::printf("%10.4f", allanDeviation(a.v, ma) * 1e3);
        std::printf("\n");
    }
}

bool writeCsv(const std::string& path, const std::vector<Record>& records)
{
    std::ofstream out(path);
    if (!out) return false;
    out << "t_s,gx,gy,gz,ax,ay,az,roll_deg,pitch_deg,yaw_deg\n";
    char buf[64];
    auto cell = [&](double x) {
        if (!std::isnan(x)) {
            std::snprintf(buf, sizeof(buf), "%.9g", x);
            out << buf;
        }
    };
    for (const auto& r : records) {
        cell(r.t);
        for (double x : r.gyro) { out << ','; cell(x); }
        for (double x : r.accel) { out << ','; cell(x); }
        for (double x : r.rpy) { out << ','; cell(x); }
        out << '\n';
    }
    return static_cast<bool>(out);
}

// Largest angle between the accel means of any two 1 s blocks, i.e. how far
// the gravity direction turned. Noise averages out, a real tilt does not.
double maxGravityTurnDeg(const Axis (&accel)[3], double fs)
{
    const size_t n = std::min({accel[0].v.size(), accel[1].v.size(), accel[2].v.size()});
    const size_t block = std::max<size_t>(1, static_cast<size_t>(std::lround(fs)));
    if (n < block) return NAN;
    std::vector<std::array<double, 3>> dirs;  // unit vectors
    for (size_t start = 0; start + block <= n; start += block) {
        std::array<double, 3> b = {0, 0, 0};
        for (int i = 0; i < 3; ++i)
            for (size_t k = start; k < start + block; ++k) b[i] += accel[i].v[k];
        const double norm = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
        for (double& x : b) x /= norm;
        dirs.push_back(b);
    }
    double worst = 0;
    for (size_t i = 0; i < dirs.size(); ++i)
        for (size_t j = i + 1; j < dirs.size(); ++j) {
            const double c = dirs[i][0] * dirs[j][0] + dirs[i][1] * dirs[j][1] + dirs[i][2] * dirs[j][2];
            worst = std::max(worst, std::acos(std::min(1.0, c)) * kRadToDeg);
        }
    return worst;
}

// Rate used for Allan deviation: the device-clock rate, or the profile rate if
// the device clock disagrees by more than 10% (then the device time is suspect).
double samplingRate(const char* name, const Axis& a, int profile_hz)
{
    const double measured = rateHz(a);
    if (std::fabs(measured / profile_hz - 1) <= 0.1) return measured;
    std::printf("warning: %s rate from the device clock is %.3g Hz, profile says %d Hz; using %d Hz\n",
                name, measured, profile_hz, profile_hz);
    return profile_hz;
}

// Prints the report. Returns false if the robot moved or data is missing.
bool analyze(const std::vector<Record>& records, double seconds, const std::array<int, 3>& profile_hz)
{
    Axis gyro[3], accel[3], rpy[3];
    for (int i = 0; i < 3; ++i) {
        gyro[i] = collect(records, [i](const Record& r) { return r.gyro[i]; });
        accel[i] = collect(records, [i](const Record& r) { return r.accel[i]; });
        rpy[i] = collect(records, [i](const Record& r) { return r.rpy[i]; });
    }
    rpy[2].v = unwrapDegrees(rpy[2].v);
    std::printf("samples: q %zu / gyro %zu / accel %zu, rate (device clock): q %.1f / gyro %.1f / "
                "accel %.1f Hz\n",
                rpy[0].v.size(), gyro[0].v.size(), accel[0].v.size(), rateHz(rpy[0]), rateHz(gyro[0]),
                rateHz(accel[0]));
    if (gyro[0].v.size() < 100 || accel[0].v.size() < 100 || rpy[0].v.size() < 10) {
        std::cerr << "Not enough IMU samples with device time.\n";
        return false;
    }

    const double gyro_fs = samplingRate("gyro", gyro[0], profile_hz[1]);
    const double accel_fs = samplingRate("accel", accel[0], profile_hz[2]);
    printSensor("gyro", gyro, gyro_fs, 1e3, "mrad/s", kRadToDeg, "(deg/s/rtHz)");
    printSensor("accel", accel, accel_fs, 1.0, "m/s^2", 1e6 / kGravity, "(ug/rtHz)");
    double norm_sum = 0;
    size_t norm_n = 0;
    for (const auto& r : records) {
        if (std::isnan(r.accel[0])) continue;
        norm_sum += std::sqrt(r.accel[0] * r.accel[0] + r.accel[1] * r.accel[1] + r.accel[2] * r.accel[2]);
        ++norm_n;
    }
    std::printf("  %-26s%12.4f  (standard gravity %.4f)\n", "|accel| mean", norm_sum / norm_n, kGravity);

    double mean[3], sd[3], p2p[3], drift[3];
    for (int i = 0; i < 3; ++i) {
        const BasicStats s = basicStats(rpy[i].v);
        mean[i] = s.mean;
        sd[i] = s.stddev;
        p2p[i] = s.max - s.min;
        drift[i] = linearSlope(rpy[i].t, rpy[i].v) * 60;
    }
    std::printf("\n%-28s%12s%12s%12s\n", "orientation (deg)", "roll", "pitch", "yaw");
    printRow("mean", mean);
    printRow("std", sd);
    printRow("peak-to-peak", p2p);
    printRow("drift (deg/min, fit)", drift);

    printAllanTable(gyro, accel, gyro_fs, accel_fs, seconds);

    // Still check, on raw sensor values: gyro magnitude, and how far the gravity
    // direction (accel averaged over 1 s blocks) turns. Not the fused roll/pitch:
    // the filter output can drift while the body does not move.
    double max_gyro = 0;
    for (const auto& r : records) {
        if (std::isnan(r.gyro[0])) continue;
        max_gyro = std::max(max_gyro,
                            std::sqrt(r.gyro[0] * r.gyro[0] + r.gyro[1] * r.gyro[1] + r.gyro[2] * r.gyro[2]));
    }
    const double max_tilt = maxGravityTurnDeg(accel, accel_fs);
    const bool still = max_gyro <= kStillGyroLimit && max_tilt <= kStillTiltLimitDeg;
    std::printf("\nstill check: max |gyro| %.4f rad/s (limit %.2f), gravity direction turned %.3f deg "
                "(limit %.1f) -> %s\n",
                max_gyro, kStillGyroLimit, max_tilt, kStillTiltLimitDeg,
                still ? "still" : "MOVED, the numbers above include motion and are not noise");
    const double filter_tilt = std::max(p2p[0], p2p[1]);
    if (still && filter_tilt > max_tilt + 0.2)
        std::printf("note: roll/pitch from the IMU filter moved %.3f deg while gravity turned %.3f deg; "
                    "that is filter drift, not motion\n",
                    filter_tilt, max_tilt);
    return still;
}

} // namespace

int main(int argc, char** argv)
{
    Options o;
    const int parsed = parseArgs(argc, argv, o);
    if (parsed != 0) {
        printUsage();
        return parsed == 1 ? 0 : 2;
    }
    ImuOutputProfile profile;
    try {
        profile = imuOutputProfile(o.profile);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 2;
    }
    std::signal(SIGINT, [](int) { running = false; });

    XsControl* control = XsControl::construct();
    if (!control) return 1;
    XsPortInfo port;
    for (const auto& candidate : XsScanner::scanPorts()) {
        if (candidate.deviceId().isMti() || candidate.deviceId().isMtig()) {
            port = candidate;
            break;
        }
    }
    if (port.empty() || !control->openPort(port.portName().toStdString(), port.baudrate())) {
        std::cerr << "No usable MTi port.\n";
        control->destruct();
        return 1;
    }
    std::cout << "[imu] port=" << port.portName().toStdString()
              << " baud=" << XsBaud::rateToNumeric(port.baudrate()) << '\n'
              << "[imu] profile=" << o.profile << " q/gyro/accel_hz=" << profile.hz[0] << "/"
              << profile.hz[1] << "/" << profile.hz[2] << '\n';
    XsDevice* device = control->device(port.deviceId());
    Recorder recorder;
    const int max_hz = *std::max_element(profile.hz.begin(), profile.hz.end());
    recorder.reserve(static_cast<size_t>(o.seconds * max_hz * 1.1) + 1000);
    device->addCallbackHandler(&recorder);

    int result = 1;
    if (!configureXsens(*device, profile, port.baudrate())) {
        std::cerr << "IMU configuration failed.\n";
    } else {
        std::this_thread::sleep_for(std::chrono::duration<double>(kSettleSeconds));
        std::cout << "Keep the robot still. Recording " << o.seconds << " s (Ctrl+C to stop early)...\n";
        recorder.start();
        const auto start = std::chrono::steady_clock::now();
        double elapsed = 0;
        int next_report = 10;
        while (running && elapsed < o.seconds) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            if (elapsed >= next_report && elapsed < o.seconds) {
                std::cout << "  " << next_report << " s, " << recorder.packets() << " packets\n";
                next_report += 10;
            }
        }
        recorder.stop();
        const auto records = recorder.take();
        const bool stopped_early = !running;
        std::printf("\nrecorded %.1f s%s: %llu packets, missing %llu, without device time %llu\n", elapsed,
                    stopped_early ? " (stopped early)" : "",
                    static_cast<unsigned long long>(recorder.packets()),
                    static_cast<unsigned long long>(recorder.missing()),
                    static_cast<unsigned long long>(recorder.noTime()));
        if (stopped_early && elapsed < kMinSeconds) {
            std::cerr << "Stopped before " << kMinSeconds << " s; no result.\n";
        } else {
            if (recorder.missing() > 0)
                std::cout << "warning: packets were lost; Allan deviation assumes evenly spaced samples\n";
            if (recorder.backward() > 0)
                std::printf("note: device time stepped back %llu times (max %.1f ms); packets are kept in "
                            "arrival order\n",
                            static_cast<unsigned long long>(recorder.backward()), recorder.maxBackwardMs());
            const bool ok = analyze(records, elapsed, profile.hz);
            if (!o.csv.empty()) {
                if (writeCsv(o.csv, records)) std::cout << "wrote " << o.csv << '\n';
                else std::cerr << "Could not write " << o.csv << '\n';
            }
            result = ok ? 0 : 1;
        }
    }
    device->removeCallbackHandler(&recorder);
    control->closePort(port.portName().toStdString());
    control->destruct();
    return result;
}
