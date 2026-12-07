// motor_step_probe: how long a Damiao motor takes to act on a command.
//
// motor_probe measures the communication round trip with zero-torque commands.
// This tool sends a small MIT position step to one joint at a time and times,
// from the first step command, when the feedback shows the torque change, the
// start of motion and 50% / 90% of the step. All other motors on the same
// USB2CANFD are held at their start position with the same kp/kd.
#include "probe_util.hpp"
#include "step_response.hpp"
#include <atomic>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace probe;

constexpr auto kReplyTimeout = std::chrono::milliseconds(10);
constexpr double kHoldSeconds = 0.5;
constexpr double kTrialSeconds = 0.6;
constexpr size_t kBaselineFrames = 50;  // frames averaged as the state before a step
constexpr double kRoomFactor = 1.5;     // need this many steps of room before a limit
constexpr double kAbortFactor = 3.0;    // abort if q leaves the hold position by this many steps
constexpr int kCountdownSeconds = 3;

std::atomic<bool> running(true);

struct Options {
    int joint = -1;  // -1: every joint in the config
    double step = 0.1;
    double kp = 20;
    double kd = 1.0;
    int trials = 6;
    double period_ms = 1.0;
    std::string csv;
    std::string config = "../config/config.yaml";
};

void printUsage()
{
    std::cout
        << "Usage: motor_step_probe [options] [config.yaml]\n"
        << "Sends a small MIT position step to each joint, one at a time, and measures\n"
        << "how long the motor takes to act: torque response, start of motion, 50% and\n"
        << "90% of the step. Other motors on the same USB2CANFD hold their position.\n"
        << "The tested joint moves: hang the robot up first.\n"
        << "Stop the hardware interface first so only one process owns the USB2CANFD.\n\n"
        << "Options:\n"
        << "  --joint N       test only joint N (index in the config, e.g. 0-7 for config_v3.yaml)\n"
        << "  --step RAD      step size, 0 < RAD <= 0.5 (default 0.1)\n"
        << "  --kp KP         position gain, 0 < KP <= 500 (default 20)\n"
        << "  --kd KD         damping gain, 0 <= KD <= 5 (default 1.0)\n"
        << "  --trials N      steps per joint, alternating out and back (default 6)\n"
        << "  --period-ms MS  command period, 0.5-10 ms (default 1; the interface uses 2)\n"
        << "  --csv FILE      write every feedback frame of every trial to FILE\n"
        << "Default config: ../config/config.yaml\n";
}

// Returns 0 to run, 1 for --help, 2 on a usage error.
int parseArgs(int argc, char** argv, Options& o)
{
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") return 1;
        if (arg.rfind("--", 0) != 0) {
            o.config = arg;
            continue;
        }
        if (i + 1 >= argc) {
            std::cerr << arg << " needs a value\n";
            return 2;
        }
        const std::string value = argv[++i];
        try {
            size_t used = 0;
            if (arg == "--joint") o.joint = std::stoi(value, &used);
            else if (arg == "--step") o.step = std::stod(value, &used);
            else if (arg == "--kp") o.kp = std::stod(value, &used);
            else if (arg == "--kd") o.kd = std::stod(value, &used);
            else if (arg == "--trials") o.trials = std::stoi(value, &used);
            else if (arg == "--period-ms") o.period_ms = std::stod(value, &used);
            else if (arg == "--csv") { o.csv = value; used = value.size(); }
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
    if (!(o.step > 0 && o.step <= 0.5)) { std::cerr << "--step must be in (0, 0.5]\n"; return 2; }
    if (!(o.kp > 0 && o.kp <= 500)) { std::cerr << "--kp must be in (0, 500]\n"; return 2; }
    if (!(o.kd >= 0 && o.kd <= 5)) { std::cerr << "--kd must be in [0, 5]\n"; return 2; }
    if (o.trials < 1 || o.trials > 100) { std::cerr << "--trials must be 1-100\n"; return 2; }
    if (!(o.period_ms >= 0.5 && o.period_ms <= 10)) { std::cerr << "--period-ms must be 0.5-10\n"; return 2; }
    return 0;
}

std::string hex(unsigned v)
{
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%x", v);
    return buf;
}

std::string fmt(double v, const char* format = "%7.2f")
{
    if (std::isnan(v)) return "      -";
    char buf[32];
    std::snprintf(buf, sizeof(buf), format, v);
    return buf;
}

// Wait for the motor's next feedback frame after a command.
bool waitReply(const damiao::Motor& motor, uint64_t before, damiao::FeedbackSnapshot& feedback,
               Clock::time_point& received)
{
    const auto start = Clock::now();
    while (Clock::now() - start < kReplyTimeout) {
        feedback = motor.GetFeedback();
        if (feedback.sequence != before) {
            received = Clock::now();
            return true;
        }
        std::this_thread::yield();
    }
    return false;
}

struct DeviceRun {
    damiao::Motor_Control* control = nullptr;
    std::vector<std::shared_ptr<damiao::Motor>> motors;
    std::vector<double> hold_q;  // motor coordinates
    size_t other_lost = 0;
};

struct JointSummary {
    int joint = 0;
    std::string device;
    uint16_t can_id = 0;
    int type = 0;
    std::string status = "ok";
    Stats reply, torque, move, t50, t90, overshoot;
    int trials_run = 0;
    size_t lost = 0;
};

// Send commands every period for `seconds`: the tested motor first (its frames
// are timed from the first send), then the hold command to every other motor.
// Returns false and sets `abort_reason` on Ctrl+C, a motor fault or runaway.
bool runPhase(DeviceRun& d, size_t tested, double q_cmd, double seconds, double q_hold, const Options& o,
              std::vector<StepSample>* out, size_t& lost, std::string& abort_reason)
{
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double, std::milli>(o.period_ms));
    const auto length = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
    Clock::time_point t0{}, next{};
    bool first = true;
    while (first || Clock::now() - t0 < length) {
        if (!running) {
            abort_reason = "interrupted";
            return false;
        }
        damiao::Motor& motor = *d.motors[tested];
        const uint64_t before = motor.GetFeedback().sequence;
        const auto sent = Clock::now();
        if (first) {
            t0 = sent;
            next = sent;
            first = false;
        }
        d.control->control_mit(motor, o.kp, o.kd, q_cmd, 0, 0);
        damiao::FeedbackSnapshot fb{};
        Clock::time_point received;
        if (waitReply(motor, before, fb, received)) {
            if (out) out->push_back({toMs(received - t0), q_cmd, fb.q, fb.dq, fb.tau});
            if (fb.error > 1) {
                abort_reason = "tested motor reported error " + hex(fb.error);
                return false;
            }
            if (std::fabs(fb.q - q_hold) > kAbortFactor * o.step) {
                abort_reason = "tested joint moved more than " + fmt(kAbortFactor * o.step, "%.2f") +
                               " rad from its hold position";
                return false;
            }
        } else {
            ++lost;
        }
        for (size_t j = 0; j < d.motors.size(); ++j) {
            if (j == tested) continue;
            damiao::Motor& other = *d.motors[j];
            const uint64_t other_before = other.GetFeedback().sequence;
            d.control->control_mit(other, o.kp, o.kd, d.hold_q[j], 0, 0);
            damiao::FeedbackSnapshot other_fb{};
            Clock::time_point other_received;
            if (!waitReply(other, other_before, other_fb, other_received)) {
                ++d.other_lost;
            } else if (other_fb.error > 1) {
                abort_reason = "motor CAN_ID " + hex(other.GetCanId()) + " reported error " + hex(other_fb.error);
                return false;
            }
        }
        // Do not burst to catch up after a slow cycle.
        next = std::max(next + period, Clock::now());
        std::this_thread::sleep_until(next);
    }
    return true;
}

// Test the selected joints of one USB2CANFD device. Returns false if the run
// must stop (setup failure or abort).
bool runDevice(const MotorConfig& cfg, int joint_base, const std::vector<size_t>& local_joints,
               const Options& o, std::ofstream* csv, std::vector<JointSummary>& summary)
{
    std::cout << "\n[step] device=" << cfg.name << " dev_sn=" << cfg.dev_sn << '\n';
    std::vector<damiao::DmActData> dm_data;
    for (size_t i = 0; i < cfg.can_id_list.size(); i++) {
        dm_data.push_back(damiao::DmActData{.motorType = static_cast<damiao::DM_Motor_Type>(cfg.motor_type[i]),
                                            .mode = damiao::MIT_MODE,
                                            .can_id = cfg.can_id_list[i],
                                            .mst_id = cfg.mst_id_list[i]});
    }
    std::unique_ptr<damiao::Motor_Control> control;  // destroyed first: disables the motors
    try {
        control = std::make_unique<damiao::Motor_Control>(1000000, 5000000, cfg.dev_sn, &dm_data);
    } catch (const std::exception& e) {
        std::cerr << "USB2CANFD setup failed: " << e.what() << '\n';
        return false;
    }
    DeviceRun d;
    d.control = control.get();
    for (auto can_id : cfg.can_id_list) d.motors.push_back(control->getMotor(can_id));

    // Read every start position without commanding torque.
    for (size_t j = 0; j < d.motors.size(); ++j) {
        bool ok = false;
        for (int attempt = 0; attempt < 5 && !ok; ++attempt) {
            const uint64_t before = d.motors[j]->GetFeedback().sequence;
            control->refresh_motor_status(*d.motors[j]);
            damiao::FeedbackSnapshot fb{};
            Clock::time_point received;
            ok = waitReply(*d.motors[j], before, fb, received);
            if (ok) d.hold_q.push_back(fb.q);
        }
        if (!ok) {
            std::cerr << "No feedback from motor CAN_ID=0x" << std::hex << cfg.can_id_list[j] << std::dec
                      << "; check wiring and IDs with motor_probe first.\n";
            return false;
        }
    }

    for (size_t local : local_joints) {
        JointSummary js;
        js.joint = joint_base + static_cast<int>(local);
        js.device = cfg.name;
        js.can_id = cfg.can_id_list[local];
        js.type = cfg.motor_type[local];
        const double q_hold = d.hold_q[local];
        std::string abort_reason;

        // Hold, and measure the noise floor of the tested motor.
        std::vector<StepSample> hold;
        if (!runPhase(d, local, q_hold, kHoldSeconds, q_hold, o, &hold, js.lost, abort_reason)) {
            js.status = "aborted: " + abort_reason;
            summary.push_back(js);
            std::cerr << "[step] joint " << js.joint << " " << js.status << '\n';
            return false;
        }
        if (hold.size() < 10) {
            js.status = "aborted: almost no feedback while holding";
            summary.push_back(js);
            std::cerr << "[step] joint " << js.joint << " " << js.status << '\n';
            return false;
        }
        double q_mean, q_std, tau_mean, tau_std;
        tailMeanStd(hold, hold.size(), [](const StepSample& s) { return s.q; }, q_mean, q_std);
        tailMeanStd(hold, hold.size(), [](const StepSample& s) { return s.tau; }, tau_mean, tau_std);

        // Step toward the side with more room before the joint limit.
        const double a = cfg.pos_limit[local].lower * cfg.direction[local] + cfg.motor_offset[local];
        const double b = cfg.pos_limit[local].upper * cfg.direction[local] + cfg.motor_offset[local];
        // The encoder range is +-Q_MAX and wraps beyond it (matters for wheels).
        const double q_max = d.motors[local]->get_limit_param().Q_MAX;
        const double room_up = std::min(std::max(a, b), static_cast<double>(q_max)) - q_hold;
        const double room_down = q_hold - std::max(std::min(a, b), -static_cast<double>(q_max));
        const double sign = room_up >= room_down ? 1.0 : -1.0;
        if (std::max(room_up, room_down) < kRoomFactor * o.step) {
            js.status = "skipped: less than " + fmt(kRoomFactor * o.step, "%.2f") +
                        " rad to the joint limits or encoder range";
            std::cout << "[step] joint " << js.joint << " " << js.status << '\n';
            summary.push_back(js);
            continue;
        }

        const double lsb = 2.0 * q_max / 65535.0;
        const double tau_threshold = std::max(4 * tau_std, 0.1 * o.kp * o.step);
        const double q_threshold = std::max({4 * q_std, 0.02 * o.step, 2 * lsb});
        std::printf("[step] joint %d CAN_ID=0x%x %s step=%+.3f rad (motor) kp=%.1f kd=%.2f period=%.1fms\n"
                    "       noise q_std=%.2f mrad tau_std=%.3f Nm -> thresholds q=%.2f mrad tau=%.3f Nm\n",
                    js.joint, js.can_id, motorTypeName(js.type), sign * o.step, o.kp, o.kd, o.period_ms,
                    q_std * 1000, tau_std, q_threshold * 1000, tau_threshold);
        std::printf("%-5s %-4s %7s %7s %7s %7s %7s %7s %8s %4s\n", "trial", "dir", "reply", "torque", "move",
                    "t50", "t90", "over%", "err_mrad", "lost");

        std::vector<StepSample> previous = hold;
        double last_cmd = q_hold;
        bool aborted = false;
        for (int k = 0; k < o.trials; ++k) {
            const double target = k % 2 == 0 ? q_hold + sign * o.step : q_hold;
            double q_start, q_unused, tau_start, tau_unused;
            tailMeanStd(previous, kBaselineFrames, [](const StepSample& s) { return s.q; }, q_start, q_unused);
            tailMeanStd(previous, kBaselineFrames, [](const StepSample& s) { return s.tau; }, tau_start,
                        tau_unused);
            std::vector<StepSample> samples;
            const size_t lost_before = js.lost;
            const bool ok = runPhase(d, local, target, kTrialSeconds, q_hold, o, &samples, js.lost, abort_reason);
            last_cmd = target;
            if (csv) {
                for (const auto& s : samples)
                    *csv << js.joint << ',' << cfg.can_id_list[local] << ',' << k << ',' << s.t_ms << ','
                         << s.q_cmd << ',' << s.q << ',' << s.dq << ',' << s.tau << '\n';
            }
            if (!ok) {
                aborted = true;
                break;
            }
            const StepResult r =
                analyzeStep(samples, q_start, tau_start, target, o.step, tau_threshold, q_threshold);
            ++js.trials_run;
            auto add = [](Stats& s, double v) { if (!std::isnan(v)) s.samples.push_back(v); };
            add(js.reply, r.reply_ms);
            add(js.torque, r.torque_ms);
            add(js.move, r.move_ms);
            add(js.t50, r.t50_ms);
            add(js.t90, r.t90_ms);
            add(js.overshoot, r.overshoot_pct);
            std::printf("%-5d %-4s %s %s %s %s %s %s %s %4zu\n", k, (target > q_start) ? "+" : "-",
                        fmt(r.reply_ms).c_str(), fmt(r.torque_ms).c_str(), fmt(r.move_ms).c_str(),
                        fmt(r.t50_ms).c_str(), fmt(r.t90_ms).c_str(), fmt(r.overshoot_pct, "%7.1f").c_str(),
                        fmt(r.final_err * 1000, "%8.2f").c_str(), js.lost - lost_before);
            previous = std::move(samples);
        }
        if (aborted) {
            js.status = "aborted: " + abort_reason;
            summary.push_back(js);
            std::cerr << "[step] joint " << js.joint << " " << js.status << "; disabling the motors\n";
            return false;
        }
        // Odd trial count: return to the hold position before the next joint.
        if (last_cmd != q_hold &&
            !runPhase(d, local, q_hold, kTrialSeconds, q_hold, o, nullptr, js.lost, abort_reason)) {
            js.status = "aborted: " + abort_reason;
            summary.push_back(js);
            return false;
        }
        const char* labels[] = {"min", "median", "max"};
        const Stats* columns[] = {&js.reply, &js.torque, &js.move, &js.t50, &js.t90, &js.overshoot};
        for (int row = 0; row < 3; ++row) {
            std::printf("%-10s", labels[row]);
            for (size_t c = 0; c < 6; ++c) {
                const Stats& s = *columns[c];
                const double v = row == 0 ? s.min() : row == 1 ? s.percentile(0.5) : s.max();
                std::printf(" %s", fmt(v, c == 5 ? "%7.1f" : "%7.2f").c_str());
            }
            std::printf("\n");
        }
        if (js.t90.samples.size() < static_cast<size_t>(js.trials_run))
            std::printf("reached 90%% in %zu of %d trials (low kp, friction or gravity load)\n",
                        js.t90.samples.size(), js.trials_run);
        summary.push_back(js);
    }
    if (d.other_lost)
        std::cout << "[step] lost replies from the holding motors on this device: " << d.other_lost << '\n';
    return true;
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
    std::vector<MotorConfig> devices;
    try {
        if (!LoadMotorConfigs(o.config, devices)) return 2;
    } catch (const std::exception& e) {
        std::cerr << "Config error in " << o.config << ": " << e.what() << '\n';
        return 2;
    }

    // Joints to test, grouped by device (indices are global within the file).
    int total = 0;
    std::vector<std::vector<size_t>> selected(devices.size());
    for (size_t d = 0; d < devices.size(); ++d) {
        for (size_t i = 0; i < devices[d].can_id_list.size(); ++i, ++total)
            if (o.joint < 0 || o.joint == total) selected[d].push_back(i);
    }
    if (o.joint >= total) {
        std::cerr << "--joint " << o.joint << " is out of range; " << o.config << " has joints 0-" << total - 1
                  << '\n';
        return 2;
    }

    std::ofstream csv_file;
    if (!o.csv.empty()) {
        csv_file.open(o.csv);
        if (!csv_file) {
            std::cerr << "Cannot write " << o.csv << '\n';
            return 2;
        }
        csv_file << "joint,can_id,trial,t_ms,q_cmd,q,dq,tau\n";
    }

    std::signal(SIGINT, [](int) { running = false; });
    std::printf("WARNING: the tested joint will move %.3f rad back and forth (kp=%.1f kd=%.2f).\n"
                "Hang the robot up and keep clear. Starting in %d s, Ctrl+C to cancel.\n",
                o.step, o.kp, o.kd, kCountdownSeconds);
    for (int i = 0; i < kCountdownSeconds * 10 && running; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (!running) {
        std::printf("cancelled, no motor was enabled\n");
        return 1;
    }

    std::vector<JointSummary> summary;
    bool completed = true;
    int joint_base = 0;
    for (size_t d = 0; d < devices.size() && completed; ++d) {
        if (!selected[d].empty())
            completed = runDevice(devices[d], joint_base, selected[d], o, o.csv.empty() ? nullptr : &csv_file,
                                  summary);
        joint_base += static_cast<int>(devices[d].can_id_list.size());
    }

    std::printf("\nsummary (median ms from the step command; over in %%)\n");
    std::printf("%-5s %-6s %-8s %7s %7s %7s %7s %7s %7s %5s  %s\n", "joint", "can_id", "type", "reply",
                "torque", "move", "t50", "t90", "over%", "lost", "status");
    bool healthy = completed;
    for (const auto& js : summary) {
        healthy = healthy && js.lost == 0 && js.status.rfind("aborted", 0) != 0;
        std::printf("%-5d 0x%-4x %-8s %s %s %s %s %s %s %5zu  %s\n", js.joint, js.can_id,
                    motorTypeName(js.type), fmt(js.reply.percentile(0.5)).c_str(),
                    fmt(js.torque.percentile(0.5)).c_str(), fmt(js.move.percentile(0.5)).c_str(),
                    fmt(js.t50.percentile(0.5)).c_str(), fmt(js.t90.percentile(0.5)).c_str(),
                    fmt(js.overshoot.percentile(0.5), "%7.1f").c_str(), js.lost, js.status.c_str());
    }
    if (!o.csv.empty()) std::printf("raw frames written to %s\n", o.csv.c_str());
    return healthy ? 0 : 1;
}
