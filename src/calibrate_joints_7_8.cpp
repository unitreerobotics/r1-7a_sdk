#include "arm_motor_bus.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr int kTargetJoints[] = {7, 8};
constexpr float kKpJ78 = 100.f;
constexpr float kKpOther = 60.f;
constexpr float kKd = 5.f;
constexpr float kLeadJ78 = 0.6f;  // max command lead for joints 7-8 (rad)
constexpr float kStallSpeed = 0.015f;
constexpr float kMinimumSpan = 0.1f;
constexpr int kStallMs = 2000;  // torque applied for 2s with no motion => mechanical stop reached
constexpr int kStallArmMs = 500;  // ignore the breakaway transient before arming the stall detector
constexpr int kLegTimeoutMs = 120000;
constexpr int kRateHz = 50;
constexpr int kProbeTimeoutMs = 3000;
constexpr int kFocEnableTimeoutMs = 1000;
constexpr int kStopMs = 500;

volatile std::sig_atomic_t g_running = 1;

void onSignal(int) { g_running = 0; }

struct Options {
    std::string port = "/dev/ttyUSB0";
    int baud = kArmDefaultBaudrate;
    std::string calib_path;
    std::array<float, 2> search_dir = {1.f, 1.f};  // direction toward each joint's maximum
    float travel = 20.f;               // rad of motor angle searched per direction
};

void usage(const char* name) {
    std::cout << "Usage: " << name << " --right|--left [--port PATH] [--baud N]"
              << " [--dir7 +/-1] [--dir8 +/-1] [--travel F]\n"
              << "Sequence:\n"
              << "  1. j7 and j8 drive to their maximum stop simultaneously (repeated twice)\n"
              << "  2. j7 to its minimum stop, back to its maximum stop to confirm it\n"
              << "  3. same for j8\n"
              << "A stop is confirmed once the joint is driven against torque for "
              << kStallMs / 1000 << "s without moving.\n"
              << "--dir7/--dir8 select the direction toward each joint's maximum.\n"
              << "--travel F is how far (rad) to search in one direction before\n"
              << "           giving up (default " << Options{}.travel
              << "; raise it if the joint still turns freely).\n"
              << "Results are sorted low->high and mapped to [0, span]; the offsets\n"
              << "are written back to the calibration file.\n"
              << "All joints stay in FOC hold during the sweep (kp j7/j8="
              << kKpJ78 << ", j0-j6=" << kKpOther << ").\n";
}

bool parseArgs(int argc, char** argv, Options& opt) {
    bool hand_selected = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        if (arg == "--help" || arg == "-h") {
            usage(argv[0]);
            return false;
        } else if (arg == "--right" || arg == "-r" || arg == "--left" || arg == "-l") {
            if (hand_selected) return false;
            hand_selected = true;
            opt.calib_path = (arg == "--right" || arg == "-r")
                ? kRightJointCalibPath : kLeftJointCalibPath;
        } else if ((arg == "--port" || arg == "--baud" || arg == "--dir7" || arg == "--dir8" ||
                    arg == "--travel") && i + 1 < argc) {
            const std::string value(argv[++i]);
            if (arg == "--port") opt.port = value;
            else if (arg == "--baud") opt.baud = std::stoi(value);
            else if (arg == "--travel") {
                const float travel = std::stof(value);
                if (!(travel > 0.f)) return false;
                opt.travel = travel;
            } else {
                const float dir = std::stof(value);
                if (std::fabs(dir) < 1e-6f) return false;
                opt.search_dir[arg == "--dir7" ? 0 : 1] = dir < 0.f ? -1.f : 1.f;
            }
        } else {
            usage(argv[0]);
            return false;
        }
    }
    if (!hand_selected) usage(argv[0]);
    return hand_selected;
}

bool isTargetJoint(int joint) {
    return joint == kTargetJoints[0] || joint == kTargetJoints[1];
}

void sendFoc(ArmMotorBus& bus, const std::array<float, kArmJointCount>& q) {
    std::array<ArmJointCmd, kArmJointCount> cmds{};
    for (int i = 0; i < kArmJointCount; ++i) {
        cmds[i].mode = 1;
        cmds[i].timed_out = false;
        cmds[i].q = q[i];
        cmds[i].dq = 0.f;
        cmds[i].tau = 0.f;
        cmds[i].kp = isTargetJoint(i) ? kKpJ78 : kKpOther;
        cmds[i].kd = kKd;
    }
    bus.step(cmds);
}

void sendStop(ArmMotorBus& bus) {
    std::array<ArmJointCmd, kArmJointCount> cmds{};
    for (int i = 0; i < kArmJointCount; ++i) {
        cmds[i].mode = 0;
        cmds[i].timed_out = false;
    }
    bus.step(cmds);
}

/** FOC hold: target joints keep their commanded q, all others hold hold_q. */
void sendHoldWithTarget(ArmMotorBus& bus, const std::array<float, kArmJointCount>& hold_q,
                        int joint, float q, bool foc) {
    std::array<ArmJointCmd, kArmJointCount> cmds{};
    for (int i = 0; i < kArmJointCount; ++i) {
        cmds[i].timed_out = false;
        if (i == joint) {
            cmds[i].mode = foc ? 1 : 0;
            cmds[i].q = q;
            cmds[i].kp = foc ? kKpJ78 : 0.f;
            cmds[i].kd = foc ? kKd : 0.f;
        } else {
            cmds[i].mode = 1;
            cmds[i].q = hold_q[i];
            cmds[i].kp = isTargetJoint(i) ? kKpJ78 : kKpOther;
            cmds[i].kd = kKd;
        }
    }
    bus.step(cmds);
}

/** FOC hold: all joints hold hold_q except joints 7 and 8, which move to q[0]/q[1]
 *  (or are released when foc is false). */
void sendHoldWithTargets(ArmMotorBus& bus, const std::array<float, kArmJointCount>& hold_q,
                         const std::array<float, 2>& q, const std::array<bool, 2>& foc) {
    std::array<ArmJointCmd, kArmJointCount> cmds{};
    for (int i = 0; i < kArmJointCount; ++i) {
        cmds[i].timed_out = false;
        cmds[i].mode = 1;
        cmds[i].q = hold_q[i];
        cmds[i].kp = isTargetJoint(i) ? kKpJ78 : kKpOther;
        cmds[i].kd = kKd;
    }
    for (int k = 0; k < 2; ++k) {
        const int joint = kTargetJoints[k];
        cmds[joint].mode = foc[k] ? 1 : 0;
        cmds[joint].q = q[k];
        cmds[joint].kp = foc[k] ? kKpJ78 : 0.f;
        cmds[joint].kd = foc[k] ? kKd : 0.f;
    }
    bus.step(cmds);
}

/** Motors only reply after a control packet; probe with zero-torque FOC. */
bool waitForFeedback(ArmMotorBus& bus) {
    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::microseconds(1000000 / kRateHz);
    const auto deadline = clock::now() + std::chrono::milliseconds(kProbeTimeoutMs);
    auto next = clock::now();

    std::cout << "Probing feedback (zero-torque FOC, timeout "
              << kProbeTimeoutMs << " ms)...\n";
    std::array<ArmJointCmd, kArmJointCount> cmds{};
    for (auto& cmd : cmds) {
        cmd.mode = 1;
        cmd.timed_out = false;
    }
    while (g_running && clock::now() < deadline) {
        bus.step(cmds);
        if (bus.allFeedbackReady()) {
            std::cout << "Feedback ready for all " << kArmJointCount << " joints.\n";
            return true;
        }
        next += period;
        std::this_thread::sleep_until(next);
    }
    const auto ready = bus.feedbackReady();
    std::cerr << "Feedback incomplete:";
    for (int i = 0; i < kArmJointCount; ++i) {
        if (!ready[i]) std::cerr << " j" << i;
    }
    std::cerr << "\n";
    return false;
}

/** FOC enable at the held pose until every joint reports mode==1. */
bool enableFoc(ArmMotorBus& bus, const std::array<float, kArmJointCount>& hold_q) {
    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::microseconds(1000000 / kRateHz);
    const auto deadline = clock::now() + std::chrono::milliseconds(kFocEnableTimeoutMs);
    auto next = clock::now();

    std::cout << "Enabling FOC hold at current pose (timeout "
              << kFocEnableTimeoutMs << " ms)\n";
    while (g_running && clock::now() < deadline) {
        sendFoc(bus, hold_q);
        const auto st = bus.motorStates();
        bool all_foc = true;
        for (int i = 0; i < kArmJointCount; ++i) {
            if (st[i].mode != 1) {
                all_foc = false;
                break;
            }
        }
        if (all_foc) {
            std::cout << "All joints in FOC.\n";
            return true;
        }
        next += period;
        std::this_thread::sleep_until(next);
    }

    const auto st = bus.motorStates();
    for (int i = 0; i < kArmJointCount; ++i) {
        if (st[i].mode != 1) {
            std::cerr << "Abort: joint " << i << " not in FOC (mode="
                      << static_cast<int>(st[i].mode)
                      << " to=" << static_cast<int>(st[i].timeout)
                      << " err=0x" << std::hex << st[i].error_code << std::dec
                      << "). Try --clear / --reset or power-cycle.\n";
            break;
        }
    }
    return false;
}

/**
 * Drives `joint` away from `start` along `direction` until it stalls against a
 * mechanical stop (speed below kStallSpeed for kStallMs, after an initial
 * kStallArmMs settling delay so the very first ticks can't falsely trigger)
 * or kLegTimeoutMs elapses. Motion profile matches test_arm_lowlevel's creep:
 * each tick commands cur + clamp(far_target - cur, ±kLeadJ78), so the PD error
 * (and thus torque) is kp*lead from the first tick instead of ramping up
 * slowly. Works even if `joint` is already sitting at the stop (no net travel
 * required to confirm a stall). Other joints stay in FOC hold. Reports the
 * furthest position reached.
 */
bool findStop(ArmMotorBus& bus, const std::array<float, kArmJointCount>& hold_q,
              int joint, float direction, float travel, float& stop_q) {
    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::microseconds(1000000 / kRateHz);
    const auto started = clock::now();
    auto still_since = clock::time_point{};
    auto next = started;
    const float start = bus.motorStates()[joint].q;
    const float far_target = start + direction * travel;
    bool stalled = false;
    bool ran_out_of_travel = false;
    float furthest_position = start;

    while (g_running && clock::now() - started < std::chrono::milliseconds(kLegTimeoutMs)) {
        const auto state = bus.motorStates()[joint];
        const float command =
            state.q + std::clamp(far_target - state.q, -kLeadJ78, kLeadJ78);

        sendHoldWithTarget(bus, hold_q, joint, command, /*foc=*/true);

        const float directional_position = direction * state.q;
        if (directional_position > direction * furthest_position) {
            furthest_position = state.q;
        }
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            clock::now() - started).count();
        const bool stopCandidate =
            elapsed_ms > kStallArmMs &&
            std::fabs(command - state.q) > 0.08f &&
            std::fabs(state.dq) < kStallSpeed;
        if (stopCandidate) {
            if (still_since == clock::time_point{}) still_since = clock::now();
            if (clock::now() - still_since >= std::chrono::milliseconds(kStallMs)) {
                stop_q = furthest_position;
                stalled = true;
                break;
            }
        } else {
            still_since = clock::time_point{};
        }
        if (direction * (state.q - start) >= travel) {
            ran_out_of_travel = true;
            break;
        }
        next += period;
        std::this_thread::sleep_until(next);
    }

    // Release this joint; the rest keep holding.
    sendHoldWithTarget(bus, hold_q, joint, furthest_position, /*foc=*/false);
    if (!stalled) {
        if (ran_out_of_travel) {
            std::cerr << "joint " << joint << " turned the full --travel=" << travel
                      << " rad budget without slowing down near q=" << furthest_position
                      << " (no stall detected; raise --travel if it is still spinning freely)\n";
        } else if (g_running) {
            std::cerr << "joint " << joint << " scan timed out after "
                      << kLegTimeoutMs / 1000 << "s at q=" << furthest_position
                      << " without a confirmed mechanical stop\n";
        }
    }
    return stalled && g_running;
}

/**
 * Drives joints 7 and 8 simultaneously toward their maximum stops, using the
 * same motion profile and stall rule as findStop but with both joints moving in
 * the same control frame. Each joint is tracked independently: a joint that
 * stalls is pinned at its furthest position while the other keeps going.
 * Other joints stay in FOC hold. Returns true only if both joints confirmed.
 */
bool findStopsTogether(ArmMotorBus& bus, const std::array<float, kArmJointCount>& hold_q,
                       const std::array<float, 2>& dirs, float travel,
                       std::array<float, 2>& stop_q) {
    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::microseconds(1000000 / kRateHz);
    const auto started = clock::now();
    auto next = started;

    std::array<float, 2> start{};
    std::array<float, 2> far_target{};
    std::array<float, 2> furthest{};
    std::array<bool, 2> stalled{};
    std::array<bool, 2> ran_out{};
    std::array<clock::time_point, 2> still_since{};
    {
        const auto st = bus.motorStates();
        for (int k = 0; k < 2; ++k) {
            start[k] = st[kTargetJoints[k]].q;
            far_target[k] = start[k] + dirs[k] * travel;
            furthest[k] = start[k];
        }
    }

    while (g_running && clock::now() - started < std::chrono::milliseconds(kLegTimeoutMs)) {
        const auto st = bus.motorStates();
        const auto now = clock::now();
        const auto elapsed_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - started).count();

        std::array<float, 2> cmd_q{};
        std::array<bool, 2> foc{};
        bool all_done = true;
        for (int k = 0; k < 2; ++k) {
            const int joint = kTargetJoints[k];
            if (stalled[k] || ran_out[k]) {
                cmd_q[k] = furthest[k];
                foc[k] = true;
            } else {
                const float cur = st[joint].q;
                cmd_q[k] = cur + std::clamp(far_target[k] - cur, -kLeadJ78, kLeadJ78);
                foc[k] = true;
                if (dirs[k] * (cur - furthest[k]) > 0.f) furthest[k] = cur;

                const bool stop_candidate =
                    elapsed_ms > kStallArmMs &&
                    std::fabs(cmd_q[k] - cur) > 0.08f &&
                    std::fabs(st[joint].dq) < kStallSpeed;
                if (stop_candidate) {
                    if (still_since[k] == clock::time_point{}) still_since[k] = now;
                    if (now - still_since[k] >= std::chrono::milliseconds(kStallMs)) {
                        stalled[k] = true;
                        cmd_q[k] = furthest[k];
                    }
                } else {
                    still_since[k] = clock::time_point{};
                }
                if (!stalled[k] && dirs[k] * (cur - start[k]) >= travel) {
                    ran_out[k] = true;
                    cmd_q[k] = furthest[k];
                }
            }
            all_done = all_done && (stalled[k] || ran_out[k]);
        }

        sendHoldWithTargets(bus, hold_q, cmd_q, foc);
        if (all_done) break;

        next += period;
        std::this_thread::sleep_until(next);
    }

    // Release both joints; the rest keep holding.
    sendHoldWithTargets(bus, hold_q, furthest, {false, false});

    bool ok = true;
    for (int k = 0; k < 2; ++k) {
        stop_q[k] = furthest[k];
        const int joint = kTargetJoints[k];
        if (stalled[k]) {
            std::cout << "joint " << joint << " maximum=" << furthest[k] << "\n";
        } else if (ran_out[k]) {
            std::cerr << "joint " << joint << " turned the full --travel=" << travel
                      << " rad budget without slowing down near q=" << furthest[k]
                      << " (no stall detected; raise --travel if it is still spinning freely)\n";
            ok = false;
        } else if (g_running) {
            std::cerr << "joint " << joint << " scan timed out after "
                      << kLegTimeoutMs / 1000 << "s at q=" << furthest[k]
                      << " without a confirmed mechanical stop\n";
            ok = false;
        }
    }
    return ok && g_running;
}

/**
 * Rewrites the offset of joints 7/8 in the calibration file so the measured
 * span maps to URDF [0, span], keeping each joint's existing dir/scale.
 * stop_a/stop_b are the two raw motor stops found for each joint, in whichever
 * order they were discovered (order does not matter here).
 */
bool writeOffsets(const std::string& path, const std::array<float, 2>& stop_a,
                  const std::array<float, 2>& stop_b) {
    std::ifstream input(path);
    if (!input) return false;
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(input, line)) lines.push_back(line);
    input.close();

    std::array<float, 2> offsets{};
    std::array<float, 2> spans{};
    for (int k = 0; k < 2; ++k) {
        bool found = false;
        for (auto& row : lines) {
            std::istringstream parse(row);
            int joint;
            float dir, scale, old_offset;
            if (!(parse >> joint >> dir >> scale >> old_offset) || joint != kTargetJoints[k]) continue;

            const float low = std::min(stop_a[k], stop_b[k]);
            const float high = std::max(stop_a[k], stop_b[k]);
            // Pick whichever raw stop must map to URDF 0 so the mapped range
            // is [0, scale*(high-low)] regardless of dir's sign.
            const float zero_raw = (dir >= 0.f) ? low : high;
            const float offset = -dir * scale * zero_raw;
            offsets[k] = offset;
            spans[k] = scale * (high - low);

            std::ostringstream updated;
            updated << std::fixed << std::setprecision(8) << joint << ' ' << dir << ' '
                    << scale << ' ' << offset;
            row = updated.str();
            found = true;
            break;
        }
        if (!found) return false;
    }

    const std::string temp_path = path + ".tmp";
    {
        std::ofstream output(temp_path, std::ios::trunc);
        if (!output) return false;
        for (const auto& row : lines) output << row << '\n';
        if (!output) return false;
    }
    if (std::rename(temp_path.c_str(), path.c_str()) != 0) return false;

    std::cout << std::fixed << std::setprecision(6);
    for (int k = 0; k < 2; ++k)
        std::cout << "joint " << kTargetJoints[k] << " raw stops=[" << stop_a[k] << ", "
                  << stop_b[k] << "] mapped range=[0, " << spans[k] << "]"
                  << " offset=" << offsets[k] << "\n";
    std::cout << "Saved offsets to " << path << '\n';
    return true;
}

} // namespace

int main(int argc, char** argv) {
    Options opt;
    if (!parseArgs(argc, argv, opt)) return 2;
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    ArmMotorBus bus;
    if (!bus.open(opt.port, opt.baud, opt.calib_path)) return 1;
    if (!waitForFeedback(bus)) {
        std::cerr << "Timed out waiting for motor feedback.\n";
        sendStop(bus);
        bus.stop();
        bus.close();
        return 1;
    }

    // Scan in raw motor frame: identity calibration only for 7/8.
    for (const int joint : kTargetJoints) {
        bus.setJointCalibration(joint, 1.f, 1.f, 0.f);
    }

    // Hold every other joint where it is while 7/8 sweep.
    std::array<float, kArmJointCount> hold_q{};
    {
        const auto st = bus.states();
        for (int i = 0; i < kArmJointCount; ++i) hold_q[i] = st[i].q;
    }
    std::cout << std::fixed << std::setprecision(3) << "Start pose:";
    for (int i = 0; i < kArmJointCount; ++i) std::cout << " j" << i << "=" << hold_q[i];
    std::cout << "\n";

    if (!enableFoc(bus, hold_q)) {
        sendStop(bus);
        bus.stop();
        bus.close();
        return 1;
    }
    // Let the last FOC replies finish before the sweep starts.
    std::this_thread::sleep_for(std::chrono::milliseconds(2));

    std::array<float, 2> max_stop{}, min_stop{};

    // Phase 1: j7 and j8 drive to their maximum stop simultaneously, repeated
    // twice to settle.
    for (int pass = 0; pass < 2 && g_running; ++pass) {
        std::cout << "driving j7+j8 to maximum stop together (dir7=" << opt.search_dir[0]
                  << " dir8=" << opt.search_dir[1] << ", pass " << (pass + 1) << "/2)\n";
        if (!findStopsTogether(bus, hold_q, opt.search_dir, opt.travel, max_stop)) {
            std::cerr << "Failed to detect maximum stop for j7/j8.\n";
            sendStop(bus);
            bus.stop();
            bus.close();
            return 1;
        }
        for (int k = 0; k < 2; ++k) hold_q[kTargetJoints[k]] = max_stop[k];
    }
    if (!g_running) {
        sendStop(bus);
        bus.stop();
        bus.close();
        return 130;
    }

    // Phase 2: calibrate starting from j7 - drive to the minimum stop, then back
    // to the maximum stop to confirm it (the confirmed value replaces phase 1's);
    // then the same for j8.
    for (int k = 0; k < 2 && g_running; ++k) {
        const int joint = kTargetJoints[k];
        std::cout << "joint " << joint << " calibrating: seeking minimum stop (dir="
                  << -opt.search_dir[k] << ")\n";
        if (!findStop(bus, hold_q, joint, -opt.search_dir[k], opt.travel, min_stop[k])) {
            std::cerr << "Failed to detect minimum stop for joint " << joint << ".\n";
            sendStop(bus);
            bus.stop();
            bus.close();
            return 1;
        }
        hold_q[joint] = min_stop[k];

        std::cout << "joint " << joint << " confirming maximum stop (dir="
                  << opt.search_dir[k] << ")\n";
        if (!findStop(bus, hold_q, joint, opt.search_dir[k], opt.travel, max_stop[k])) {
            std::cerr << "Failed to confirm maximum stop for joint " << joint << ".\n";
            sendStop(bus);
            bus.stop();
            bus.close();
            return 1;
        }
        hold_q[joint] = max_stop[k];
        std::cout << "joint " << joint << " maximum (confirmed)=" << max_stop[k] << "\n";
    }
    if (!g_running) {
        sendStop(bus);
        bus.stop();
        bus.close();
        return 130;
    }
    for (int k = 0; k < 2; ++k) {
        if (std::fabs(max_stop[k] - min_stop[k]) < kMinimumSpan) {
            std::cerr << "Measured span for joint " << kTargetJoints[k]
                      << " is too small (" << std::fabs(max_stop[k] - min_stop[k])
                      << " rad); calibration file was not changed.\n";
            sendStop(bus);
            bus.stop();
            bus.close();
            return 1;
        }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    for (int n = 0; n < kStopMs / 20; ++n) {
        sendStop(bus);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    bus.stop();
    bus.close();

    if (!writeOffsets(opt.calib_path, max_stop, min_stop)) {
        std::cerr << "Failed to update calibration file " << opt.calib_path << '\n';
        return 1;
    }
    return 0;
}
