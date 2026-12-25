// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef FOLLOW_HPP
#define FOLLOW_HPP

#include <chrono>

namespace go2::follow {

// Direct person following on the flat walking policy.
constexpr double kForward = 1.2;
constexpr double kTurnRate = 2.0;
constexpr auto kVisionTimeout = std::chrono::milliseconds(250);
// The agent renews at 20 Hz. A short stall only lets the velocity expire (kVisionTimeout).
// Losing the agent for this long ends the session, which also closes the camera.
constexpr auto kAgentLease = std::chrono::milliseconds(1000);
constexpr auto kCommandPeriod = std::chrono::milliseconds(40);

}  // namespace go2::follow

// Control uses only the limits above. Keep vision and EIS dependencies local to their targets.
#if defined(GO2_FOLLOW_VISION) || defined(GO2_FOLLOW_DETOUR)
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace go2::follow {

// One exposure in base_link. No points are carried into a different robot pose.
struct FrontDepth {
    struct Point { double x, y; };
    struct Cell { int hits{}; float low{}, high{}; };
    std::array<Cell, 48 * 64> cells{};
    std::array<int, 3> rays{};
    // Depth support across the front of each candidate exit, in 10 cm strips.
    std::array<std::array<int, 12>, 2> exits{};
    std::vector<Point> obstacles;

    void observe(double slope, double down, double x, double y, double z) {
        if (std::abs(slope) < 0.60 && down > -0.06 && down < 0.35)
            ++rays[slope < -0.16 ? 0 : slope > 0.16 ? 2 : 1];
        if (x >= 1.15 && down > -0.06 && down < 0.30) {
            const double at_exit = y + (1.05 - x) * slope;
            if (std::abs(at_exit) < 1.2)
                ++exits[at_exit > 0][static_cast<int>(std::abs(at_exit) * 10)];
        }
        if (!(x > 0.35 && x < 3.0 && std::abs(y) < 2.0 && z > -0.20 && z < 0.24)) return;

        // Require vertical support in a 6.25 cm cell to reject speckles and flat floor returns.
        const int i = static_cast<int>(x * 16), j = 32 + static_cast<int>(std::floor(y * 16));
        auto& cell = cells[i * 64 + j];
        if (cell.hits < 0) return;
        const auto h = static_cast<float>(z);
        if (cell.hits++ == 0) cell.low = cell.high = h;
        cell.low = std::min(cell.low, h);
        cell.high = std::max(cell.high, h);
        if (cell.hits >= 3 && cell.high - cell.low >= 0.04F) {
            obstacles.push_back({(i + 0.5) / 16, (j + 0.5) / 16 - 2});
            cell.hits = -1;
        }
    }
};

struct Motion { double forward{}, lateral{}, turn{}; };

constexpr double kBrakingDeceleration = 1.8;
constexpr double kDepthTimeoutSeconds = std::chrono::duration<double>(kVisionTimeout).count();
constexpr double kCommandPeriodSeconds = 0.04;

struct Detour {
    Motion last{};
    int side{}, clear_frames{}, blocked_frames{};
    bool blending{};
    const char* state = "clear";

    // Direct follow uses two 30 cm discs. The outer band guides close-range maneuvers.
    static constexpr double kRadius = 0.30;
    static constexpr double kNear = 0.42;
    double escape_angle{};
    FrontDepth::Point nearest{};
    double hit_distance = -1.0;
    double left_shift{}, right_shift{}, shifted{}, corner_remaining{};
    int corner_side{};
    bool stepping{};

    // Use the same pair of discs for translation and for the actual swept angle
    // of a pivot. Depth only covers the camera's forward field of view.
    static bool occupied(const FrontDepth& view, double x, double y, double yaw, double offset) {
        const double c = std::cos(yaw), s = std::sin(yaw);
        for (const auto& p : view.obstacles) {
            const double dx = p.x - x, dy = p.y - y;
            if (std::abs(dx) > offset + kRadius || std::abs(dy) > offset + kRadius) continue;
            const double along = std::abs(c * dx + s * dy) - offset;
            const double across = c * dy - s * dx;
            if (along * along + across * across <= kRadius * kRadius) return true;
        }
        return false;
    }

    // A turn in place must never inherit the forward prediction speed. Check
    // 400 ms of rotation, including any close-range lateral servo command.
    static bool turn_clear(const FrontDepth& view, double lateral, double turn, double offset,
        double forward = 0.0) {
        double x = 0.0, y = 0.0;
        for (int i = 0; i <= 10; ++i) {
            const double yaw = turn * 0.04 * i;
            if (occupied(view, x, y, yaw, offset)) return false;
            x += (std::cos(yaw) * forward - std::sin(yaw) * lateral) * 0.04;
            y += (std::sin(yaw) * forward + std::cos(yaw) * lateral) * 0.04;
        }
        return true;
    }

    // Compare forward candidates over the same travel, including the transition
    // from the last command. Stop curving once the target is roughly centered.
    double collision(const FrontDepth& view, Motion v, double travel, double offset) const {
        if (view.obstacles.empty()) return -1.0;
        if (v.forward <= 0.0 || travel <= 0.0)
            return turn_clear(view, v.lateral, v.turn, offset) ? -1.0 : 0.0;
        double x = 0, y = 0, yaw = 0, lateral = last.lateral, turn = last.turn;
        double progress = 0.0;
        for (int i = 0; ; ++i) {
            if (occupied(view, x, y, yaw, offset)) return progress;
            if (progress >= travel) break;
            // Resolve the initial turn at command rate even at very low forward speeds.
            double step = std::min(0.03, travel - progress);
            if (i < 10) step = std::min(step, v.forward * kCommandPeriodSeconds);
            const double dt = step / v.forward;
            progress += step;
            lateral += std::clamp(v.lateral - lateral, -0.9 * dt, 0.9 * dt);
            turn += std::clamp(v.turn - turn, -3.0 * dt, 3.0 * dt);
            const double c = std::cos(yaw), s = std::sin(yaw);
            x += step * c - lateral * s * dt;
            y += step * s + lateral * c * dt;
            yaw = std::clamp(yaw + turn * dt, -0.50, 0.50);
        }
        return -1.0;
    }

    // Try forward arcs before any lateral motion, even if the person is dead
    // ahead. Prefer the gentlest turn that clears the full lookahead. Use a
    // small amount of lateral help only if all pure arcs are obstructed.
    bool curve(const FrontDepth& view, Motion desired, double travel, double offset, Motion& out) {
        struct Arc { double speed, turn, lateral; };
        constexpr Arc arcs[] = {
            {0.95, 0.42, 0.0}, {0.85, 0.74, 0.0}, {0.65, 1.05, 0.0}, {0.48, 1.30, 0.0},
            {0.70, 0.85, 0.09}, {0.52, 1.10, 0.14}, {0.38, 1.20, 0.18}
        };
        const int first = side ? side : (desired.turn < 0.0 ? -1 : 1);
        for (const auto& arc : arcs) {
            for (int dir : {first, -first}) {
                if ((side && dir != side) || view.rays[1 + dir] < 8) continue;
                // Avoid turning further away from a target near the edge of the image.
                if (dir * desired.turn < (side ? -1.05 : -0.65)) continue;
                // Scale all axes together so the walk policy can execute the checked curvature.
                const double scale = std::min({1.0, desired.forward / arc.speed, kTurnRate / arc.turn});
                const Motion option{arc.speed * scale, dir * arc.lateral * scale, dir * arc.turn * scale};
                if (collision(view, option, travel, offset) >= 0.0) continue;
                out = option;
                state = dir > 0 ? "arc_left" : "arc_right";
                side = dir;
                blocked_frames = 0;
                return true;
            }
        }
        return false;
    }

    // Search an L-shaped route in the visible cloud. First check the entire
    // sideways sweep, then require depth support in the proposed forward lane.
    static double shift_to_exit(const FrontDepth& view, int dir, double offset, double travel) {
        if (view.rays[1 + dir] < 8) return -1.0;
        // Never slide toward a close corner just because the opposite
        // exit has no depth support.
        for (const auto& p : view.obstacles) {
            if (dir * p.y > 0.0 && std::hypot(p.x - offset, p.y) <= kNear) return 0.0;
        }
        const auto& support = view.exits[dir > 0];
        const double ahead = std::min(travel, 0.95);
        bool observed = false;
        for (int step = 1; step <= 26; ++step) {
            const double shift = 0.03 * step;
            const double y = dir * shift;
            if (occupied(view, 0.0, y, 0.0, offset)) return 0.0;
            if (step < 4) continue;
            const int strip = static_cast<int>(shift * 10);
            if (support[strip] < 8 || support[strip + 1] < 8) continue;
            observed = true;
            // All returns are in front of the body so the front disc is nearest.
            bool clear = true;
            for (const auto& p : view.obstacles) {
                const double dy = p.y - y;
                if (std::abs(dy) > kRadius) continue;
                const double dx = std::max(0.0, p.x - offset - ahead);
                if (dx * dx + dy * dy <= kRadius * kRadius) {
                    clear = false;
                    break;
                }
            }
            if (clear) return shift;
        }
        return observed ? 0.0 : -1.0;
    }

    bool sidestep(const FrontDepth& view, double offset, double travel, double turn, double dt) {
        left_shift = shift_to_exit(view, 1, offset, travel);
        right_shift = shift_to_exit(view, -1, offset, travel);
        if (left_shift <= 0.0 && right_shift <= 0.0) return false;
        int dir = side;
        if (!dir) {
            if (left_shift <= 0.0) dir = -1;
            else if (right_shift <= 0.0) dir = 1;
            else if (std::abs(left_shift - right_shift) < 0.05) dir = turn < 0 ? -1 : 1;
            else dir = left_shift < right_shift ? 1 : -1;
        }
        const double shift = dir > 0 ? left_shift : right_shift;
        if (shift <= 0.0) return false;
        // Only issue one tick. Recheck each new view and do not reverse mid-step.
        side = dir;
        stepping = true;
        blocked_frames = 0;
        if (last.lateral * dir < 0.0) {
            last = {};
            state = "brake";
            return true;
        }
        const double speed = std::min(0.26, dir * last.lateral + 1.05 * dt);
        // Command integral bounds a blind repeat if the view never changes.
        // It is not measured odometry.
        if (shifted + speed * dt > 0.80) {
            stepping = false;
            return false;
        }
        shifted += speed * dt;
        state = dir > 0 ? "step_left" : "step_right";
        last = {0.0, dir * speed, 0.0};
        return true;
    }

    // Front returns all lie ahead of the body. Only turn away if every
    // close point recedes and both discs clear the full rotation.
    bool turn_away(const FrontDepth& view, double offset, double dt) {
        const int dir = nearest.y > 0 ? -1 : 1;
        if ((side && side != dir) || view.rays[1 + dir] < 8 || dir * last.turn < 0.0 ||
            std::abs(nearest.y) < 0.03 || std::hypot(nearest.x - offset, nearest.y) > kNear)
            return false;
        constexpr double rate = 0.50;
        const double turn = std::min(rate, dir * last.turn + 3.0 * dt);
        if (escape_angle + turn * dt > 0.32 || !turn_clear(view, 0, dir * rate, offset)) return false;
        for (const auto& point : view.obstacles) {
            if (std::hypot(point.x - offset, point.y) <= kNear && dir * point.y >= 0.0)
                return false;
        }
        side = dir;
        blocked_frames = 0;
        escape_angle += turn * dt;
        state = dir > 0 ? "escape_left" : "escape_right";
        last = {0.0, 0.0, dir * turn};
        return true;
    }

    Motion pivot(const FrontDepth& view, double desired_turn, double dt, double offset) {
        const double target = std::clamp(desired_turn, -0.85, 0.85);
        const double start = last.turn * target > 0.0 ? std::clamp(last.turn, -0.85, 0.85) : 0.0;
        const double turn = start + std::clamp(target - start, -3.0 * dt, 3.0 * dt);
        if (target == 0.0 || view.rays[target > 0 ? 2 : 0] < 8 ||
            !turn_clear(view, 0.0, std::abs(turn) > std::abs(target) ? turn : target, offset))
            return last = {};
        state = "pivot";
        return last = {0.0, 0.0, turn};
    }

    // A corner can leave the forward image while still alongside the body.
    // Keep a short tangent estimate in command space, never a second depth map.
    void update_corner(const FrontDepth& view, double offset, double dt, bool new_frame) {
        const bool entering = side != corner_side;
        if (entering) {
            corner_side = side;
            corner_remaining = 0.0;
        }
        if (!side) return;
        // Count only forward progress along the tangent, not time spent stopped
        // or sidestepping. Leave margin for gait lag (no measured odometry).
        const double progress = std::max(0.0, last.forward) *
            std::clamp(1.0 - 0.3 * std::abs(last.turn), 0.0, 0.85);
        corner_remaining = std::max(0.0, corner_remaining - progress * dt);
        if (!new_frame && !entering) return;
        for (const auto& p : view.obstacles) {
            const double inside = -side * p.y;
            if (p.x > 0.88 || inside < 0.20 || inside > 0.54) continue;
            // Wider clearances permit an earlier, shallower return.
            const double margin = std::clamp(inside - kRadius, 0.0, 0.24);
            corner_remaining = std::max(corner_remaining, p.x + offset - 1.5 * margin);
        }
    }

    // Return along a checked arc, opening the turn up to the tangent when
    // needed. Never force a fixed half circle through unobserved space.
    bool round_corner(const FrontDepth& view, Motion desired, double travel, double offset,
        double gap, double dt, Motion& out) {
        const double speed = std::min(0.80, std::max(desired.forward,
            std::min({0.68, 0.9 * (gap - 0.20), last.forward + 1.45 * dt})));
        const double inward = std::max(0.0, -side * desired.turn);
        const double bend = std::clamp(1.0 - corner_remaining / 0.55, 0.0, 1.0);
        const double rate = std::min(inward, 1.15 * speed * bend);
        for (double scale : {1.0, 0.5, 0.0}) {
            if (scale > 0 && (rate < 0.02 || view.rays[1 - side] < 8)) continue;
            const Motion arc{speed, 0.0, -side * rate * scale};
            if (collision(view, arc, travel, offset) >= 0.0) continue;
            out = arc;
            state = scale > 0 ? "return_arc" : "pass";
            blocked_frames = 0;
            return true;
        }
        return false;
    }

    Motion apply(const FrontDepth& view, Motion desired, double gap, double offset, double dt,
        bool new_frame, bool matched) {
        desired.forward = std::clamp(desired.forward, -0.30, kForward);
        desired.lateral = std::clamp(desired.lateral, -0.26, 0.26);
        desired.turn = std::clamp(desired.turn, -kTurnRate, kTurnRate);
        // Check the visible sweep of a retreat turn. Rear space is unobserved.
        // Do not carry the previous detour or sideways step into reverse.
        if (desired.forward < 0.0) {
            *this = {};
            if (!matched || !(gap < 0.0)) return last;
            double turn = desired.turn;
            if (view.rays[turn > 0.0 ? 2 : 0] < 8 ||
                !turn_clear(view, 0.0, turn, offset, desired.forward)) turn = 0.0;
            state = turn == 0.0 ? "retreat" : "retreat_turn";
            return last = {desired.forward, 0.0, turn};
        }
        // A new range can shrink the gap before the velocity ramp catches up.
        // Cover the remaining depth lifetime, one command tick and braking.
        const double speed = std::max(last.forward, desired.forward);
        const double braking = speed * (kDepthTimeoutSeconds + std::max(dt, kCommandPeriodSeconds)) +
            speed * speed / (2 * kBrakingDeceleration);
        const double travel = std::max(braking, std::clamp(gap + (gap >= 0.35 ? 0.28 : 0.0), 0.0, 1.95));
        nearest = {};
        double closest = 1e9;
        for (const auto& p : view.obstacles) {
            const double dx = p.x - offset;
            const double d2 = dx * dx + p.y * p.y;
            if (d2 < closest) {
                closest = d2;
                nearest = p;
            }
        }
        const bool visible = view.rays[1] >= 8;
        hit_distance = visible ? collision(view, desired, travel, offset) : -1.0;
        const double hit = visible ? hit_distance : 0.0;
        left_shift = right_shift = -1.0;
        const bool was_stepping = stepping;
        stepping = false;
        Motion out = desired;
        const bool approaching = matched && visible && desired.forward > 0.0;
        // A re-lock can start midway through a pass, with the obstacle already
        // off center and the person beyond it. Check the tangent before sliding.
        if (!side && approaching && gap >= 0.45 && hit > 0.0 && nearest.x <= 0.88 &&
            std::abs(nearest.y) >= kRadius && std::abs(nearest.y) <= 0.54 &&
            nearest.y * desired.turn > 0.0 && std::abs(desired.turn) >= 0.45) {
            const int dir = nearest.y > 0 ? -1 : 1;
            if (view.rays[1 + dir] >= 8 && collision(view, {desired.forward, 0, 0}, travel, offset) < 0.0)
                side = dir;
        }
        update_corner(view, offset, dt, new_frame);
        if (hit < 0.0) {
            if (new_frame && side && ++clear_frames >= 3 && (corner_remaining <= 0.0 || gap < 0.35)) {
                side = corner_side = 0;
                shifted = corner_remaining = escape_angle = 0.0;
                clear_frames = 0;
            }
            blocked_frames = 0;
            state = "clear";
            if (!blending && !side) return last = desired;
        } else {
            clear_frames = 0;
            blending = true;
        }
        const bool returning = side && side * desired.turn < 0.0;
        const bool rounding = approaching && returning && gap >= 0.35 &&
            (hit > 0.0 || corner_remaining > 0.0 || clear_frames > 0) &&
            round_corner(view, desired, travel, offset, gap, dt, out);
        if (returning && !rounding && corner_remaining > 0.0 && gap >= 0.35 && hit < 0.0) {
            // A brief miss may decelerate along the tangent, never cut inside.
            out = {std::min(desired.forward, last.forward), 0.0, 0.0};
            if (collision(view, out, travel, offset) >= 0.0) return last = {};
            state = "pass";
        } else if (!rounding && hit >= 0.0) {
            const bool can_step = approaching && gap >= 0.35 && hit > 0.0 &&
                (std::abs(desired.turn) < 0.70 || returning);
            const bool curved = approaching && hit > 0.15 && curve(view, desired, travel, offset, out);
            if (!curved) {
                if (matched && visible && gap >= 0.35 && hit > 0.0 && hit <= 0.18 &&
                    turn_away(view, offset, dt)) return last;
                if (can_step && hit <= 0.45 &&
                    sidestep(view, offset, travel, desired.turn, dt)) return last;
                state = visible ? "blocked" : "unknown";
                if (side && new_frame && ++blocked_frames >= 3) {
                    side = corner_side = 0;
                    corner_remaining = 0.0;
                }
                if (!visible || was_stepping || returning || hit == 0.0 ||
                    (closest <= kNear * kNear && desired.turn * nearest.y > 0.0)) return last = {};
                if (matched && std::abs(desired.turn) > 0.02)
                    return pivot(view, desired.turn, dt, offset);
                // With a centered target and no detour, brake along the approach.
                const double cap = std::max(0.0, (hit - 0.18) * 0.8);
                if (cap == 0.0 || desired.forward == 0.0) return last = {};
                out = {std::min(desired.forward, cap), 0.0, 0.0};
                const double straight = collision(view, out, travel, offset);
                if (straight >= 0.0) out.forward = std::min(out.forward, std::max(0.0, (straight - 0.18) * 0.8));
                if (out.forward == 0.0) return last = {};
            }
        }
        // The normal servo already limits acceleration. Only smooth the transition
        // between its command and the detour, including the return to direct follow.
        out.lateral = last.lateral + std::clamp(out.lateral - last.lateral, -0.9 * dt, 0.9 * dt);
        out.turn = last.turn + std::clamp(out.turn - last.turn, -3.0 * dt, 3.0 * dt);
        // The release ramp may still contain sideways motion from the previous arc.
        if (out.forward == 0.0 && !turn_clear(view, out.lateral, out.turn, offset)) {
            state = "blocked";
            if (matched) return pivot(view, desired.turn, dt, offset);
            return last = {};
        }
        blending = rounding || hit >= 0.0 || std::abs(out.lateral - desired.lateral) > 1e-6 ||
            std::abs(out.turn - desired.turn) > 1e-6;
        return last = out;
    }
};

}  // namespace go2::follow
#endif

#ifdef GO2_FOLLOW_VISION
#include <optional>
#include <opencv2/core/types.hpp>

namespace go2::follow {

struct Person {
    cv::Rect box;
    float score;
    std::optional<float> depth;
    std::optional<cv::Rect> depth_roi;
};

inline float overlap(const cv::Rect& a, const cv::Rect& b) {
    const int intersection = (a & b).area();
    return static_cast<float>(intersection) / std::max(1, a.area() + b.area() - intersection);
}

// LAS2 can lag RGB. Reject both splits and merges before sampling a historical torso.
inline const Person* depth_match(const Person& person, const std::vector<Person>& current,
    const std::vector<Person>& history) {
    constexpr float threshold = 0.35F;
    const Person* candidate = nullptr;
    for (const auto& past : history) {
        if (overlap(person.box, past.box) < threshold) continue;
        if (candidate) return nullptr;
        candidate = &past;
    }
    if (!candidate) return nullptr;
    for (const auto& other : current) {
        if (&other != &person && overlap(other.box, candidate->box) >= threshold) return nullptr;
    }
    return candidate;
}

}  // namespace go2::follow
#endif

#ifdef GO2_FOLLOW_EIS
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include <lens/fisheye.hpp>
#include <mapping/adaptive_zoom.hpp>
#include <mapping/gyroflow_map.hpp>
#include <pipeline/gyroflow_smoothing.hpp>
#include <vqf.hpp>

namespace go2::preview {

using WarpGrid = std::array<std::array<float, 2>, 41 * 26>;

struct WarpMap {
    explicit WarpMap(bool direct = false) : per_pixel(direct) {}
    const bool per_pixel;
    WarpGrid grid{};
    // Column-major rotation, matching GLSL mat3 and Eigen's default storage.
    std::array<float, 9> rotation{};
    std::array<float, 4> intrinsics{}, distortion{};
    float fov{}, field_limit{};
};

class Warp {
public:
    virtual ~Warp() = default;
    static std::unique_ptr<Warp> gles();
    static std::unique_ptr<Warp> opencl();
    virtual void render(int input_fd, int output_fd, int stride, int crop, const WarpMap& map) = 0;
};

using Q = Eigen::Quaterniond;
using V = Eigen::Vector3d;

struct Projection {
    Eigen::Matrix3d rotation;
    double fov;
};

constexpr double kLookaheadMs = 100;
constexpr double kHistoryMs = 5000;

// VQF consumes every IMU sample. The EDU profile also smooths at IMU rate.
class Motion {
public:
    Motion(const Eigen::Matrix3d& mount, double hz)
        : mount_(mount), camera_from_imu_(Q(mount).normalized()), filter_(period(hz)), sample_ms_(1000 / hz) {}

    // EDU's camera_ns has already been corrected by the integer IMU offset.
    // Use a temporary local origin if IMU arrives before the first exposure.
    void push_camera_imu(int64_t camera_ns, const V& gyro, const V& accel) {
        if (!origin_ns_) origin_ns_ = camera_ns;
        // Use the exact matrix as in the EDU reference, without a quaternion round-trip.
        integrate(static_cast<double>(camera_ns - *origin_ns_) / 1e6, gyro, accel, mount_);
    }

    double exposure_ms(int64_t ns) {
        if (!have_exposure_) {
            if (origin_ns_) {
                const int64_t delta = *origin_ns_ - ns;
                for (auto& pose : poses_)
                    pose.time_ms = static_cast<double>(delta + std::llround(pose.time_ms * 1e6)) / 1e6;
            }
            origin_ns_ = ns;
            have_exposure_ = true;
        }
        // Match frames.csv pts_us. Subtract integer stamps before conversion.
        return static_cast<double>((ns - *origin_ns_) / 1000) / 1000.0;
    }

    void push(double ms, const V& gyro, const V& accel) {
        integrate(ms, gyro, accel, camera_from_imu_);
    }

    bool ready(double ms) const {
        return !poses_.empty() && ms >= poses_.front().time_ms + 60 && ms <= poses_.back().time_ms + 25;
    }

    // Never read past the cutoff, even if the camera supplied IMU in batches.
    std::vector<eis::Pose> window(double ms, bool edu_online = false) const {
        const double cutoff = edu_online ? ms : ms + kLookaheadMs;
        const auto end = std::upper_bound(poses_.begin(), poses_.end(), cutoff,
            [](double t, const eis::Pose& p) { return t < p.time_ms; });
        if (end == poses_.begin() || !ready(ms) || (end - 1)->time_ms < cutoff - 2 * sample_ms_) return {};
        if (edu_online) {
            auto first = std::lower_bound(poses_.begin(), end, ms - kHistoryMs,
                [](const eis::Pose& p, double t) { return p.time_ms < t; });
            if (first != poses_.begin()) --first;
            return {first, end};
        }
        std::vector<eis::Pose> out;
        out.reserve(307);
        for (int i = -300; i < 6; ++i) {
            const double t = ms + i * (1000.0 / 60);
            if (t >= poses_.front().time_ms && t < (end - 1)->time_ms)
                out.push_back({t, eis::orientation_at(poses_, t)});
        }
        out.push_back(*(end - 1));
        return out;
    }

private:
    template <class Rotation>
    void integrate(double ms, const V& gyro, const V& accel, const Rotation& rotation) {
        if (!std::isfinite(ms) || !gyro.allFinite() || gyro.norm() > 35 || !accel.allFinite() ||
            accel.squaredNorm() < 1e-8 || accel.norm() > 100) {
            reset();
            return;
        }
        if (!poses_.empty() && (ms <= poses_.back().time_ms || ms - poses_.back().time_ms > 40)) reset();

        // SpacemiT EIS maps camera right/down/forward to the VQF axes.
        const V w = rotation * gyro;
        const V a = rotation * accel;
        const double gyr[] = {w.x(), -w.y(), -w.z()};
        const double acc[] = {a.x(), -a.y(), -a.z()};
        filter_.update(gyr, acc);
        double q[4];
        filter_.getQuat6D(q);
        poses_.push_back({ms, Q(q[0], q[1], -q[2], -q[3]).normalized()});
        if (ms - poses_.front().time_ms > kHistoryMs + 500) {
            const auto keep = std::lower_bound(poses_.begin(), poses_.end(), ms - kHistoryMs - 250,
                [](const eis::Pose& p, double t) { return p.time_ms < t; });
            poses_.erase(poses_.begin(), keep);
        }
    }

    static double period(double hz) {
        if (!(hz >= 100 && hz <= 4000)) throw std::invalid_argument("invalid camera IMU frequency");
        return 1 / hz;
    }

    void reset() {
        filter_.resetState();
        poses_.clear();
    }

    std::optional<int64_t> origin_ns_;
    bool have_exposure_{};
    Eigen::Matrix3d mount_;
    Q camera_from_imu_;
    VQF filter_;
    double sample_ms_;
    std::vector<eis::Pose> poses_;
};

class Lens {
public:
    Lens(double fx, double fy, double cx, double cy, const std::vector<double>& distortion,
        double field_limit = 1.48, double lookahead_ms = kLookaheadMs) {
        if (!(fx > 0 && fy > 0 && cx > 0 && cy > 0) || distortion.size() != 4)
            throw std::invalid_argument("invalid equidistant calibration");
        config.input_width = config.output_width = 640;
        config.input_height = config.output_height = 400;
        config.delay_ms = lookahead_ms;
        config.zoom = 1.3;
        config.adaptive_zoom_window_ms = 4000;
        config.zoom_step_percent = 3;
        config.pose_response_ms = 45;
        config.fx = fx;
        config.fy = fy;
        config.cx = cx;
        config.cy = cy;
        std::copy_n(distortion.begin(), 4, config.distortion.begin());
        if (!(field_limit > 0 && field_limit < 1.571)) throw std::invalid_argument("invalid EIS field limit");
        config.field_limit = field_limit;
        config.max_smoothness_ms = kHistoryMs / 5;
        config.alpha_0_1s_ms = 100;
        config.direction_window_ms = 500;
        zoom_.emplace(config);
    }

    // AdaptiveZoom keeps a reference to this instance's calibration.
    Lens(const Lens&) = delete;
    Lens& operator=(const Lens&) = delete;

    Projection project(const std::vector<eis::Pose>& history, double ms, WarpMap& map) {
        if (history.empty()) throw std::invalid_argument("missing camera poses");
        // A slow EDU frame is still continuous if the IMU covers the interval.
        const bool gap = ms - previous_ms_ > 100 && (!map.per_pixel || history.front().time_ms > previous_ms_);
        if (ms <= previous_ms_ || gap) zoom_.emplace(config);
        previous_ms_ = ms;
        const auto smoothed = eis::smooth_gyroflow_default(config, history);
        const Q target = eis::orientation_at(smoothed, ms);
        // EDU1 has no calibrated readout time. Use one rotation for the whole image.
        std::vector<Eigen::Matrix3d> rows;
        if (!map.per_pixel) {
            const Q raw = eis::orientation_at(history, ms);
            rows.push_back((raw.conjugate() * target).toRotationMatrix());
        } else {
            rows = eis::rolling_shutter_matrices(config, history, ms, target);
        }
        const double fov = zoom_->update_with_pose(rows, ms, target, history);
        if (!(fov > 0 && std::isfinite(fov))) throw std::runtime_error("invalid EIS field of view");
        if (map.per_pixel) {
            std::copy_n(rows.front().data(), 9, map.rotation.begin());
            map.intrinsics = {static_cast<float>(config.fx), static_cast<float>(config.fy),
                static_cast<float>(config.cx), static_cast<float>(config.cy)};
            std::copy_n(config.distortion.begin(), 4, map.distortion.begin());
            map.fov = static_cast<float>(fov);
            map.field_limit = static_cast<float>(config.field_limit);
            return {rows.front(), fov};
        }
        for (int y = 0; y <= 400; y += 16) {
            for (int x = 0; x <= 640; x += 16) {
                const auto p = eis::source_pixel(config, rows, fov, x, y);
                if (!(p.x >= 0 && p.x <= 640 && p.y >= 0 && p.y <= 400)) {
                    zoom_.emplace(config);
                    throw std::runtime_error("insufficient EIS coverage");
                }
                map.grid[(y / 16) * 41 + x / 16] = {static_cast<float>(p.x), static_cast<float>(p.y)};
            }
        }
        return {rows.front(), fov};
    }

    std::array<int, 4> box(const Projection& view, std::array<int, 4> rect) const {
        double x0 = 640, y0 = 400, x1 = 0, y1 = 0;
        for (int i = 0; i <= 8; ++i) {
            const double t = i / 8.0;
            for (const cv::Point2d edge : {cv::Point2d(t, 0), {t, 1}, {0, t}, {1, t}}) {
                const cv::Point2d pixel(rect[0] + edge.x * rect[2], rect[1] + edge.y * rect[3]);
                const auto ray = eis::lens_unproject(config, pixel);
                if (!ray) continue;
                const V v = view.rotation.transpose() * *ray;
                if (v.z() <= 1e-6) continue;
                const double x = std::clamp(320 + v.x() * config.fx / (view.fov * v.z()), 0., 640.);
                const double y = std::clamp(200 + v.y() * config.fy / (view.fov * v.z()), 0., 400.);
                x0 = std::min(x0, x);
                x1 = std::max(x1, x);
                y0 = std::min(y0, y);
                y1 = std::max(y1, y);
            }
        }
        return {cvRound(x0), cvRound(y0), cvRound(std::max(0., x1-x0)), cvRound(std::max(0., y1-y0))};
    }

    eis::Config config{};

private:
    std::optional<eis::AdaptiveZoom> zoom_;
    double previous_ms_{};
};

}  // namespace go2::preview
#endif  // GO2_FOLLOW_EIS
#endif  // FOLLOW_HPP
