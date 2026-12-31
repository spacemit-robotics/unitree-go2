/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include "controller.hpp"
#include "follow.hpp"
#include "policy.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace go2 {
namespace {
// Spread each 50 Hz target change across part of the policy interval, leaving time to settle.
constexpr double kDanceRampSeconds = .012;
enum class HistoryOrder { kOldestFirst, kNewestFirst };

template <std::size_t Frames, std::size_t Size>
void seed_history(std::array<float, Size> &history, const std::vector<float> &frame) {
    static_assert(Frames > 0 && Size % Frames == 0);
    if (frame.size() != Size / Frames)
        throw std::logic_error("policy history frame dimension mismatch");
    for (std::size_t index = 0; index < Frames; ++index)
        std::copy(frame.begin(), frame.end(), history.begin() + index * frame.size());
}

template <std::size_t Frames, std::size_t Size>
void update_history(
    std::array<float, Size> &history, bool &initialized, const std::vector<float> &frame, HistoryOrder order) {
    static_assert(Frames > 0 && Size % Frames == 0);
    if (frame.size() != Size / Frames)
        throw std::logic_error("policy history frame dimension mismatch");
    if (!initialized) {
        seed_history<Frames>(history, frame);
        initialized = true;
    } else if (order == HistoryOrder::kNewestFirst) {
        std::move_backward(history.begin(), history.end() - frame.size(), history.end());
        std::copy(frame.begin(), frame.end(), history.begin());
    } else {
        std::move(history.begin() + frame.size(), history.end(), history.begin());
        std::copy(frame.begin(), frame.end(), history.end() - frame.size());
    }
}

Joints positions(const RobotState &state) {
    Joints result{};
    for (std::size_t i = 0; i < result.size(); ++i)
        result[i] = state.motors.joints[i].feedback.position_rad;
    return result;
}
float smoothstep(double elapsed, double duration) {
    const float t = std::clamp(static_cast<float>(elapsed) / static_cast<float>(duration), 0.F, 1.F);
    return t * t * (3.F - 2.F * t);
}
Joints interpolate(const Joints &from, const Joints &to, double elapsed, double duration) {
    const float a = smoothstep(elapsed, duration);
    Joints result{};
    for (std::size_t i = 0; i < result.size(); ++i)
        result[i] = from[i] * (1.F - a) + to[i] * a;
    return result;
}
// The flip episodes are aerial: while one is running, a missing or faulted
// policy frame and a body-IMU dropout must hold the last verified command rather
// than command a crouch.  The same rule as the aerial envelope: real faults
// (invalid/stale motor feedback, driver error, temperature) still stop the
// episode, but nothing may actively drive the robot into the ground mid-air.
bool aerial_flip(Mode mode) {
    return mode == Mode::kForwardJump;
}

Commands pose_commands(const PolicyAdapter &adapter, const Joints &target, bool walking, Mode mode = Mode::kStand,
    std::size_t variant_index = 0) {
    Commands result{};
    // Pose control has no policy model, including the FixStand entry stage.
    const GainSet gains = walking ? adapter.policy_gains(mode, variant_index) : GainSet{kStandKp, kStandKd};
    const auto &kp = gains.kp;
    const auto &kd = gains.kd;
    if (walking) {
        // Only the mode gain arrays are model-side (slot order); the joint target
        // is already in this robot's own motor order.
        const auto &map = adapter.variant(mode, variant_index).mapping;
        for (std::size_t policy_index = 0; policy_index < result.size(); ++policy_index) {
            const auto hardware_index = map[policy_index];
            result[hardware_index].mode = MotorMode::kFoc;
            result[hardware_index].position_rad = target[hardware_index];
            result[hardware_index].kp = kp[policy_index];
            result[hardware_index].kd = kd[policy_index];
        }
    } else {
        for (std::size_t hardware_index = 0; hardware_index < result.size(); ++hardware_index) {
            result[hardware_index].mode = MotorMode::kFoc;
            result[hardware_index].position_rad = target[hardware_index];
            result[hardware_index].kp = kp[hardware_index];
            result[hardware_index].kd = kd[hardware_index];
        }
    }
    return result;
}

float slew(float current, float target, double acceleration_delta, double deceleration_delta) {
    // A reversal brakes to zero before building speed in the other direction.
    if (current * target < 0.0F)
        target = 0.0F;
    const float delta = target - current;
    const float limit =
        static_cast<float>(std::fabs(target) < std::fabs(current) ? deceleration_delta : acceleration_delta);
    return current + std::clamp(delta, -limit, limit);
}

// The manual rollover diagnostic blends recorded poses in 0.8 s segments.
constexpr float kRolloverPi = 3.14159265358979323846F;
constexpr float kRolloverTiltThreshold = 60.0F * kRolloverPi / 180.0F;
constexpr double kRolloverSegmentDuration = 0.8;
// Keep the actor through foot placement and finish before its stand-up phase.
constexpr std::uint64_t kRolloverCrouchFirstFrame = 137;
constexpr std::uint64_t kRolloverCrouchDeadlineFrame = 154;
constexpr unsigned kRolloverCrouchReadyFrames = 4;
constexpr double kRolloverTorqueRampSeconds = .16;
constexpr double kRolloverTorqueFilterSeconds = .010;
// Six uses poses 1-4, eight uses poses 1-6, and nine uses poses 1-7.
// Eight omits the original segment 8 and returns directly from pose 6 to Pose A.
constexpr std::size_t kRolloverSegmentCount = 9;
constexpr float rollover_rad(float degrees) { return degrees * kRolloverPi / 180.0F; }

bool tilt_exceeds(const ImuSample &imu, float roll_threshold, float pitch_threshold) {
    const auto &q = imu.quaternion;
    const float norm = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (!std::isfinite(norm) || norm <= 1e-6F)
        return false;
    const float roll = std::atan2(2.0F * (q[0] * q[1] + q[2] * q[3]), norm - 2.0F * (q[1] * q[1] + q[2] * q[2]));
    const float pitch = std::asin(std::clamp(2.0F * (q[0] * q[2] - q[3] * q[1]) / norm, -1.0F, 1.0F));
    return std::fabs(roll) > roll_threshold || std::fabs(pitch) > pitch_threshold;
}
// Negative when upright and positive when lying on the back.
float rollover_gravity_z(const ImuSample &imu) {
    const auto &q = imu.quaternion;
    const float norm = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    return 2.F * (q[1] * q[1] + q[2] * q[2]) / norm - 1.F;
}
bool rollover_tilted(const ImuSample &imu) {
    return tilt_exceeds(imu, kRolloverTiltThreshold, kRolloverTiltThreshold);
}
bool rollover_crouch_ready(const RobotState &state, const Joints &crouch_pose) {
    const auto &gyro = state.imu.angular_velocity;
    const float speed_squared = gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2];
    if (rollover_gravity_z(state.imu) >= -.95F || speed_squared >= .9F * .9F)
        return false;
    constexpr std::array<float, kMotorsPerLeg> kCrouchTolerance{.65F, 1.25F, .40F};
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        const auto &feedback = state.motors.joints[i].feedback;
        if (std::fabs(feedback.position_rad - crouch_pose[i]) >= kCrouchTolerance[i % kMotorsPerLeg] ||
            std::fabs(feedback.velocity_rad_s) >= 4.F)
            return false;
    }
    return true;
}
constexpr std::array<std::array<float, kNumJoints>, 7> kRolloverRecordedPoses{{
    {rollover_rad(-12.41F), rollover_rad(180.69F), rollover_rad(-157.62F), rollover_rad(48.39F), rollover_rad(92.19F),
        rollover_rad(-156.62F), rollover_rad(-12.41F), rollover_rad(180.69F), rollover_rad(-157.62F),
        rollover_rad(48.39F), rollover_rad(92.19F), rollover_rad(-156.62F)},
    {rollover_rad(-16.56F), rollover_rad(165.84F), rollover_rad(-148.77F), rollover_rad(48.42F), rollover_rad(145.70F),
        rollover_rad(-135.56F), rollover_rad(-16.56F), rollover_rad(165.84F), rollover_rad(-148.77F),
        rollover_rad(48.42F), rollover_rad(145.70F), rollover_rad(-135.56F)},
    {rollover_rad(-42.57F), rollover_rad(173.07F), rollover_rad(-148.89F), rollover_rad(0.61F), rollover_rad(145.73F),
        rollover_rad(-135.94F), rollover_rad(-42.57F), rollover_rad(173.07F), rollover_rad(-148.89F),
        rollover_rad(0.61F), rollover_rad(145.73F), rollover_rad(-135.94F)},
    {rollover_rad(-0.86F), rollover_rad(137.94F), rollover_rad(-152.15F), rollover_rad(-6.05F), rollover_rad(138.46F),
        rollover_rad(-152.04F), rollover_rad(-0.86F), rollover_rad(137.94F), rollover_rad(-152.15F),
        rollover_rad(-6.05F), rollover_rad(138.46F), rollover_rad(-152.04F)},
    {rollover_rad(-24.41F), rollover_rad(164.64F), rollover_rad(-150.95F), rollover_rad(-47.62F), rollover_rad(141.23F),
        rollover_rad(-149.55F), rollover_rad(-24.41F), rollover_rad(164.64F), rollover_rad(-150.95F),
        rollover_rad(-47.62F), rollover_rad(141.23F), rollover_rad(-149.55F)},
    {rollover_rad(22.38F), rollover_rad(29.45F), rollover_rad(-123.36F), rollover_rad(-48.56F), rollover_rad(136.08F),
        rollover_rad(-148.25F), rollover_rad(22.38F), rollover_rad(29.45F), rollover_rad(-123.36F),
        rollover_rad(-48.56F), rollover_rad(136.08F), rollover_rad(-148.25F)},
    {rollover_rad(22.38F), rollover_rad(29.45F), rollover_rad(-123.36F), rollover_rad(-16.07F), rollover_rad(149.03F),
        rollover_rad(-156.68F), rollover_rad(22.38F), rollover_rad(29.45F), rollover_rad(-123.36F),
        rollover_rad(-16.07F), rollover_rad(149.03F), rollover_rad(-156.68F)},
}};
Joints rollover_target(const Joints &initial, const Joints &pose_a, double elapsed_seconds) {
    if (!std::isfinite(elapsed_seconds) || elapsed_seconds <= 0.0)
        return initial;
    double remaining = elapsed_seconds;
    std::size_t segment = 0;
    while (segment + 1 < kRolloverSegmentCount && remaining >= kRolloverSegmentDuration) {
        remaining -= kRolloverSegmentDuration;
        ++segment;
    }
    const float alpha = std::clamp(static_cast<float>(remaining / kRolloverSegmentDuration), 0.0F, 1.0F);
    const float smooth = alpha * alpha * (3.0F - 2.0F * alpha);
    const Joints &from = segment == 0 ? initial : (segment == 1 ? pose_a : kRolloverRecordedPoses[segment - 2]);
    const Joints &to =
        segment == 0 ? pose_a : (segment == kRolloverSegmentCount - 1 ? pose_a : kRolloverRecordedPoses[segment - 1]);
    Joints result{};
    for (std::size_t i = 0; i < kNumJoints; ++i)
        result[i] = from[i] * (1.0F - smooth) + to[i] * smooth;
    return result;
}

bool walking_mode(Mode mode) {
    return mode == Mode::kWalk || mode == Mode::kTerrain || mode == Mode::kSuperMimicRough;
}

bool requires_fixstand(Mode mode) {
    switch (mode) {
    case Mode::kWalk:
    case Mode::kWave:
    case Mode::kForwardJump:
    case Mode::kDance:
    case Mode::kSit:
    case Mode::kTerrain:
    case Mode::kSuperMimicRough:
        return true;
    default:
        return false;
    }
}

Joints action_entry_target(const PolicyAdapter &adapter, Mode mode, const std::vector<Joints> &trajectory) {
    switch (mode) {
    case Mode::kForwardJump:
    case Mode::kDance:
    case Mode::kWave:
        return adapter.action_to_hardware_targets({}, mode);
    case Mode::kSit:
        return adapter.sit_hardware_targets(trajectory, {}, 0.F);
    default:
        return kStandPose;
    }
}

} // namespace

const char *mode_name(Mode mode) {
    switch (mode) {
    case Mode::kPassive:
        return "passive";
    case Mode::kCrouch:
        return "crouch";
    case Mode::kStand:
        return "stand";
    case Mode::kWalk:
        return "walk";
    case Mode::kWave:
        return "wave";
    case Mode::kTerrain:
        return "terrain";
    case Mode::kSuperMimicRough:
        return "supermimic_rough";
    case Mode::kForwardJump:
        return "forward_jump";
    case Mode::kDance:
        return "dance";
    case Mode::kSit:
        return "sit";
    case Mode::kRollover:
        return "rollover";
    }
    return "unknown";
}
Mode parse_mode(const std::string &value) {
    if (value == "passive")
        return Mode::kPassive;
    if (value == "crouch")
        return Mode::kCrouch;
    if (value == "stand")
        return Mode::kStand;
    if (value == "walk" || value == "navigation" || value == "ai_agent" || value == "person_follow")
        return Mode::kWalk;
    if (value == "wave")
        return Mode::kWave;
    if (value == "terrain")
        return Mode::kTerrain;
    if (value == "supermimic_rough")
        return Mode::kSuperMimicRough;
    if (value == "forward_jump")
        return Mode::kForwardJump;
    if (value == "dance")
        return Mode::kDance;
    if (value == "sit")
        return Mode::kSit;
    if (value == "rollover")
        return Mode::kRollover;
    throw std::invalid_argument("unknown mode");
}

Controller::Controller(ControllerConfig config) : config_(std::move(config)) {
    if (!config_.policy_adapter)
        throw std::invalid_argument("missing policy adapter configuration");
    for (double value : {config_.motor_soft_timeout, config_.motor_hard_timeout, config_.rr_motor_soft_timeout,
                config_.rr_motor_hard_timeout, config_.imu_soft_timeout, config_.imu_hard_timeout, config_.command_timeout,
                config_.stand_duration, config_.crouch_pose_duration, config_.crouch_duration,
                config_.move_linear_acceleration, config_.move_yaw_acceleration, config_.move_linear_deceleration,
                config_.move_yaw_deceleration,
                static_cast<double>(config_.maximum_position),
                static_cast<double>(config_.maximum_velocity)}) {
        if (!std::isfinite(value) || value <= 0)
            throw std::invalid_argument("control limits must be finite and positive");
    }
    if (config_.motor_hard_timeout <= config_.motor_soft_timeout || config_.motor_hard_timeout > .5 ||
        config_.rr_motor_hard_timeout <= config_.rr_motor_soft_timeout || config_.rr_motor_hard_timeout > 3.0 ||
        config_.imu_hard_timeout <= config_.imu_soft_timeout || config_.maximum_temperature <= 0 ||
        config_.stand_duration < .2 || config_.stand_duration > 5 || config_.crouch_pose_duration < .2 ||
        config_.crouch_pose_duration > 10 || config_.crouch_duration < .2 || config_.crouch_duration > 5) {
        throw std::invalid_argument("invalid timeout ordering, temperature or transition duration");
    }
    for (float value : config_.crouch_pose)
        if (!std::isfinite(value))
            throw std::invalid_argument("invalid crouch pose");
}

bool mode_uses_policy(Mode mode) {
    return mode != Mode::kPassive && mode != Mode::kStand && mode != Mode::kCrouch && mode != Mode::kRollover;
}

StatusLightState status_light_state(Mode mode, const RobotState& state, TimePoint now, bool input_alive,
    double imu_timeout, double motor_timeout) {
    // Transaction failures and individual missing replies deliberately do not
    // feed this indicator. Only loss of every motor's feedback is a bus fault.
    if (state.motors.startup_pose_invalid || state.motors.session_anchor_faulted)
        return {StatusLight::kRed, "startup_pose_invalid"};
    if (!state.imu.valid || state.imu.received_at == TimePoint{} || now < state.imu.received_at ||
        seconds(now - state.imu.received_at) > imu_timeout)
        return {StatusLight::kRed, "imu_no_data"};
    if (!input_alive)
        return {StatusLight::kRed, "teleop_no_data"};
    const bool all_offline = std::all_of(state.motors.joints.begin(), state.motors.joints.end(),
        [now, motor_timeout](const TimedJointFeedback& joint) {
            return !joint.valid || joint.received_at == TimePoint{} || now < joint.received_at ||
                seconds(now - joint.received_at) > motor_timeout;
        });
    if (all_offline)
        return {StatusLight::kRed, "all_motors_offline"};
    return {mode_uses_policy(mode) ? StatusLight::kOrange : StatusLight::kGreen, ""};
}

Controller::Health Controller::motor_health(
    const RobotState &s, TimePoint now, std::string &reason, bool enforce_position_limits) const {
    if (s.motors.session_anchor_faulted) {
        reason = "session anchor fault; restart at Pose A";
        return Health::kUnsafe;
    }
    // Failed transactions are diagnostic counters. Protection uses each motor's
    // last actual feedback time below, rather than failures across a leg sweep.
    // Skills and running may exceed the ordinary joint-speed limit during their
    // motion or lowering phase. Preserve feedback freshness, finite-value,
    // driver-error and temperature checks throughout these modes.
    const bool model_velocity_motion = mode_ == Mode::kForwardJump ||
        mode_ == Mode::kSit ||
        mode_ == Mode::kWave;
    bool stale = false, hot = false, position_out_of_range = false;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        const auto &timed = s.motors.joints[i];
        const auto &f = timed.feedback;
        const double age = seconds(now - timed.received_at);
        // v7 asymmetric thigh limits; hips/calves use the configured absolute limit.
        const float low = i % 3 == 1 ? (i < 6 ? -kTwoPi / 4.F : -kTwoPi / 12.F) : -config_.maximum_position;
        const float high = i % 3 == 1
            ? (i < 6 ? kTwoPi * 5.F / 9.F : kTwoPi * 23.F / 36.F)
            : config_.maximum_position;
        if (!timed.valid) {
            reason = "motor " + std::to_string(i) + " feedback invalid";
            return Health::kUnsafe;
        }
        if (!f.position_anchored) {
            reason = "motor " + std::to_string(i) + " session anchor invalid";
            return Health::kUnsafe;
        }
        if (!std::isfinite(f.position_rad) || !std::isfinite(f.velocity_rad_s)) {
            reason = "motor " + std::to_string(i) + " feedback non-finite";
            return Health::kUnsafe;
        }
        if (f.error != 0) {
            reason = "motor " + std::to_string(i) + " driver error=" + std::to_string(static_cast<unsigned>(f.error));
            return Health::kUnsafe;
        }
        // On new_bigcore, every UART shares the same native-UART transaction path.
        // A timed-out transaction keeps that motor's last verified sample, so use
        // the same bounded freshness grace for all twelve motors instead of only
        // the historically degraded RR UART6 leg.
        const bool degraded_uart = config_.rr_uart6_degraded;
        const double soft_timeout = degraded_uart ? config_.rr_motor_soft_timeout : config_.motor_soft_timeout;
        const double hard_timeout = degraded_uart ? config_.rr_motor_hard_timeout : config_.motor_hard_timeout;
        if (age < 0 || age > hard_timeout) {
            reason = "motor " + std::to_string(i) + " feedback stale age=" + std::to_string(age);
            return Health::kUnsafe;
        }
        if (!model_velocity_motion && std::fabs(f.velocity_rad_s) > config_.maximum_velocity) {
            reason = "motor " + std::to_string(i) + " velocity=" + std::to_string(f.velocity_rad_s);
            return Health::kUnsafe;
        }
        position_out_of_range = position_out_of_range ||
            (enforce_position_limits && (f.position_rad < low || f.position_rad > high));
        // The motor worker keeps the last verified sample when a new_bigcore UART
        // transaction times out.  Do not turn that expected read failure into a
        // controller stale state or protective crouch during the bounded grace
        // period.  All twelve motors use the same rule.
        stale = stale || age > soft_timeout;
        hot = hot || f.temperature_c > config_.maximum_temperature;
    }
    // A position-limit violation is recoverable only when every other motor
    // safety check is still good.  Keep mixed position+stale/hot feedback on
    // the fail-closed path rather than attempting a coordinated crouch from
    // incomplete or thermally unsafe state.
    if (position_out_of_range) {
        if (stale || hot) {
            reason = "motor position out of range with stale or hot feedback";
            return Health::kUnsafe;
        }
        reason = "motor position outside configured limit; protective crouch required";
        return Health::kPositionOutOfRange;
    }
    if (stale) {
        reason = "transient motor feedback stale";
        return Health::kStale;
    }
    if (hot) {
        reason = "motor exceeds temperature limit";
        return Health::kTooHot;
    }
    reason.clear();
    return Health::kFresh;
}

bool Controller::imu_fresh(const ImuSample &imu, TimePoint now) const {
    if (!imu.valid)
        return false;
    if (now < imu.received_at || seconds(now - imu.received_at) > config_.imu_soft_timeout) {
        return false;
    }
    for (float v : imu.angular_velocity)
        if (!std::isfinite(v))
            return false;
    float norm = 0;
    for (float v : imu.quaternion)
        norm += v * v;
    return std::isfinite(norm) && norm > 1e-6F;
}
void Controller::invalidate_policy() {
    supermimic_history_initialized_ = false;
    ++generation_;
    target_valid_ = false;
    target_variant_ = 0;
    inference_fault_.clear();
    rollover_crouch_ready_frames_ = 0;
}
void Controller::reset_skill_progress() {
    sit_exit_start_.reset();
    sit_exit_stable_since_.reset();
    wave_tick_ = 0U;
    wave_raised_ = true;
    policy_frame_ = 0U;
    rollover_step_ = 0;
    rollover_step_running_ = false;
    rollover_torque_at_ = {};
    rollover_crouch_entry_torque_.reset();
}

void Controller::passive(const std::string &reason) {
    passive_after_exit_ = false;
    mode_ = Mode::kPassive;
    pending_mode_.reset();
    protective_ = false;
    passive_crouch_ = false;
    last_valid_ = stale_hold_ = reseed_ = false;
    pose_a_recovery_ = false;
    velocity_ = {};
    ramped_velocity_ = {};
    velocity_at_ = {};
    ramped_velocity_at_ = {};
    invalidate_policy();
    cts_history_.fill(0.F);
    cts_history_initialized_ = false;

    reset_skill_progress();
    reason_ = reason;
}
void Controller::crouch(const RobotState &s, TimePoint now, std::string reason) {
    passive_after_exit_ = false;
    enter(Mode::kStand, s, now);
    // Missing feedback does not prove that transmission has failed. Seed the
    // bounded stop from a finite anchored sample, or the last commanded pose.
    initial_ = kStandPose;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        if (last_valid_ && std::isfinite(last_[i].position_rad))
            initial_[i] = last_[i].position_rad;
        const auto &joint = s.motors.joints[i];
        if (joint.valid && joint.feedback.position_anchored && std::isfinite(joint.feedback.position_rad))
            initial_[i] = joint.feedback.position_rad;
    }
    protective_ = true;
    ++protective_crouch_id_;
    passive_crouch_ = reason == "user requested passive";
    reason_ = reason;
    velocity_ = {};
    velocity_at_ = {};
}
void Controller::enter(Mode mode, const RobotState &s, TimePoint now) {
    mode_ = mode;
    initial_ = positions(s);
    transition_at_ = policy_at_ = now;
    protective_ = stale_hold_ = reseed_ = false;
    passive_crouch_ = false;
    pose_a_recovery_ = false;
    ramped_velocity_ = {};
    ramped_velocity_at_ = {};
    invalidate_policy();
    // Every policy starts with a clean action/history state.  This matters for
    // finite motion policies whose `time_step` is owned by the lazy Policy
    // instance and for history-stacked running policies.
    if (mode != Mode::kPassive && mode != Mode::kCrouch && mode != Mode::kStand) {
        previous_.fill(0);
        previous_previous_.fill(0);
    }
    cts_history_.fill(0.0F);

    cts_history_initialized_ = false;

    reset_skill_progress();
    if (mode == Mode::kSit || mode == Mode::kForwardJump || mode == Mode::kWave || mode == Mode::kDance) {
        target_ = config_.policy_adapter->action_to_hardware_targets({}, mode, 0.F, config_.sit_reference);
        target_valid_ = true;
    }
    reason_.clear();
}
void Controller::finish_skill(const RobotState &s, TimePoint now) {
    const Mode next = pending_mode_.value_or(Mode::kStand);
    pending_mode_.reset();
    velocity_ = {};
    velocity_at_ = {};
    if (requires_fixstand(next)) {
        enter(Mode::kStand, s, now);
        pending_mode_ = next;
        reason_ = "skill recovery complete; FixStand before " + std::string(mode_name(next));
    } else {
        enter(next, s, now);
        reason_ = "skill recovery complete";
    }
}

Commands Controller::remember(Commands commands) {
    last_ = commands;
    last_valid_ =
        std::any_of(commands.begin(), commands.end(), [](const auto &c) { return c.mode == MotorMode::kFoc; });
    return commands;
}

void Controller::set_velocity(VelocityCommand command, TimePoint now, TimePoint valid_until,
    VelocitySource source) {
    if (!std::isfinite(command.vx) || !std::isfinite(command.vy) || !std::isfinite(command.yaw)) {
        throw std::invalid_argument("velocity command contains NaN or infinity");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    velocity_ = command;
    velocity_at_ = now;
    velocity_source_ = source;
    velocity_deadline_ = valid_until;
}

VelocityCommand Controller::ramp_velocity(VelocityCommand target, TimePoint now) {
    // A 50 Hz policy tick can fall between depth expiry and the next 25 Hz follow
    // command. Allow braking but no further acceleration in that interval.
    const bool expired = now >= velocity_deadline_;
    if (expired && now - velocity_at_ >= follow::kCommandPeriod) target = {};
    // The source command can arrive at either 20 Hz (web) or 50 Hz (SBUS), so
    // slew against elapsed steady-clock time rather than assuming a producer
    // period.  A bounded dt prevents a delayed callback from creating a jump.
    const auto bounded_target = config_.policy_adapter->command_for_mode(target, mode_, velocity_source_);
    const double linear_acceleration = expired ? 0.0 : config_.move_linear_acceleration;
    const double linear_deceleration = config_.move_linear_deceleration;
    const double yaw_acceleration = expired ? 0.0 : config_.move_yaw_acceleration;
    const double yaw_deceleration = config_.move_yaw_deceleration;
    if (ramped_velocity_at_ == TimePoint{} || now < ramped_velocity_at_) {
        ramped_velocity_ = {};
        ramped_velocity_at_ = now;
        return ramped_velocity_;
    }
    const double dt = std::clamp(seconds(now - ramped_velocity_at_), 0.0, 0.10);
    ramped_velocity_at_ = now;
    ramped_velocity_.vx = slew(ramped_velocity_.vx, bounded_target.vx, linear_acceleration * dt,
        linear_deceleration * dt);
    ramped_velocity_.vy = slew(ramped_velocity_.vy, bounded_target.vy, linear_acceleration * dt,
        linear_deceleration * dt);
    ramped_velocity_.yaw = slew(
        ramped_velocity_.yaw, bounded_target.yaw, yaw_acceleration * dt, yaw_deceleration * dt);
    return ramped_velocity_;
}

ModeResult Controller::set_mode(Mode next, const RobotState &s, TimePoint now, bool finish_motion) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string reason;
    const auto health = motor_health(s, now, reason);
    const bool requesting_passive = next == Mode::kPassive;
    if (next == Mode::kPassive) {
        if (mode_ == Mode::kPassive)
            return {true, "already passive"};
        if (protective_)
            return {true, "crouch already in progress; BRAKE follows"};
        if (learned_rollover_active() && !finish_motion) {
            passive("rollover cancelled; BRAKE");
            return {true, reason_};
        }
        const bool has_exit = mode_ == Mode::kWave || mode_ == Mode::kSit ||
            mode_ == Mode::kForwardJump || mode_ == Mode::kDance || mode_ == Mode::kRollover;
        if (finish_motion && health == Health::kFresh && imu_fresh(s.imu, now) && !imu_latched_ &&
            (has_exit || passive_after_exit_)) {
            if (passive_after_exit_)
                return {true, "motion exit before crouch and passive already requested"};
            passive_after_exit_ = true;
            velocity_ = {};
            velocity_at_ = {};
            if (mode_ == Mode::kRollover) {
                reason_ = "finishing recovery before crouch and passive";
                return {true, reason_};
            }
            next = Mode::kStand;
        } else {
            pending_mode_.reset();
            crouch(s, now, "user requested passive" + (reason.empty() ? std::string{} : "; " + reason));
            return {true, "passive requested"};
        }
    }
    if (protective_)
        return {false, "protective crouch is in progress"};
    // An explicit pose request cancels a previously queued model transition.
    if (next == Mode::kCrouch || next == Mode::kStand)
        pending_mode_.reset();
    bool pose_a_recovery = false;
    if (health != Health::kFresh) {
        // Match v9's narrowly scoped recovery path: Passive -> Sit may ignore
        // feedback position limits only. Every other motor safety check remains
        // mandatory, and no other active mode can use this exception.
        if (mode_ != Mode::kPassive || next != Mode::kCrouch || motor_health(s, now, reason, false) != Health::kFresh) {
            return {false, reason};
        }
        pose_a_recovery = true;
    }
    if (!imu_fresh(s.imu, now))
        return {false, "fresh body IMU required"};
    if (imu_latched_)
        return {false, "wait for safety loop to acknowledge IMU recovery"};
    if (next == Mode::kRollover) {
        if (mode_ != Mode::kPassive && mode_ != Mode::kCrouch)
            return {false, "learned rollover requires passive or crouch"};
        if (rollover_gravity_z(s.imu) <= .5F)
            return {false, "learned rollover requires the robot to be lying on its back"};
    }
    if (!requesting_passive)
        passive_after_exit_ = false;
    if (mode_ == Mode::kWave && next != mode_) {
        pending_mode_ = next;
        wave_raised_ = false;
        ++generation_;  // Reject work sampled before the lower-hand request.
        reason_ = "lowering wave before " + std::string(mode_name(next));
        return {true, reason_};
    }
    if (mode_ == Mode::kSit && (next != mode_ || sit_exit_start_)) {
        pending_mode_ = next;
        if (!sit_exit_start_) {
            sit_exit_start_ = std::max(policy_frame_ * kSkillControlDt, kSitEndSeconds);
            sit_exit_stable_since_.reset();
            ++generation_; // Reject inference sampled before the stand request.
        }
        reason_ = "sit recovery before " + std::string(mode_name(next));
        return {true, reason_};
    }
    if (mode_ == Mode::kDance && next != mode_) {
        enter(Mode::kStand, s, now);
        velocity_ = {};
        velocity_at_ = {};
        if (passive_after_exit_)
            pending_mode_ = Mode::kPassive;
        else if (next != Mode::kStand)
            pending_mode_ = next;
        reason_ = pending_mode_ ? "FixStand before " + std::string(mode_name(*pending_mode_)) : "dance stopped; FixStand";
        return {true, reason_};
    }
    if (mode_ == Mode::kForwardJump && next != mode_) {
        pending_mode_ = next;
        reason_ = "finishing motion before " + std::string(mode_name(next));
        return {true, reason_};
    }

    if (next == mode_) {
        if (mode_ == Mode::kWave && !wave_raised_) {
            wave_raised_ = true;
            pending_mode_.reset();
            ++generation_;
        }
        return {true, "already in requested mode"};
    }

    if (requires_fixstand(next)) {
        const bool fixstand_ready = next != Mode::kWave && next != Mode::kSit && next != Mode::kForwardJump &&
            next != Mode::kDance && mode_ == Mode::kStand && seconds(now - transition_at_) >= config_.stand_duration &&
            last_valid_;
        if (!fixstand_ready) {
            // Queue the requested policy while ensuring the robot first reaches the
            // fixed standing pose. Reference motions need their own entry pose;
            // other policies reuse an ongoing FixStand.
            pending_mode_ = next;
            if (mode_ != Mode::kStand || next == Mode::kWave || next == Mode::kSit || next == Mode::kForwardJump ||
                next == Mode::kDance)
                enter(Mode::kStand, s, now);
            reason_ = "FixStand before " + std::string(mode_name(next));
            return {
                true, "FixStand started; target mode " + std::string(mode_name(next)) + " will start after transition"};
        }
    }
    pending_mode_.reset();
    enter(next, s, now);
    pose_a_recovery_ = pose_a_recovery;
    return {
        true, pose_a_recovery ? "crouch out-of-range recovery started" : std::string("mode set to ") + mode_name(next)};
}

ModeResult Controller::step_rollover(const RobotState &s, TimePoint now) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string reason;
    if (protective_)
        return {false, "protective crouch is in progress"};
    if (motor_health(s, now, reason) != Health::kFresh)
        return {false, reason};
    if (!imu_fresh(s.imu, now) || imu_latched_)
        return {false, "fresh body IMU required"};
    if (mode_ != Mode::kRollover) {
        if (mode_ != Mode::kPassive && mode_ != Mode::kCrouch)
            return {false, "rollover step test requires passive or crouch"};
        if (!rollover_tilted(s.imu))
            return {false, "rollover requires |roll| > 60 deg or |pitch| > 60 deg"};
        pending_mode_.reset();
        passive_after_exit_ = false;
        enter(Mode::kRollover, s, now);
    } else if (rollover_step_ == 0) {
        return {false, "automatic rollover is running"};
    } else if (seconds(now - rollover_step_at_) < kRolloverSegmentDuration) {
        return {false, "current rollover step is still running"};
    }
    if (rollover_step_ >= kRolloverSegmentCount)
        return {false, "all rollover steps complete; holding Pose A"};
    ++rollover_step_;
    rollover_step_at_ = now;
    rollover_step_running_ = true;
    reason_ = "rollover step " + std::to_string(rollover_step_) + "/" +
        std::to_string(kRolloverSegmentCount) + " running";
    return {true, reason_};
}

Commands Controller::tick(const RobotState &s, TimePoint now) {
    std::lock_guard<std::mutex> lock(mutex_);
    // Preserve priority: motor health, completed stand transition, IMU/inference
    // watchdogs, recovery transitions, then the current mode's command.
    if (auto commands = check_motor_state(s, now))
        return *commands;
    if (auto commands = advance_stand_transition(s, now))
        return *commands;
    if (auto commands = check_policy_health(s, now))
        return *commands;
    advance_recovery(s, now);
    if (passive_after_exit_ && !protective_ &&
        ((mode_ == Mode::kStand && !pending_mode_) ||
            (mode_ == Mode::kRollover && rollover_step_ > 0))) {
        crouch(s, now, "user requested passive");
    }
    return mode_commands(s, now);
}

std::optional<Commands> Controller::check_motor_state(const RobotState &s, TimePoint now) {
    std::string reason;
    auto health = motor_health(s, now, reason);
    if (pose_a_recovery_ && mode_ == Mode::kCrouch && health == Health::kUnsafe)
        health = motor_health(s, now, reason, false);

    // Startup is passive by design.  The motor workers may still be building
    // their session anchors, so an invalid/stale snapshot here means
    // "waiting for feedback", not a runtime fault.  Never send a crouch FOC
    // command before the controller has received a complete valid snapshot and
    // entered active control at least once.
    if (!protective_ && mode_ == Mode::kPassive && !last_valid_) {
        if (imu_fresh(s.imu, now)) {
            imu_latched_ = false;
            imu_stale_since_.reset();
        }
        if (reason_.empty())
            reason_ = "waiting for valid motor feedback";
        return remember({});
    }

    // Once protection has started, keep sending the coordinated crouch even if
    // the same transport fault remains visible.  Clearing FOC here would drop
    // the robot before it reaches the safe crouched pose.
    if (protective_)
        return mode_commands(s, now);

    // Motor faults are checked even when IMU is stale.  Start the protective
    // crouch first; mode_commands() will switch to passive only after the
    // configured crouch duration has elapsed.
    if (health == Health::kUnsafe) {
        crouch(s, now, reason);
        return mode_commands(s, now);
    }
    if (pose_a_recovery_ && health == Health::kTooHot) {
        crouch(s, now, reason);
        return mode_commands(s, now);
    }
    if (mode_ == Mode::kPassive) {
        if (imu_fresh(s.imu, now)) {
            imu_latched_ = false;
            imu_stale_since_.reset();
        }
        return remember({});
    }
    if (health == Health::kStale) {
        if (!last_valid_) {
            crouch(s, now, reason);
            return mode_commands(s, now);
        }
        if (!stale_hold_) {
            invalidate_policy();
            if (mode_ == Mode::kSuperMimicRough)
                mode_ = Mode::kStand;
            stale_hold_ = reseed_ = true;
            velocity_ = {};
            velocity_at_ = {};
        }
        reason_ = reason;
        return last_;
    }
    if (reseed_) {
        initial_ = positions(s);
        transition_at_ = now;
        reseed_ = stale_hold_ = false;
    }
    if (pose_a_recovery_ && motor_health(s, now, reason) == Health::kFresh) {
        pose_a_recovery_ = false;
        reason_.clear();
    }
    if (health == Health::kPositionOutOfRange && !protective_ && !pose_a_recovery_) {
        crouch(s, now, reason);
    }
    if (health == Health::kTooHot && !protective_)
        crouch(s, now, reason);

    return std::nullopt;
}

std::optional<Commands> Controller::advance_stand_transition(const RobotState &s, TimePoint now) {
    if (!protective_ && pending_mode_ && mode_ == Mode::kStand &&
        seconds(now - transition_at_) >= config_.stand_duration && last_valid_) {
        const Mode next = *pending_mode_;
        pending_mode_.reset();
        // Emit the completed FixStand target once before the first policy frame;
        // otherwise the new mode would reuse the previous interpolated command
        // for one control tick and visibly stop short of the fixed pose.
        const Joints final_fixstand_target =
            action_entry_target(*config_.policy_adapter, next, config_.sit_reference);
        const auto final_fixstand = pose_commands(*config_.policy_adapter, final_fixstand_target, false);
        // A graceful passive request goes through the existing protective crouch.
        if (next == Mode::kPassive)
            return remember(final_fixstand);
        enter(next, s, now);
        return remember(final_fixstand);
    }

    return std::nullopt;
}

std::optional<Commands> Controller::check_policy_health(const RobotState &s, TimePoint now) {
    if (imu_fresh(s.imu, now)) {
        imu_stale_since_.reset();
        if (!protective_)
            imu_latched_ = false;
        check_walking_tilt(s, now);
    } else if (!protective_) {
        if (!imu_stale_since_) {
            const auto soft_start = now -
                std::chrono::duration_cast<SteadyClock::duration>(
                    std::chrono::duration<double>(config_.imu_soft_timeout));
            imu_stale_since_ = s.imu.received_at == TimePoint{} ? soft_start : std::min(s.imu.received_at, soft_start);
            invalidate_policy();
        }
        if (seconds(now - *imu_stale_since_) <= config_.imu_hard_timeout) {
            reason_ = "body IMU stale; holding last verified command";
            return last_valid_ ? last_ : Commands{};
        }
        imu_latched_ = true;
        if (aerial_flip(mode_)) {
            reason_ = "body IMU hard timeout; holding flip command";
            return last_valid_ ? last_ : Commands{};
        }
        if (learned_rollover_active()) {
            passive("rollover IMU timeout; BRAKE");
            return remember({});
        }
        crouch(s, now, "body IMU hard timeout");
    }

    if (!protective_ && learned_rollover_active()) {
        if (!inference_fault_.empty() || seconds(now - policy_at_) > config_.motor_hard_timeout) {
            passive(inference_fault_.empty() ? "rollover inference timeout; BRAKE"
                                            : "rollover inference fault; BRAKE: " + inference_fault_);
            return remember({});
        }
    }
    if (!protective_ && mode_uses_policy(mode_)) {
        if (!inference_fault_.empty()) {
            if (aerial_flip(mode_)) {
                reason_ = "flip inference fault; holding last command: " + inference_fault_;
                return last_valid_ ? last_ : Commands{};
            }
            crouch(s, now, inference_fault_);
        } else if (seconds(now - policy_at_) > config_.motor_hard_timeout) {
            if (aerial_flip(mode_)) {
                reason_ = "no timely flip policy result; holding last command";
                return last_valid_ ? last_ : Commands{};
            }
            crouch(s, now, "no timely policy result; hard timeout");
        }
    }
    return std::nullopt;
}

void Controller::check_walking_tilt(const RobotState &s, TimePoint now) {
    if (config_.walking_tilt_protection && !protective_ && walking_mode(mode_) && imu_fresh(s.imu, now) &&
        tilt_exceeds(s.imu, rollover_rad(40.F), rollover_rad(60.F))) {
        crouch(s, now, "walking tilt exceeded |roll| 40 deg or |pitch| 60 deg");
    }
}

void Controller::advance_recovery(const RobotState &s, TimePoint now) {
    if (!protective_ && mode_ == Mode::kWave && !wave_raised_ && wave_tick_ == 0U)
        finish_skill(s, now);
    if (!protective_ && mode_ == Mode::kSit && sit_exit_start_) {
        const float elapsed = policy_frame_ * kSkillControlDt - *sit_exit_start_;
        const auto &q = s.imu.six_axis_quaternion;
        float norm = 0.F;
        for (float v : q)
            norm += v * v;
        const float upright_z = norm > 1e-6F ? 1.F - 2.F * (q[1] * q[1] + q[2] * q[2]) / norm : -1.F;
        bool settled = std::isfinite(upright_z) && upright_z > std::cos(.10F);
        float angular_speed_sq = 0.F;
        for (float v : s.imu.angular_velocity)
            angular_speed_sq += v * v;
        settled = settled && angular_speed_sq < .25F;
        for (const auto &j : s.motors.joints)
            settled = settled && std::fabs(j.feedback.velocity_rad_s) < .8F;
        if (elapsed >= kSitRecoverySeconds && settled) {
            if (!sit_exit_stable_since_)
                sit_exit_stable_since_ = now;
            if (seconds(now - *sit_exit_stable_since_) >= .3) {
                finish_skill(s, now);
            }
        } else
            sit_exit_stable_since_.reset();
        if (mode_ == Mode::kSit && elapsed >= kSitRecoveryTimeoutSeconds) {
            pending_mode_.reset();
            crouch(s, now, "sit recovery did not settle; target mode cancelled");
        }
    }

}

bool Controller::learned_rollover_active() const {
    return mode_ == Mode::kRollover && rollover_step_ == 0;
}

Commands Controller::mode_commands(const RobotState &s, TimePoint now) {
    if (protective_) {
        double elapsed = seconds(now - transition_at_);
        bool final_sent = true;
        if (s.motors.transmissions_tracked) {
            elapsed = std::numeric_limits<double>::infinity();
            for (const auto &sent : s.motors.transmissions) {
                const bool current = sent.protective_crouch_id == protective_crouch_id_;
                elapsed = std::min(elapsed, current ? sent.protective_elapsed_sec : 0.0);
                final_sent = final_sent && current && sent.protective_active && sent.protective_final;
            }
        }
        if (elapsed >= config_.crouch_duration && final_sent) {
            passive("protective crouch complete; cause: " + reason_);
            return remember({});
        }
        auto commands = pose_commands(*config_.policy_adapter,
            interpolate(initial_, config_.crouch_pose, elapsed, config_.crouch_duration), false);
        for (auto &command : commands) {
            command.protective_crouch = true;
            command.protective_crouch_id = protective_crouch_id_;
            command.protective_crouch_final = elapsed >= config_.crouch_duration;
        }
        return remember(commands);
    }

    if (mode_ == Mode::kStand || mode_ == Mode::kCrouch) {
        const Joints pose = mode_ == Mode::kStand &&
                (pending_mode_ == Mode::kWave || pending_mode_ == Mode::kSit ||
                    pending_mode_ == Mode::kForwardJump || pending_mode_ == Mode::kDance)
            ? action_entry_target(*config_.policy_adapter, *pending_mode_, config_.sit_reference)
            : (mode_ == Mode::kStand ? kStandPose : config_.crouch_pose);
        const double elapsed = seconds(now - transition_at_);
        auto commands = pose_commands(*config_.policy_adapter,
            interpolate(initial_, pose, elapsed,
                mode_ == Mode::kStand ? config_.stand_duration : config_.crouch_pose_duration), false);
        if (rollover_crouch_entry_torque_) {
            const double blend_elapsed = seconds(now - rollover_torque_at_);
            if (blend_elapsed >= kRolloverTorqueRampSeconds) {
                rollover_crouch_entry_torque_.reset();
            } else {
                const float blend = smoothstep(blend_elapsed, kRolloverTorqueRampSeconds);
                for (std::size_t i = 0; i < commands.size(); ++i) {
                    commands[i].kp *= blend;
                    commands[i].kd *= blend;
                    commands[i].torque_nm = (1.F - blend) * (*rollover_crouch_entry_torque_)[i];
                }
            }
        }
        return remember(commands);
    }
    if (mode_ == Mode::kRollover && rollover_step_ > 0) {
        const double step_elapsed = std::clamp(seconds(now - rollover_step_at_), 0.0, kRolloverSegmentDuration);
        const double elapsed = (rollover_step_ - 1) * kRolloverSegmentDuration + step_elapsed;
        if (rollover_step_running_ && step_elapsed >= kRolloverSegmentDuration) {
            rollover_step_running_ = false;
            reason_ = "rollover step " + std::to_string(rollover_step_) + "/" +
                std::to_string(kRolloverSegmentCount) + " holding";
        }
        return remember(pose_commands(*config_.policy_adapter,
            rollover_target(initial_, config_.crouch_pose, elapsed), false));
    }
    if (mode_ != Mode::kPassive && mode_ != Mode::kCrouch && mode_ != Mode::kStand && target_valid_) {
        Joints commanded = target_;

        if (learned_rollover_active()) {
            auto torques = config_.policy_adapter->policy_torques(commanded, s, mode_);
            // Limit the initial torque and smooth the commands sent every control tick.
            const auto previous_at = rollover_torque_at_ == TimePoint{} ? transition_at_ : rollover_torque_at_;
            const double dt = std::clamp(seconds(now - previous_at), 0.0, .005);
            rollover_torque_at_ = now;
            const auto mix = static_cast<float>(-std::expm1(-dt / kRolloverTorqueFilterSeconds));
            const float ramp = smoothstep(seconds(now - transition_at_), kRolloverTorqueRampSeconds);
            for (std::size_t i = 0; i < kNumJoints; ++i) {
                const float previous = last_[i].torque_nm;
                torques[i] = previous + mix * (ramp * torques[i] - previous);
            }
            Commands commands{};
            for (std::size_t i = 0; i < kNumJoints; ++i) {
                commands[i].mode = MotorMode::kFoc;
                commands[i].torque_nm = torques[i];
            }
            return remember(commands);
        }
        if (mode_ == Mode::kWave || mode_ == Mode::kSit || mode_ == Mode::kDance) {
            Commands commands{};
            if (config_.smallcore_pd) {
                if (mode_ == Mode::kDance && policy_frame_ > 0) {
                    const float blend = std::clamp(seconds(now - policy_at_) / kDanceRampSeconds, 0.0, 1.0);
                    for (std::size_t i = 0; i < kNumJoints; ++i) {
                        commanded[i] = dance_from_[i] + blend * (target_[i] - dance_from_[i]);
                    }
                }
                const auto &spec = config_.policy_adapter->spec_for(mode_);
                const auto gains = config_.policy_adapter->policy_gains(mode_);
                for (std::size_t i = 0; i < kNumJoints; ++i) {
                    const auto index = spec.mapping[i];
                    commands[index].mode = MotorMode::kFoc;
                    commands[index].position_rad = commanded[index];
                    commands[index].kp = gains.kp[i];
                    commands[index].kd = gains.kd[i];
                    commands[index].local_pd = true;
                    commands[index].match_rpmsg_scan = mode_ == Mode::kDance;
                    commands[index].effort_limit = spec.effort_limit[i];
                    commands[index].velocity_limit = spec.velocity_limit;
                }
                return remember(commands);
            }
            const auto torques = config_.policy_adapter->policy_torques(commanded, s, mode_);
            for (std::size_t i = 0; i < kNumJoints; ++i) {
                commands[i].mode = MotorMode::kFoc;
                commands[i].torque_nm = torques[i];
            }
            return remember(commands);
        }
        Commands commands = pose_commands(*config_.policy_adapter, commanded, true, mode_, target_variant_);
        if (aerial_flip(mode_)) {
            // Keep the aerial motion tag while the jump uses position control.
            for (auto &command : commands)
                command.backflip_control = true;
        }
        return remember(commands);
    }
    if (learned_rollover_active())
        return remember({});
    return last_valid_ ? last_ : Commands{};
}

std::optional<PolicyRequest> Controller::prepare_policy(const RobotState &s, TimePoint now) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string reason;
    if ((!mode_uses_policy(mode_) && !learned_rollover_active()) ||
        protective_ || !imu_fresh(s.imu, now) || motor_health(s, now, reason) != Health::kFresh)
        return std::nullopt;
    check_walking_tilt(s, now);
    if (protective_)
        return std::nullopt;
    const auto command = policy_command(now);
    if (!policy_phase_ready(s, now))
        return std::nullopt;
    return prepare_mode_observation(s, command, now);
}

VelocityCommand Controller::policy_command(TimePoint now) {
    if (passive_after_exit_)
        return {};
    const bool producer_fresh = velocity_at_ != TimePoint{} && now >= velocity_at_ &&
        seconds(now - velocity_at_) <= config_.command_timeout;
    const bool apply_slew = velocity_source_ == VelocitySource::kManual ||
        velocity_source_ == VelocitySource::kPersonFollow;
    if (producer_fresh && apply_slew && walking_mode(mode_))
        return ramp_velocity(velocity_, now);
    // Restart from zero after a timeout or a handoff from navigation or AI.
    ramped_velocity_ = {};
    ramped_velocity_at_ = {};
    return producer_fresh && now < velocity_deadline_ ? velocity_ : VelocityCommand{};
}

bool Controller::policy_phase_ready(const RobotState &s, TimePoint now) {
    if (learned_rollover_active() && policy_frame_ >= kRolloverCrouchFirstFrame) {
        rollover_crouch_ready_frames_ =
            rollover_crouch_ready(s, config_.crouch_pose) ? rollover_crouch_ready_frames_ + 1 : 0;
        if (rollover_crouch_ready_frames_ >= kRolloverCrouchReadyFrames) {
            if (passive_after_exit_) {
                crouch(s, now, "user requested passive");
            } else {
                Joints entry_torque{};
                for (std::size_t i = 0; i < kNumJoints; ++i)
                    entry_torque[i] = last_[i].torque_nm;
                enter(Mode::kCrouch, s, now);
                rollover_crouch_entry_torque_ = entry_torque;
                rollover_torque_at_ = now;
                reason_ = "rollover complete; crouch";
            }
            return false;
        }
        if (policy_frame_ >= kRolloverCrouchDeadlineFrame) {
            passive("rollover did not reach a stable crouch entry; BRAKE");
            return false;
        }
    }
    if ((mode_ == Mode::kForwardJump && policy_frame_ >= kForwardJumpFrames) ||
        (mode_ == Mode::kDance && policy_frame_ >= kDanceFrames)) {
        finish_skill(s, now);
        return false;
    }
    return true;
}

PolicyRequest Controller::prepare_mode_observation(const RobotState &s, VelocityCommand command, TimePoint now) {
    const float reference_time = mode_ == Mode::kWave
        ? next_wave_tick(wave_tick_, wave_raised_) * kSkillControlDt : 0.F;
    auto observation = mode_ == Mode::kSit
        ? config_.policy_adapter->build_sit_observation(config_.sit_reference, s, previous_,
            (policy_frame_ + 1U) * kSkillControlDt, sit_exit_start_.value_or(std::numeric_limits<float>::infinity()))
        : config_.policy_adapter->build_observation(s, command, previous_, mode_, reference_time, {},
            policy_frame_, velocity_source_);
    if (mode_ == Mode::kSuperMimicRough) {
        // SuperMimic consumes five complete frames, unlike the term-major CTS export.
        update_history<5>(supermimic_history_, supermimic_history_initialized_, observation, HistoryOrder::kOldestFirst);
        observation.assign(supermimic_history_.begin(), supermimic_history_.end());
    } else if (mode_ == Mode::kTerrain) {
        update_history<5>(cts_history_, cts_history_initialized_, observation, HistoryOrder::kOldestFirst);
        const auto dims = config_.policy_adapter->observation_term_dimensions(mode_);
        std::vector<float> term_major;
        term_major.reserve(225);
        std::size_t offset = 0;
        for (const auto dimension : dims) {
            for (std::size_t frame_index = 0; frame_index < 5; ++frame_index) {
                term_major.insert(term_major.end(), cts_history_.begin() + frame_index * 45 + offset,
                    cts_history_.begin() + frame_index * 45 + offset + dimension);
            }
            offset += dimension;
        }
        observation = std::move(term_major);
    }
    const auto request_frame = policy_frame_;
    // Finite/reference motions advance only when an action is accepted.
    if (mode_ != Mode::kWave && mode_ != Mode::kSit && mode_ != Mode::kForwardJump &&
        mode_ != Mode::kRollover && mode_ != Mode::kDance) {
        ++policy_frame_;
    }
    return PolicyRequest{mode_, std::move(observation), s, request_frame, generation_, now};
}
void Controller::complete_policy(const PolicyRequest &request, const Action &action, TimePoint now) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ != request.mode || protective_ || request.generation != generation_)
        return;
    try {
        if (now < request.sampled_at || seconds(now - request.sampled_at) > config_.motor_soft_timeout) {
            throw std::runtime_error("policy result arrived too late");
        }
        Action accepted_action = action;
        const std::size_t variant_index = 0;
        const auto &spec = config_.policy_adapter->variant(request.mode, variant_index);
        for (auto &value : accepted_action) {
            if (!std::isfinite(value))
                throw std::invalid_argument("non-finite policy action");
            const float clip = spec.last_action_clip > 0    ? spec.last_action_clip
                : spec.loaded.exec_cfg.clip_actions.empty() ? 0.F
                                                            : spec.loaded.exec_cfg.clip_actions.front();
            if (clip > 0)
                value = std::clamp(value, -clip, clip);
        }
        const bool local_dance = request.mode == Mode::kDance && config_.smallcore_pd;
        Action command_action = accepted_action;
        if (local_dance && target_valid_ && request.policy_frame > 0U) {
            // Cancel alternating 25 Hz corrections at 50 Hz. Keep the reference and policy history intact.
            for (std::size_t i = 0; i < kNumJoints; ++i) {
                command_action[i] = .5F * (accepted_action[i] + previous_[i]);
            }
        }
        const float reference_time = request.mode == Mode::kWave
            ? next_wave_tick(wave_tick_, wave_raised_) * kSkillControlDt
            : request.mode == Mode::kDance ? request.policy_frame * kSkillControlDt : 0.F;
        const auto target = request.mode == Mode::kSit
            ? config_.policy_adapter->sit_hardware_targets(config_.sit_reference, accepted_action,
                (request.policy_frame + 1U) * kSkillControlDt,
                sit_exit_start_.value_or(std::numeric_limits<float>::infinity()))
            : config_.policy_adapter->action_to_hardware_targets(
                command_action, request.mode, reference_time, {}, variant_index);
        if (local_dance) {
            // A new result can arrive mid-ramp. Start at the last command, not the previous goal.
            for (std::size_t i = 0; i < kNumJoints; ++i) {
                dance_from_[i] = last_valid_ ? last_[i].position_rad : target_[i];
            }
        }
        target_ = target;
        target_variant_ = variant_index;
        previous_previous_ = previous_;
        previous_ = accepted_action;
        target_valid_ = true;
        policy_at_ = now;

        if (request.mode == Mode::kWave)
            wave_tick_ = next_wave_tick(wave_tick_, wave_raised_);
        if (request.mode == Mode::kWave || request.mode == Mode::kSit || request.mode == Mode::kForwardJump ||
            request.mode == Mode::kRollover || request.mode == Mode::kDance) {
            policy_frame_ = std::max(policy_frame_, request.policy_frame + 1U);
        }
    } catch (const std::exception &error) {
        inference_fault_ = error.what();
        target_valid_ = false;
    }
}
void Controller::fail_policy(const PolicyRequest &request, const std::string &reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ == request.mode && request.generation == generation_) {
        inference_fault_ = reason;
        target_valid_ = false;
    }
}

bool Controller::settled(const RobotState &s, TimePoint now) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (protective_ || pending_mode_ || passive_after_exit_ || stale_hold_ || pose_a_recovery_ ||
        s.motors.startup_pose_invalid || !imu_fresh(s.imu, now))
        return false;
    if (mode_ != Mode::kPassive && mode_ != Mode::kStand && mode_ != Mode::kCrouch)
        return false;
    const double elapsed = seconds(now - transition_at_);
    if ((mode_ == Mode::kStand && elapsed < config_.stand_duration) ||
        (mode_ == Mode::kCrouch && elapsed < config_.crouch_pose_duration))
        return false;
    std::string reason;
    if (motor_health(s, now, reason) != Health::kFresh)
        return false;
    float angular_speed_sq = 0.F;
    for (float v : s.imu.angular_velocity)
        angular_speed_sq += v * v;
    // Require low body and joint rates even in passive mode (external motion).
    return angular_speed_sq < .01F &&
        std::all_of(s.motors.joints.begin(), s.motors.joints.end(),
            [](const auto &j) { return std::fabs(j.feedback.velocity_rad_s) < .2F; });
}

ControllerStatus Controller::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {mode_, protective_, reason_, rollover_step_, rollover_step_running_, kRolloverSegmentCount};
}
} // namespace go2
