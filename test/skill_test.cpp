/*
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include "controller.hpp"
#include "policy_adapter.hpp"
#include "support.hpp"
#include <filesystem>  // NOLINT(build/c++17)
#include <iostream>

using go2::Mode;
namespace {
void start(go2::Controller &c, Mode mode) {
    assert(c.set_mode(mode, fresh(1), at(1)).accepted);
    assert(c.status().mode == Mode::kStand);
    assert(!c.prepare_policy(fresh(1.5), at(1.5)));
    c.tick(fresh(1.5), at(1.5));
    c.tick(fresh(2.01), at(2.01));
    assert(c.status().mode == mode);
}
void frame(go2::Controller &c, double time, bool tilted = false) {
    auto s = fresh(time);
    if (tilted)
        s.imu.six_axis_quaternion = {.70710678F, 0, .70710678F, 0};
    auto r = c.prepare_policy(s, at(time));
    assert(r);
    c.complete_policy(*r, {}, at(time));
    c.tick(s, at(time));
}
} // namespace
int main() {
    go2::ControllerConfig config = test_controller_config();
    // Both transports must preserve the policy's joint mapping and actuator limits.
    for (auto mode : {Mode::kWave, Mode::kSit, Mode::kDance}) {
        for (bool smallcore : {false, true}) {
            auto transport_config = config;
            transport_config.smallcore_pd = smallcore;
            go2::Controller c(transport_config);
            start(c, mode);
            auto state = fresh(2.02);
            auto request = c.prepare_policy(state, at(2.02));
            assert(request);
            go2::Action action{};
            action[0] = .25F;
            c.complete_policy(*request, action, at(2.02));
            const auto commands = c.tick(state, at(2.02));
            const auto &spec = config.policy_adapter->spec_for(mode);
            const auto gains = config.policy_adapter->policy_gains(mode);
            if (mode == Mode::kDance) {
                const auto target = config.policy_adapter->action_to_hardware_targets(action, mode, 0.F);
                const auto torque = config.policy_adapter->policy_torques(target, state, mode);
                const auto entry = config.policy_adapter->action_to_hardware_targets({}, mode, 0.F);
                const auto middle = c.tick(fresh(2.026), at(2.026));
                const auto settled = c.tick(fresh(2.032), at(2.032));
                assert(spec.velocity_limit == 30.F);
                for (std::size_t i = 0; i < go2::kNumJoints; ++i) {
                    if (smallcore) {
                        near(commands[i].position_rad, entry[i]);
                        near(middle[i].position_rad, .5F * (entry[i] + target[i]));
                        near(settled[i].position_rad, target[i]);
                        near(commands[i].velocity_rad_s, 0.F);
                    } else {
                        near(commands[i].torque_nm, torque[i]);
                    }
                }
            }
            for (std::size_t i = 0; i < go2::kNumJoints; ++i) {
                const auto &command = commands[spec.mapping[i]];
                assert(command.mode == go2::MotorMode::kFoc);
                assert(command.local_pd == smallcore);
                assert(command.match_rpmsg_scan == (smallcore && mode == Mode::kDance));
                if (smallcore) {
                    assert(command.kp == gains.kp[i] && command.kd == gains.kd[i]);
                    assert(command.effort_limit == spec.effort_limit[i]);
                    assert(command.velocity_limit == spec.velocity_limit);
                    assert(command.torque_nm == 0);
                } else {
                    assert(command.kp == 0 && command.kd == 0);
                }
            }
        }
    }
    // A replacement result must not jump to the unissued end of the previous ramp.
    {
        auto small = config;
        small.smallcore_pd = true;
        go2::Controller c(small);
        start(c, Mode::kDance);
        go2::Action action{};
        action[0] = .5F;
        auto state = fresh(2.02);
        const auto first = c.prepare_policy(state, at(2.02));
        assert(first);
        c.complete_policy(*first, action, at(2.02));
        const auto partial = c.tick(fresh(2.025), at(2.025));
        state = fresh(2.026);
        action[0] = -.5F;
        const auto second = c.prepare_policy(state, at(2.026));
        assert(second);
        c.complete_policy(*second, action, at(2.026));
        const auto replaced = c.tick(state, at(2.026));
        const auto settled = c.tick(fresh(2.039), at(2.039));
        // Opposite residuals cancel, but the reference still advances to frame one.
        const auto target = config.policy_adapter->action_to_hardware_targets({}, Mode::kDance, .02F);
        for (std::size_t i = 0; i < go2::kNumJoints; ++i) {
            near(replaced[i].position_rad, partial[i].position_rad);
            near(settled[i].position_rad, target[i]);
        }
        const auto third = c.prepare_policy(fresh(2.046), at(2.046));
        assert(third);
        const auto offset = config.policy_adapter->observation_term_offset(Mode::kDance, "last_action");
        near(third->observation.at(offset), action[0]);
        c.complete_policy(*third, action, at(2.046));
        const auto held = c.tick(fresh(2.059), at(2.059));
        const auto expected = config.policy_adapter->action_to_hardware_targets(action, Mode::kDance, .04F);
        for (std::size_t i = 0; i < go2::kNumJoints; ++i) {
            near(held[i].position_rad, expected[i]);
        }
    }
    // Accepted actions own the wave clock. Rejected work must not skip a reference frame.
    {
        go2::Controller c(config);
        start(c, Mode::kWave);
        const auto old = *c.prepare_policy(fresh(2.02), at(2.02));
        const auto same = *c.prepare_policy(fresh(2.02), at(2.02));
        assert(old.policy_frame == same.policy_frame && old.observation == same.observation);
        c.complete_policy(old, {}, at(2.02));
        c.tick(fresh(2.02), at(2.02));
        for (unsigned i = 1; i < 700; ++i) frame(c, 2.02 + i * .02);
        assert(c.status().mode == Mode::kWave);
        const double time = 16.02;
        const auto pending = *c.prepare_policy(fresh(time), at(time));
        assert(c.set_mode(Mode::kTerrain, fresh(time), at(time)).accepted);
        const auto exiting = *c.prepare_policy(fresh(time), at(time));
        assert(exiting.generation != pending.generation);
        c.complete_policy(pending, {}, at(time));
        assert(c.prepare_policy(fresh(time), at(time))->policy_frame == exiting.policy_frame);
        unsigned count = 0;
        while (c.status().mode == Mode::kWave && count < 300) {
            frame(c, time + count * .02);
            ++count;
        }
        assert(count > 1 && count < 300 && c.status().mode == Mode::kStand);
        c.tick(fresh(24), at(24));
        assert(c.status().mode == Mode::kTerrain);
    }
    // Lowering during the lift finishes a smooth segment; selecting wave again resumes it.
    {
        go2::Controller c(config);
        start(c, Mode::kWave);
        for (unsigned i = 0; i < 20; ++i) frame(c, 2.02 + i * .02);
        assert(c.set_mode(Mode::kStand, fresh(2.42), at(2.42)).accepted);
        frame(c, 2.42);
        assert(c.set_mode(Mode::kWave, fresh(2.44), at(2.44)).accepted);
        for (unsigned i = 0; i < 400; ++i) frame(c, 2.44 + i * .02);
        assert(c.status().mode == Mode::kWave);
    }
    if (std::filesystem::is_regular_file(std::filesystem::path(GO2_TEST_MODEL_DIR) / "go2_dance.onnx")) {
        go2::Controller c(config);
        start(c, Mode::kDance);
        const auto& spec = config.policy_adapter->spec_for(Mode::kDance);
        for (std::uint64_t n = 0; n < go2::kDanceFrames; ++n) {
            const auto time = at(2.02 + n * .02);
            const auto state = fresh(2.02 + n * .02);
            const auto request = c.prepare_policy(state, time);
            assert(request && request->policy_frame == n && request->observation.size() == 69U);
            c.complete_policy(*request, {}, time);
            const auto commands = c.tick(state, time);
            for (std::size_t i = 0; i < go2::kNumJoints; ++i) {
                assert(commands[spec.mapping[i]].mode == go2::MotorMode::kFoc);
                assert(std::fabs(commands[spec.mapping[i]].torque_nm) <= spec.effort_limit[i]);
            }
        }
        assert(!c.prepare_policy(fresh(24.02), at(24.02)));
        assert(c.status().mode == Mode::kStand);
    }
    // A queued switch cannot interrupt the jump's 120 accepted control frames.
    {
        go2::Controller c(config);
        start(c, Mode::kForwardJump);
        for (unsigned n = 0; n < 120; ++n) {
            double t = 2.02 + n * .02;
            if (n == 10)
                assert(c.set_mode(Mode::kTerrain, fresh(t), at(t)).accepted);
            if (n == 60)
                assert(c.set_mode(Mode::kSit, fresh(t), at(t)).accepted);
            frame(c, t);
            assert(c.status().mode == Mode::kForwardJump);
        }
        assert(!c.prepare_policy(fresh(4.43), at(4.43)));
        assert(c.status().mode == Mode::kStand);
        c.tick(fresh(5.44), at(5.44));
        assert(c.status().mode == Mode::kSit);
        auto r = c.prepare_policy(fresh(5.45), at(5.45));
        assert(r && r->policy_frame == 0 && r->observation.size() == 56);
    }
    // Different normal destinations all wait for the sitting policy to rise.
    for (auto destination :
        {Mode::kTerrain, Mode::kForwardJump, Mode::kStand, Mode::kCrouch}) {
        go2::Controller c(config);
        start(c, Mode::kSit);
        for (unsigned n = 0; n < 200; ++n)
            frame(c, 2.02 + n * .02);
        assert(c.status().mode == Mode::kSit); // No automatic four-second stand.
        auto old = c.prepare_policy(fresh(6.02), at(6.02));
        assert(old);
        auto supine = fresh(6.02);
        supine.imu.quaternion = {0.F, 1.F, 0.F, 0.F};
        assert(!c.set_mode(Mode::kRollover, supine, at(6.02)).accepted);
        assert(c.set_mode(destination, fresh(6.02), at(6.02)).accepted);
        c.complete_policy(*old, {}, at(6.02));
        auto first = c.prepare_policy(fresh(6.02), at(6.02));
        assert(first && first->generation != old->generation && first->policy_frame == 200);
        assert(first->observation[55] < .001F);
        for (unsigned n = 0; n < 169; ++n) {
            frame(c, 6.02 + n * .02);
            assert(c.status().mode == Mode::kSit);
        }
        for (unsigned n = 169; n < 195 && c.status().mode == Mode::kSit; ++n)
            frame(c, 6.02 + n * .02);
        if (destination == Mode::kCrouch) {
            assert(c.status().mode == destination);
        } else {
            assert(c.status().mode == Mode::kStand);
            c.tick(fresh(11.2), at(11.2));
            assert(c.status().mode == destination);
        }
    }
    // Repeated selection replaces the destination without restarting recovery.
    {
        go2::Controller c(config);
        start(c, Mode::kSit);
        for (unsigned n = 0; n < 100; ++n)
            frame(c, 2.02 + n * .02);
        assert(c.set_mode(Mode::kTerrain, fresh(4.02), at(4.02)).accepted);
        for (unsigned n = 0; n < 50; ++n)
            frame(c, 4.02 + n * .02);
        auto before = c.prepare_policy(fresh(5.02), at(5.02));
        assert(before);
        assert(c.set_mode(Mode::kTerrain, fresh(5.02), at(5.02)).accepted);
        auto after = c.prepare_policy(fresh(5.02), at(5.02));
        assert(after);
        near(before->observation[55], after->observation[55]);
        assert(after->observation[55] > .1F && before->generation == after->generation);
        for (unsigned n = 50; n < 195 && c.status().mode == Mode::kSit; ++n)
            frame(c, 4.02 + n * .02);
        assert(c.status().mode == Mode::kStand);
        c.tick(fresh(9.2), at(9.2));
        assert(c.status().mode == Mode::kTerrain);
    }
    // Failed recovery must not start the requested running model.
    {
        go2::Controller c(config);
        start(c, Mode::kSit);
        frame(c, 2.02);
        assert(c.set_mode(Mode::kTerrain, fresh(2.04), at(2.04)).accepted);
        for (unsigned n = 0; n < 405 && !c.status().protective_crouch; ++n)
            frame(c, 2.04 + n * .02, true);
        assert(c.status().protective_crouch);
        assert(c.status().reason.find("target mode cancelled") != std::string::npos);
        c.tick(fresh(11.2), at(11.2));
        assert(c.status().mode == Mode::kPassive);
    }
    // Exit during descent finishes sitting before starting the learned recovery.
    {
        go2::Controller c(config);
        start(c, Mode::kSit);
        frame(c, 2.02);
        assert(c.set_mode(Mode::kTerrain, fresh(2.04), at(2.04)).accepted);
        for (unsigned n = 0; n < 268; ++n) {
            frame(c, 2.04 + n * .02);
            assert(c.status().mode == Mode::kSit);
        }
        for (unsigned n = 268; n < 295 && c.status().mode == Mode::kSit; ++n)
            frame(c, 2.04 + n * .02);
        assert(c.status().mode == Mode::kStand);
        c.tick(fresh(9.1), at(9.1));
        assert(c.status().mode == Mode::kTerrain);
    }
    // Normal sleep finishes existing sitting/jump recovery, then crouches and brakes.
    for (auto mode : {Mode::kSit, Mode::kForwardJump, Mode::kWave}) {
        go2::Controller c(config);
        start(c, mode);
        frame(c, 2.02);
        assert(c.set_mode(Mode::kPassive, fresh(2.04), at(2.04), true).accepted);
        assert(c.status().mode == mode && !c.status().protective_crouch);
        double time = 2.04;
        for (unsigned n = 0; n < 500 && c.status().mode == mode; ++n, time += .02) {
            if (n == 10)
                assert(c.set_mode(Mode::kPassive, fresh(time), at(time), true).accepted);
            if (auto r = c.prepare_policy(fresh(time), at(time)))
                c.complete_policy(*r, {}, at(time));
            c.tick(fresh(time), at(time));
        }
        assert(c.status().protective_crouch);
        brake(c.tick(fresh(time + 1.01), at(time + 1.01)));
        assert(c.status().mode == Mode::kPassive);
    }
    // Passive and hard motor faults retain priority over both skill exits.
    for (auto mode : {Mode::kSit, Mode::kForwardJump, Mode::kWave}) {
        go2::Controller c(config);
        start(c, mode);
        frame(c, 2.02);
        c.set_mode(Mode::kTerrain, fresh(2.04), at(2.04));
        assert(c.set_mode(Mode::kPassive, fresh(2.05), at(2.05)).accepted);
        assert(c.status().protective_crouch);
        c.tick(fresh(3.1), at(3.1));
        assert(c.status().mode == Mode::kPassive);
        go2::Controller fault(config);
        start(fault, mode);
        frame(fault, 2.02);
        auto bad = fresh(2.04);
        bad.motors.joints[0].feedback.error = 1;
        assert(fault.tick(bad, at(2.04))[0].protective_crouch);
        assert(fault.status().protective_crouch);
        brake(fault.tick(bad, at(3.05)));
        assert(fault.status().mode == Mode::kPassive);
    }
    std::cout << "PASS: skill transitions, exits, recovery timeouts\n";
}
