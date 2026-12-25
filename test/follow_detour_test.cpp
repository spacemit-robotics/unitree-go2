// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "follow_detour.hpp"
#include <cassert>
#include <string_view>

using go2::follow::Detour;
using go2::follow::FrontDepth;
using go2::follow::Motion;

int main() {
    FrontDepth view;
    Detour route;
    const Motion straight{1.0, 0, 0};
    const auto command = [&](Motion v, bool frame = true, bool matched = true) {
        return route.apply(view, v, 2.0, 0.18, 0.04, frame, matched);
    };
    assert(command(straight).forward == 0);
    assert(std::string_view(route.state) == "unknown");
    route = {};
    // Visible floor and isolated outliers, then an upright object with vertical support.
    for (int i = 0; i < 12; ++i) {
        for (double slope : {-0.4, 0.0, 0.4}) {
            view.observe(slope, 0.25, 1.5, slope, -0.32);
        }
        view.observe(0, 0.2, 1.0, 0, -0.16);
    }
    view.observe(0, 0.1, 0.8, 0, 0.1);
    assert(view.obstacles.empty());
    view.obstacles = {{1.2, 0.85}, {1.2, -0.85}, {2.8, 0}};
    const auto clear = command({0.91, -0.12, 0.15});
    assert(clear.forward == 0.91 && clear.lateral == -0.12 && clear.turn == 0.15);
    // A sudden drop to 1.02 m leaves a 2 cm gap while the previous command
    // still carries the robot towards an obstacle 12 cm beyond the front disc.
    FrontDepth braking_view = view;
    braking_view.obstacles = {{0.60, 0.0}};
    Detour braking;
    braking.last = {0.87, 0, 0};
    for (bool fresh : {true, false}) {
        const auto stopped = braking.apply(braking_view, {0.8, 0, 0}, 0.02, 0.18, 0.04, fresh, true);
        assert(stopped.forward == 0 && braking.hit_distance > 0.02);
    }
    const auto turning = route.apply(view, {0, 0.04, 0.65}, 0.0, 0.18, 0.04, true, true);
    assert(turning.forward == 0 && turning.lateral == 0.04 && turning.turn == 0.65);
    view.obstacles.clear();
    for (int sign : {-1, 1}) {
        const auto limited = command({1.5, 0, sign * 2.5});
        assert(limited.forward == 1.2 && limited.turn == sign * 2.0);
        assert(route.last.forward == limited.forward && route.last.turn == limited.turn);
        // Clipping yaw alone would widen the arc into the obstacle.
        FrontDepth tight;
        tight.rays = {20, 20, 20};
        tight.obstacles = {{0.63, -sign * 0.10}};
        Detour bend;
        bend.side = sign;
        Motion arc;
        assert(bend.collision(tight, {0.48, 0, sign * 1.0}, 1.95, 0.18) >= 0);
        assert(bend.curve(tight, straight, 1.95, 0.18, arc));
        assert(bend.collision(tight, arc, 1.95, 0.18) < 0);
        // At 63 cm the full-speed turn would collide. A slower approach can take the same radius.
        assert(bend.collision(tight, {0.48, 0, sign * 1.30}, 1.95, 0.18) >= 0);
        assert(bend.curve(tight, {0.24, 0, 0}, 1.95, 0.18, arc));
        assert(std::abs(arc.forward - 0.24) < 1e-6 && std::abs(arc.turn - sign * 0.65) < 1e-6);
        assert(bend.collision(tight, arc, 1.95, 0.18) < 0);
        // With more clearance the full turn fits, but clipping only yaw would hit the obstacle.
        tight.obstacles = {{0.64, -sign * 0.10}};
        assert(bend.collision(tight, {0.48, 0, sign * 1.0}, 1.95, 0.18) >= 0);
        assert(bend.curve(tight, straight, 1.95, 0.18, arc));
        assert(std::abs(arc.forward - 0.48) < 1e-6 && std::abs(arc.turn - sign * 1.30) < 1e-6);
        assert(bend.collision(tight, arc, 1.95, 0.18) < 0);
        tight.obstacles = {{0.48, sign * 0.01}};
        bend.last = {0.005, 0, sign * 1.0};
        const auto hit = bend.collision(tight, bend.last, 1.95, 0.18);
        assert(hit > 0 && hit < 0.001);
    }
    route = {};
    for (double z : {-0.12, -0.08, 0.01, 0.07}) {
        view.observe(0, 0.1, 1.27, 0, z);
    }
    assert(view.obstacles.size() == 1);
    route = {};
    view.obstacles.push_back({1.22, -0.42});
    auto v = command(straight);
    assert(v.forward > 0 && v.forward <= 0.95 && v.lateral == 0 && v.turn > 0 && v.turn <= 0.1201);
    assert(route.side == 1);
    view.obstacles.pop_back();
    for (int i = 0; i < 4; ++i) {
        v = command({0.7, 0, -0.03});
        assert(route.side == 1 && v.lateral == 0 && v.turn > 0);
    }
    view.obstacles.clear();
    for (int i = 0; i < 4; ++i) {
        command(straight, false);
    }
    assert(route.side == 1);
    for (int i = 0; i < 3; ++i) {
        v = command(straight);
    }
    assert(route.side == 0 && v.lateral == 0);
    view.obstacles = {{1.3, 0}, {1.3, 0.4}};
    v = command(straight);
    assert(v.forward > 0 && v.turn < 0 && v.lateral == 0);
    route = {};
    view.rays[0] = 0;
    v = command(straight);
    assert(route.side != -1 && v.turn >= 0.0 && v.lateral >= 0.0);
    route = {};
    view.rays[0] = view.rays[2] = 0;
    v = command(straight);
    assert(v.lateral == 0 && v.turn == 0 && route.side == 0);
    view.rays[0] = view.rays[2] = 20;
    v = command(straight, true, false);
    assert(v.lateral == 0 && v.turn == 0 && route.side == 0);
    // Both sides occupied, then the near stop boundary.
    for (int i = -10; i <= 10; ++i) {
        view.obstacles.push_back({1.2, i * 0.1});
    }
    v = command(straight);
    assert(v.forward < 0.6 && v.lateral == 0 && v.turn == 0);
    view.obstacles.push_back({0.6, 0});
    v = command(straight);
    assert(v.forward == 0 && v.lateral == 0 && v.turn == 0);
    assert(std::string_view(route.state) == "blocked");

    // The two 30 cm discs allow a 38 cm offset. The boundary itself is blocked.
    static_assert(Detour::kRadius == 0.30);
    route = {};
    view.obstacles = {{1.0, 0.38}};
    v = command(straight);
    assert(route.hit_distance < 0 && v.forward == straight.forward && v.turn == 0);
    view.obstacles = {{0.18, 0.30}};
    assert(Detour::occupied(view, 0, 0, 0, 0.18));
    view.obstacles = {{0.18, 0.301}};
    assert(!Detour::occupied(view, 0, 0, 0, 0.18));
    view.obstacles = {{1.0, 0.23}};
    v = command(straight);
    assert(route.hit_distance > 0.0 && v.turn < 0 && v.lateral == 0.0);
    for (int sign : {-1, 1}) {
        route = {};
        view.obstacles = {{1.1, 0.0}, {1.1, -sign * 0.5}};
        v = command({0.7, 0, sign * 0.30});
        assert(v.forward > 0 && v.lateral * sign >= 0 && v.turn * sign > 0);
        assert(std::abs(v.turn) <= 0.12001 && std::abs(v.lateral) <= 0.03601);

        // A blocked approach can still pivot toward a visible target.
        view.obstacles = {{0.50, 0.0}};
        v = command({0.65, 0.1, sign * 1.2});
        assert(std::string_view(route.state) == "pivot");
        assert(v.forward == 0 && v.lateral == 0 && v.turn * sign > 0 && std::abs(v.turn) <= 0.85);
        v = command({0.65, 0.1, sign * 1.2}, true, false);
        assert(v.forward == 0 && v.lateral == 0 && v.turn == 0);
        view.rays[1 + sign] = 0;
        v = command({0.65, 0.1, sign * 1.2});
        assert(v.forward == 0 && v.lateral == 0 && v.turn == 0);
        view.rays[1 + sign] = 20;

        // In-place rotation does not project forward even with a distant target.
        route = {};
        v = command({0, 0, sign * 1.1});
        assert(v.forward == 0 && v.lateral == 0 && v.turn == sign * 1.1);
        // The initial pose fits, but the front disc hits this point during rotation.
        view.obstacles = {{0.43, sign * 0.18}};
        assert(!Detour::occupied(view, 0, 0, 0, 0.18));
        assert(!Detour::turn_clear(view, 0, sign * 0.85, 0.18));
        v = command({0.6, 0, sign * 1.1});
        assert(v.forward == 0 && v.lateral == 0 && v.turn == 0);
        assert(std::string_view(route.state) == "blocked");
    }

    // A centered target and 6-15 cm of forward travel used to leave all axes zero.
    view = {};
    for (int i = -9; i <= 9; ++i) {
        const double y = i * 0.10 + 0.05;
        const double slope = y / (1.05 - 0.28);
        for (int j = 0; j < 10; ++j) {
            view.observe(slope, 0.1, 2.0, y + 0.95 * slope, -0.28);
        }
    }
    for (int sign : {-1, 1}) {
        route = {};
        view.obstacles = {{0.54, 0.0}, {0.55, -sign * 0.34}};
        v = command(straight);
        assert(route.hit_distance > 0.0 && route.hit_distance <= 0.15);
        assert(route.stepping && route.side == sign);
        assert(v.forward == 0 && v.turn == 0 && v.lateral * sign > 0);
        assert((sign > 0 ? route.left_shift : route.right_shift) >= Detour::kRadius);
        view.obstacles = {{0.49, 0}};
        for (int i = 0; i < 10; ++i) {
            v = command({0.036, 0, -sign * 0.13});
            assert(v.forward == 0 && v.turn == 0 && v.lateral * sign > 0 && std::abs(v.lateral) <= 0.26);
        }
        // The next frame permits an arc. Leave the sidestep immediately.
        Detour opening = route;
        view.obstacles = {{1.3, 0}, {1.25, -sign * 0.55}};
        v = opening.apply(view, straight, 2.0, 0.18, 0.04, true, true);
        assert(!opening.stepping && v.forward > 0 && v.turn * sign > 0 && std::abs(v.lateral) < 0.26);
        // The person is still behind the corner. Go past it before turning back.
        view.obstacles = {{0.85, -sign * 0.48}};
        v = command({0.036, 0, -sign * 0.55});
        assert(std::string_view(route.state) == "pass");
        assert(v.forward > 0 && std::abs(v.lateral) < 0.26 && v.turn == 0);
        view.obstacles.clear();
        for (int i = 0; i < 3; ++i) {
            v = command({0.15, 0, -sign * 0.25});
        }
        assert(route.side == sign && route.corner_remaining > 0.55 && v.turn == 0);
        for (int i = 0; i < 44 && route.side; ++i) {
            v = command({0.15, 0, -sign * 0.25});
        }
        assert(route.side == 0 && route.shifted == 0 && v.turn * sign < 0);
    }

    // Start a curve before the old 1.55 m horizon, then ignore a brief
    // change in the target heading until three clear exposures have arrived.
    for (int sign : {-1, 1}) {
        route = {};
        view.obstacles = {{2.25, 0.0}, {1.75, -sign * 0.40}};
        v = command(straight);
        assert(route.hit_distance > 1.55 && v.turn * sign > 0 && v.forward > 0);
        view.obstacles = {{0.85, -sign * 0.31}};
        v = command({0.7, 0, -sign * 1.04});
        assert(std::string_view(route.state) == "pass" && v.forward > 0 && v.turn * sign >= 0);
        view.obstacles.clear();
        for (int i = 0; i < 2; ++i) {
            v = command({0.7, 0, -sign * 1.04});
            assert(route.side == sign && v.turn * sign >= 0);
        }
        v = command({0.7, 0, -sign * 1.04});
        assert(route.side == sign && v.turn == 0);
        bool arcing = false;
        for (int i = 0; i < 50 && route.side; ++i) {
            v = command({0.7, 0, -sign * 1.04});
            if (std::string_view(route.state) == "return_arc") {
                assert(v.forward >= 0.7 && v.turn * sign < 0 && v.lateral == 0);
                arcing = true;
            }
        }
        assert(arcing && route.side == 0 && v.turn * sign < 0);

        // Re-lock with a close inside corner and a target near the image edge.
        // A checked tangent takes precedence over a pivot or a pure side step.
        route = {};
        view.obstacles = {{0.656, -sign * 0.469}};
        v = command({0.25, 0, -sign * 1.4});
        assert(route.side == sign && v.forward > 0 && v.turn == 0 && v.lateral == 0);
        for (int i = 0; i < 10; ++i) {
            v = command({0.25, 0, -sign * 1.4});
        }
        assert(v.forward >= 0.65 && v.turn == 0 && v.lateral == 0);
        const double remaining = route.corner_remaining;
        view.obstacles.clear();
        for (int i = 0; i < 4; ++i) {
            v = command({0, 0, 0});
        }
        assert(route.side == sign && route.corner_remaining >= remaining - 0.03);
        assert(v.forward == 0 && v.turn == 0 && v.lateral == 0);
        v = command({0.2, 0, -sign * 1.4}, true, false);
        assert(v.forward <= 0.2);
        view.obstacles = {{0.40, 0.0}};
        v = command({0.25, 0, -sign * 1.4});
        assert(v.forward == 0 && v.lateral == 0 && v.turn == 0);

        // A corner in the old margin allows a bounded turn away, never
        // through the hard boundary or into an unknown side.
        route = {};
        view.obstacles = {{0.46, -sign * 0.13}};
        v = command(straight);
        assert(v.forward == 0 && v.lateral == 0 && v.turn * sign > 0);
        assert(Detour::turn_clear(view, 0, sign * 0.5, 0.18));
        assert(command(straight, true, false).turn == 0);
        for (int i = 0; i < 25; ++i) {
            command(straight);
        }
        assert(route.escape_angle <= 0.32 && route.last.turn == 0);
        route = {};
        view.rays[1 + sign] = 0;
        v = command(straight);
        assert(v.turn == 0 && v.forward == 0 && v.lateral == 0);
        view.rays[1 + sign] = 20;
        view.obstacles.push_back({0.46, sign * 0.13});
        v = command(straight);
        assert(v.turn == 0);
        view.obstacles = {{0.40, -sign * 0.08}};
        v = command(straight);
        assert(v.forward == 0 && v.turn == 0 && v.lateral == 0);
        route = {};
        view.obstacles = {{0.73, 0.0}, {0.75, -sign * 0.53}};
        v = command(straight);
        assert(v.forward > 0 && v.turn * sign > 0 && v.lateral * sign > 0 && std::abs(v.lateral) <= 0.0361);
        route = {};
        view.obstacles = {{0.90, 0.0}, {0.92, -sign * 0.53}};
        v = command(straight);
        assert(v.forward > 0 && v.turn * sign > 0 && v.lateral == 0);
    }

    // At the old sidestep threshold the shortest viable arc can already
    // make forward progress, even with a centered person and both exits open.
    for (int sign : {-1, 1}) {
        route = {};
        view.obstacles = {{0.80, 0.0}, {0.80, -sign * 0.36}};
        v = command(straight);
        assert(route.hit_distance < 0.45 && v.forward > 0.0 && v.turn * sign > 0);
        assert(!route.stepping && std::abs(v.lateral) < 0.26);
        route = {};
        view.obstacles = {{1.45, 0.0}, {1.45, -sign * 0.55}};
        v = command(straight);
        assert(v.forward > 0.0 && v.turn * sign > 0 && v.lateral == 0);
    }

    route = {};
    view.obstacles = {{0.54, 0.025}};
    assert(command(straight).lateral < 0 && route.right_shift > 0 && route.left_shift == 0);
    // An obstacle across the lateral sweep cancels the step, even with a clear exit.
    view.obstacles = {{0.54, 0}, {0.37, -0.31}, {0.37, 0.31}};
    v = command(straight);
    assert(v.lateral == 0 && v.forward == 0 && v.turn == 0);
    route = {};
    view.obstacles = {{0.54, 0}};
    for (int i = -9; i <= 9; ++i) {
        view.obstacles.push_back({0.54, i * 0.10});
    }
    v = command(straight);
    assert(v.lateral == 0 && v.forward == 0 && v.turn == 0);
    view.obstacles = {{0.54, 0}};
    assert(command(straight, true, false).lateral == 0);
    assert(route.apply(view, straight, 0.15, 0.18, 0.04, true, true).lateral == 0);
    assert(command(straight).lateral != 0);
    assert(command(straight, true, false).lateral == 0);
    route = {};
    for (int i = 0; i < 120; ++i) {
        v = command(straight);
    }
    assert(v.lateral == 0 && v.forward == 0);
    route = {};
    view.exits = {};
    assert(command(straight).lateral == 0);
    assert(route.left_shift < 0 && route.right_shift < 0);

    // A close tracked target requests straight reverse, even after a detour.
    route.last = {0.3, 0.12, 0.45};
    route.blending = true;
    route.side = 1;
    view = {};
    v = route.apply(view, {-0.12, 0.1, 0.4}, -0.15, 0.18, 0.04, true, true);
    assert(v.forward == -0.12 && v.lateral == 0 && v.turn == 0);
    assert(!route.blending && route.side == 0 && std::string_view(route.state) == "retreat");
    v = route.apply(view, {-0.12, 0, 0}, -0.15, 0.18, 0.04, false, false);
    assert(v.forward == 0 && v.lateral == 0 && v.turn == 0);
    assert(command({-0.12, 0, 0}).forward == 0);
    view.rays = {20, 20, 20};
    for (int sign : {-1, 1}) {
        view.obstacles.clear();
        v = route.apply(view, {-0.2, 0.1, sign * 0.55}, -0.2, 0.18, 0.04, true, true);
        assert(v.forward == -0.2 && v.lateral == 0 && v.turn * sign == 0.55);
        v = route.apply(view, {0, 0, sign * 1.55}, -0.2, 0.18, 0.04, true, true);
        assert(v.forward == 0 && v.turn * sign == 1.55);
        view.obstacles = {{0.43, sign * 0.18}};
        v = route.apply(view, {-0.01, 0, sign * 0.90}, -0.2, 0.18, 0.04, true, true);
        assert(v.turn == 0 && v.lateral == 0);
    }
}
