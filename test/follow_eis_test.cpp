// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "follow_eis.hpp"
#include <cassert>
#include <cmath>

using go2::preview::WarpGrid;
using go2::preview::Lens;
using go2::preview::Motion;
using go2::preview::Q;
using go2::preview::V;

int main() {
    Lens lens(200, 200, 329.6, 198.6, {.245, .463, -.438, .16});
    Motion motion(Q::Identity(), 600);
    assert(!motion.ready(0));
    WarpGrid grid;
    assert(lens.config.readout_ms == 0);
    assert(lens.config.zoom == 1.3 && lens.config.pose_response_ms == 45);
    double min_fov = 10, max_fov = 0;
    assert(motion.window(0).empty());
    // Simulate a level camera looking forward, pitching at 3 Hz. Feed all
    // six axes at 600 Hz and inspect each frame after 100 ms of lookahead.
    constexpr double omega = 3 * 2 * M_PI;
    double before = 0, after = 0;
    for (int i = 0; i <= 4200; ++i) {
        const double ms = i * (1000.0 / 600);
        const double phase = omega * ms / 1000;
        const double pitch = .03 * std::sin(phase);
        const Q raw(Eigen::AngleAxisd(pitch, V::UnitX()));
        motion.push(ms, {.03 * omega * std::cos(phase), 0, 0}, raw.conjugate() * V(0, -9.81, 0));
        if (ms < 5300 || i % 10 != 0) continue;
        const double frame = ms - 100;
        const auto poses = motion.window(frame);
        assert(!poses.empty());
        assert(std::abs(frame - poses.front().time_ms - 5000) < 1e-3);
        assert(poses.back().time_ms <= frame + 100 && poses.back().time_ms >= frame + 98);
        const auto view = lens.project(poses, frame, grid);
        const Q correction(view.rotation);
        min_fov = std::min(min_fov, view.fov);
        max_fov = std::max(max_fov, view.fov);
        assert(view.fov >= 1. / 1.3);
        for (const auto& point : grid) {
            assert(point[0] >= 0 && point[0] <= 640 && point[1] >= 0 && point[1] <= 400);
        }
        for (int y : {4, 12, 21}) {
            for (int x : {5, 20, 35}) {
                const auto& point = grid[y * 41 + x];
                const auto box = lens.box(view, {cvRound(point[0]) - 3, cvRound(point[1]) - 3, 6, 6});
                assert(std::abs(box[0] + box[2] * .5 - x * 16) <= 2);
                assert(std::abs(box[1] + box[3] * .5 - y * 16) <= 2);
            }
        }
        const double angle = .03 * std::sin(omega * frame / 1000);
        const Q at_frame(Eigen::AngleAxisd(angle, V::UnitX()));
        before += angle * angle;
        after += std::pow((at_frame * correction).angularDistance(Q::Identity()), 2);
    }
    assert(after < before * .5);
    assert(max_fov - min_fov > .001);
    assert(motion.window(6960).empty());
    const auto past = motion.window(6800);
    assert(!past.empty() && past.back().time_ms <= 6900);
    motion.push(7050, V::Zero(), V(0, -9.81, 0));
    assert(motion.window(6950).empty());
    for (int i = 1; i <= 120; ++i)
        motion.push(7050 + i * (1000.0 / 600), V::Zero(), V(0, -9.81, 0));
    const auto steady = motion.window(7150);
    assert(motion.ready(7250));
    assert(!motion.ready(7300));
    assert(!steady.empty());
    const auto stationary = lens.project(steady, 7150, grid);
    assert(Q(stationary.rotation).angularDistance(Q::Identity()) < 1e-6);
    motion.push(7251, V::Zero(), V::Zero());
    assert(motion.window(7150).empty());
}
