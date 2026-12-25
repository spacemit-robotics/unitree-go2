// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#include "follow.hpp"
#include <cassert>
#include <cmath>

using go2::preview::WarpMap;
using go2::preview::Lens;
using go2::preview::Motion;
using go2::preview::Q;
using go2::preview::V;

int main() {
    Lens lens(200, 200, 329.6, 198.6, {.245, .463, -.438, .16});
    Motion motion(Eigen::Matrix3d::Identity(), 600);
    assert(!motion.ready(0));
    WarpMap map;
    const auto& grid = map.grid;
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
        const auto view = lens.project(poses, frame, map);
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
    const auto online = motion.window(6800, true);
    assert(online.size() >= 3000 && online.size() <= 3002);
    assert(online.front().time_ms <= 1800 && online.back().time_ms <= 6800);
    assert(online.back().time_ms > 6798);
    assert(!motion.window(7000, true).empty());
    assert(motion.window(7020, true).empty());
    Lens edu(200, 200, 329.6, 198.6, {.245, .463, -.438, .16}, 1.17, 0.0);
    assert(edu.config.field_limit == 1.17 && edu.config.delay_ms == 0);
    WarpMap full(true);
    const auto view = edu.project(online, 6800, full);
    assert(std::isfinite(view.fov));
    assert(!map.per_pixel && full.per_pixel);
    assert(full.fov == static_cast<float>(view.fov) && full.field_limit == 1.17F);
    const Eigen::Map<const Eigen::Matrix3f> rotation(full.rotation.data());
    const std::vector<Eigen::Matrix3d> rows{view.rotation};
    // Check the shader inputs, matrix order and integer pixel convention
    // against the dense CPU mapper, including both NV12 sampling scales.
    for (int scale : {1, 2}) {
        for (int y : {0, 71, 199}) {
            for (int x : {0, 47, 160, 319}) {
                const auto ref = eis::source_pixel(edu.config, rows, view.fov, x * scale, y * scale);
                const auto& k = full.intrinsics;
                const auto& d = full.distortion;
                const Eigen::Vector3f ray = rotation * Eigen::Vector3f(
                    (x * scale - 320) * full.fov / k[0], (y * scale - 200) * full.fov / k[1], 1);
                const float r = std::hypot(ray.x(), ray.y());
                const float theta = std::atan2(r, ray.z());
                const float t = theta * theta;
                const float td = theta * (1 + t * (d[0] + t * (d[1] + t * (d[2] + t * d[3]))));
                const float factor = td / std::max(r, 1e-12F);
                assert(std::abs((k[2] + k[0] * ray.x() * factor) / scale - ref.x / scale) < 1e-3);
                assert(std::abs((k[3] + k[1] * ray.y() * factor) / scale - ref.y / scale) < 1e-3);
            }
        }
    }

    // IMU can arrive before video. Keep negative history and sub-microsecond
    // sample times even when the absolute stamp exceeds double precision.
    constexpr int64_t epoch = 1798180412820173559LL;
    Motion aligned(Eigen::Matrix3d::Identity(), 600);
    for (int i = -60; i <= 0; ++i)
        aligned.push_camera_imu(epoch + i * 1666667LL - 619673, V::Zero(), V(0, -9.81, 0));
    assert(aligned.exposure_ms(epoch) == 0);
    aligned.push_camera_imu(epoch + 1046994, V::Zero(), V(0, -9.81, 0));
    const auto initial = aligned.window(0, true);
    assert(initial.size() == 61 && initial.back().time_ms == -0.619673);
    assert(initial.front().time_ms == -100.619693);
    assert(aligned.exposure_ms(epoch + 16640999) == 16.64);
    Motion video_first(Eigen::Matrix3d::Identity(), 600);
    assert(video_first.exposure_ms(epoch) == 0);
    assert(video_first.exposure_ms(epoch + 5000000001LL) == 5000);
    motion.push(7050, V::Zero(), V(0, -9.81, 0));
    assert(motion.window(6950).empty());
    for (int i = 1; i <= 120; ++i)
        motion.push(7050 + i * (1000.0 / 600), V::Zero(), V(0, -9.81, 0));
    const auto steady = motion.window(7150);
    assert(motion.ready(7250));
    assert(!motion.ready(7300));
    assert(!steady.empty());
    const auto stationary = lens.project(steady, 7150, map);
    assert(Q(stationary.rotation).angularDistance(Q::Identity()) < 1e-6);
    motion.push(7251, V::Zero(), V::Zero());
    assert(motion.window(7150).empty());
}
