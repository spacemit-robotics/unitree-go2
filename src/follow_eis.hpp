// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef FOLLOW_EIS_HPP
#define FOLLOW_EIS_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

#include <lens/fisheye.hpp>
#include <mapping/adaptive_zoom.hpp>
#include <mapping/gyroflow_map.hpp>
#include <pipeline/gyroflow_smoothing.hpp>
#include <vqf.hpp>
#include "follow_eis_warp.hpp"

namespace go2::preview {

using Q = Eigen::Quaterniond;
using V = Eigen::Vector3d;

struct Projection {
    Eigen::Matrix3d rotation;
    double fov;
};

constexpr double kLookaheadMs = 100;
constexpr double kHistoryMs = 5000;

// VQF consumes every camera IMU sample. Keep fusion state across frames, but
// bound the cost of the two-way Gyroflow pass by sampling poses at video rate.
class Motion {
public:
    Motion(Q camera_from_imu, double hz)
        : camera_from_imu_(camera_from_imu), filter_(period(hz)), sample_ms_(1000 / hz) {}

    void push(double ms, const V& gyro, const V& accel) {
        if (!std::isfinite(ms) || !gyro.allFinite() || gyro.norm() > 35 || !accel.allFinite() ||
            accel.squaredNorm() < 1e-8 || accel.norm() > 100) {
            reset();
            return;
        }
        if (!poses_.empty() && (ms <= poses_.back().time_ms || ms - poses_.back().time_ms > 40)) reset();

        // SpacemiT EIS maps camera right/down/forward to the VQF axes.
        const V w = camera_from_imu_ * gyro;
        const V a = camera_from_imu_ * accel;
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

    bool ready(double ms) const {
        return !poses_.empty() && ms >= poses_.front().time_ms + 60 && ms <= poses_.back().time_ms + 25;
    }

    // Never read past the cutoff, even if the camera supplied IMU in batches.
    std::vector<eis::Pose> window(double ms) const {
        const auto end = std::upper_bound(poses_.begin(), poses_.end(), ms + kLookaheadMs,
            [](double t, const eis::Pose& p) { return t < p.time_ms; });
        if (end == poses_.begin() || !ready(ms) ||
            (end - 1)->time_ms < ms + kLookaheadMs - 2 * sample_ms_) return {};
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
    static double period(double hz) {
        if (!(hz >= 100 && hz <= 4000)) throw std::invalid_argument("invalid camera IMU frequency");
        return 1 / hz;
    }

    void reset() {
        filter_.resetState();
        poses_.clear();
    }

    Q camera_from_imu_;
    VQF filter_;
    double sample_ms_;
    std::vector<eis::Pose> poses_;
};

class Lens {
public:
    Lens(double fx, double fy, double cx, double cy, const std::vector<double>& distortion) {
        if (!(fx > 0 && fy > 0 && cx > 0 && cy > 0) || distortion.size() != 4)
            throw std::invalid_argument("invalid equidistant calibration");
        config.input_width = config.output_width = 640;
        config.input_height = config.output_height = 400;
        config.delay_ms = kLookaheadMs;
        config.zoom = 1.3;
        config.adaptive_zoom_window_ms = 4000;
        config.zoom_step_percent = 3;
        config.pose_response_ms = 45;
        config.fx = fx;
        config.fy = fy;
        config.cx = cx;
        config.cy = cy;
        std::copy_n(distortion.begin(), 4, config.distortion.begin());
        config.field_limit = 1.48;
        config.max_smoothness_ms = kHistoryMs / 5;
        config.alpha_0_1s_ms = 100;
        config.direction_window_ms = 500;
        zoom_.emplace(config);
    }

    // AdaptiveZoom keeps a reference to this instance's calibration.
    Lens(const Lens&) = delete;
    Lens& operator=(const Lens&) = delete;

    Projection project(const std::vector<eis::Pose>& history, double ms, WarpGrid& grid) {
        if (history.empty()) throw std::invalid_argument("missing camera poses");
        if (ms <= previous_ms_ || ms - previous_ms_ > 100) zoom_.emplace(config);
        previous_ms_ = ms;
        const auto smoothed = eis::smooth_gyroflow_default(config, history);
        const Q target = eis::orientation_at(smoothed, ms);
        // EDU1 has no calibrated readout time. Use one rotation for the whole image.
        const Q raw = eis::orientation_at(history, ms);
        std::vector<Eigen::Matrix3d> rows{(raw.conjugate() * target).toRotationMatrix()};
        const double fov = zoom_->update_with_pose(rows, ms, target, history);
        if (!(fov > 0 && std::isfinite(fov))) throw std::runtime_error("invalid EIS field of view");
        for (int y = 0; y <= 400; y += 16) {
            for (int x = 0; x <= 640; x += 16) {
                const auto p = eis::source_pixel(config, rows, fov, x, y);
                if (!(p.x >= 0 && p.x <= 640 && p.y >= 0 && p.y <= 400)) {
                    zoom_.emplace(config);
                    throw std::runtime_error("insufficient EIS coverage");
                }
                grid[(y / 16) * 41 + x / 16] = {static_cast<float>(p.x), static_cast<float>(p.y)};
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
#endif  // FOLLOW_EIS_HPP
