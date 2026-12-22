// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef FOLLOW_PREDICTION_HPP
#define FOLLOW_PREDICTION_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>

namespace go2::follow {

// Integrate body yaw between exposures, never through stale or missing IMU data.
// The caller serializes the sensor callback and the short history lookup.
class YawHistory {
public:
    void push(int64_t ns, double rate) {
        if (ns <= 0 || !std::isfinite(rate) || std::abs(rate) > 12.0) return;
        if (!samples_.empty() && ns <= samples_.back().ns) return;
        samples_.push_back({ns, rate});
        while (samples_.size() > 256 || ns - samples_.front().ns > 600000000) {
            samples_.pop_front();
        }
    }

    std::optional<double> between(int64_t start, int64_t end) const {
        if (start >= end || samples_.empty() || start < samples_.front().ns || end > samples_.back().ns)
            return std::nullopt;
        double yaw = 0.0;
        for (size_t i = 1; i < samples_.size(); ++i) {
            const auto& a = samples_[i - 1];
            const auto& b = samples_[i];
            if (b.ns <= start) continue;
            if (b.ns - a.ns > 30000000) return std::nullopt;
            const auto lo = std::max(a.ns, start), hi = std::min(b.ns, end);
            const double mid = 0.5 * ((lo - a.ns) + (hi - a.ns)) / (b.ns - a.ns);
            yaw += (a.rate + mid * (b.rate - a.rate)) * (hi - lo) * 1e-9;
            if (b.ns >= end) return yaw;
        }
        return std::nullopt;
    }

private:
    struct Sample { int64_t ns; double rate; };
    std::deque<Sample> samples_;
};

// Independent constant-velocity Kalman filters for the two box-center angles.
// Prediction is read-only: misses cannot move the last accepted observation.
class BoxMotion {
    struct Axis {
        double angle{}, speed{};
        double p00{0.0016}, p01{}, p11{2.25};

        void update(double observation, double dt, double rotation) {
            constexpr double accel_var = 100.0, noise = 0.0016;
            const double t2 = dt * dt;
            const double a = p00 + 2 * dt * p01 + t2 * p11 + 0.25 * t2 * t2 * accel_var;
            const double b = p01 + dt * p11 + 0.5 * t2 * dt * accel_var;
            const double c = p11 + t2 * accel_var;
            const double prior = angle + speed * dt + rotation;
            const double residual = observation - prior;
            angle = prior + a / (a + noise) * residual;
            speed = std::clamp(speed + b / (a + noise) * residual, -4.0, 4.0);
            p00 = a * noise / (a + noise);
            p01 = b * noise / (a + noise);
            p11 = c - b * b / (a + noise);
        }
    };

public:
    struct Search {
        double dx{}, dy{};
        double factor{4.0};
    };

    void reset(double right, double down) {
        horizontal_ = Axis{right};
        vertical_ = Axis{down};
        compensated_.reset();
    }

    void observe(double right, double down, double dt, std::optional<double> yaw) {
        // Do not reuse image-relative velocity as world-relative velocity.
        if (compensated_ && *compensated_ != yaw.has_value())
            horizontal_ = Axis{right};
        else
            horizontal_.update(right, dt, yaw.value_or(0.0));
        compensated_ = yaw.has_value();
        vertical_.update(down, dt, 0);
    }

    // Only lead a measured target that is moving farther off center.
    // Horizontal speed is right-positive, whereas steering is left-positive.
    double steering_lead(double bearing) const {
        if (!compensated_.value_or(false) || std::abs(bearing) < 0.10 ||
            bearing * horizontal_.speed >= 0.0) return 0.0;
        return std::clamp(-horizontal_.speed * 0.08, -0.12, 0.12);
    }

    Search predict(double right, double down, double fx, double fy, double width, double height,
        double dt, std::optional<double> yaw) const {
        if (dt <= 0 || dt >= 0.30) return {};
        const double horizon = std::min(dt, 0.22);
        const bool compatible = !compensated_ || *compensated_ == yaw.has_value();
        // Positive body yaw turns the lens left, shifting a stationary target right.
        const double x = (compatible ? horizontal_.speed * horizon : 0.0) + yaw.value_or(0.0);
        const double y = vertical_.speed * horizon;
        const auto project = [](double angle, double change, double focal, double limit) {
            const double next = std::clamp(angle + change, -1.35, 1.35);
            return std::clamp(focal * (std::tan(next) - std::tan(angle)), -limit, limit);
        };
        const double dx = project(right, x, fx, std::min(1.5 * width, 96.0));
        const double dy = project(down, y, fy, std::min(0.5 * height, 48.0));
        const double motion = std::hypot(dx / width, dy / height);
        const double gap = std::clamp((dt - 0.115) / 0.10, 0.0, 1.0);
        return {dx, dy, 4.0 + std::min(1.5, motion + gap)};
    }

private:
    Axis horizontal_, vertical_;
    std::optional<bool> compensated_;
};

}  // namespace go2::follow
#endif
