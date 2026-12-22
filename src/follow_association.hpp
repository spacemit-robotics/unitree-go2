// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef FOLLOW_ASSOCIATION_HPP
#define FOLLOW_ASSOCIATION_HPP

#include <algorithm>
#include <optional>
#include <vector>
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
