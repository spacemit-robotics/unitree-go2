// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef FOLLOW_LIMITS_HPP
#define FOLLOW_LIMITS_HPP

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

#endif
