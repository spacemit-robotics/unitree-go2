// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
#ifndef FOLLOW_LIMITS_HPP
#define FOLLOW_LIMITS_HPP

#include <chrono>

namespace go2::follow {

// Match walk.policy_adapter.command_limits before checking a candidate path.
constexpr double kForward = 1.0;
constexpr double kTurnRate = 1.0;
constexpr auto kVisionTimeout = std::chrono::milliseconds(250);
constexpr auto kCommandPeriod = std::chrono::milliseconds(40);

}  // namespace go2::follow

#endif
