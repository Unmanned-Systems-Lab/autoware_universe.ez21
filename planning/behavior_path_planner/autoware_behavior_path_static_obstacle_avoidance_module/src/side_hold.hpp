// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace autoware::behavior_path_planner::side_hold
{
// A history entry is supplementary to normal collision checks. Do not infer
// a static observation from repeated rendering of one perception sample.
inline bool acquire(
  const bool full_path, const bool applied, const bool eligible_track,
  const std::size_t samples, const double speed, const double clearance,
  const double half_width, const double lateral, const bool left,
  const double side_band, const int64_t odometry_age_ns)
{
  return full_path && applied && eligible_track && samples >= 5 &&
         std::isfinite(speed) && speed >= 0.0 && speed <= 0.28 &&
         std::isfinite(clearance) && half_width > 0.0 && clearance > half_width &&
         std::isfinite(lateral) && std::abs(lateral) > side_band &&
         (lateral > 0.0) == left && odometry_age_ns >= 0 && odometry_age_ns <= 200000000LL;
}
}  // namespace autoware::behavior_path_planner::side_hold
