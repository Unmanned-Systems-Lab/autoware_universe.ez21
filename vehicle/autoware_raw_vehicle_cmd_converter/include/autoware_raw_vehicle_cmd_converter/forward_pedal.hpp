// C-Car. Apply after fresh AUTO, matched D, propulsion and brake checks.
#pragma once
#include <algorithm>
#include <cmath>

namespace c_car
{
inline double forwardPedal(
  double request, double vx, double speed, double target, double acc,
  double start_limit, double max_cmd, double progress, double elapsed, bool moved)
{
  if (!std::isfinite(vx) || !std::isfinite(speed) || !std::isfinite(target) ||
      !std::isfinite(acc) || !std::isfinite(request) || request <= 0.0 ||
      target <= 0.01 || vx >= target) {
    return 0.0;
  }
  // Only raise a genuine launch demand. Never raise brake, coast, creep, or rolling demand.
  // Tiny positive requests also qualify after sustained propulsion at rest.
  // Reset of the normal ramp on loss of control, stale inputs or brake applies here too.
  const bool launch = acc >= 0.05 || (acc > 0.0 && speed <= 0.05 && elapsed >= 0.60);
  if (!moved && vx >= -0.03 && speed < 0.10 && target >= 0.20 && launch) {
    const double fade = std::clamp((0.10 - speed) / 0.05, 0.0, 1.0);
    request = std::max(request, std::min({0.10, start_limit, max_cmd}) * fade);
  }
  const double ramp = start_limit + progress * std::max(0.0, request - start_limit);
  // Continuous approach to zero near the target avoids an on/off step on noisy feedback.
  const double headroom = std::min(1.0, (target - vx) / std::min(0.03, 0.15 * target));
  return std::min({request, ramp, max_cmd}) * headroom;
}
}  // namespace c_car
