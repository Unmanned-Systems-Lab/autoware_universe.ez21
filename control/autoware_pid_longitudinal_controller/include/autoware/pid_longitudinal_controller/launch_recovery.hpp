// C-Car. Temporary reduction of frozen negative I in a confirmed forward launch.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace autoware::motion::control::pid_longitudinal_controller
{
struct LaunchRecovery
{
  int64_t last_ns{}, last_obs{}, first_obs{}, last_plan{}, plan_seen{};
  double start_x{}, start_y{}, amount{};
  bool confirmed{};

  void reset() { *this = {}; }

  double update(
    bool allowed, int64_t now, int64_t obs, int64_t plan, double x, double y, double vx,
    double vy, double target, double integral, double nominal)
  {
    const double speed = std::hypot(vx, vy);
    const auto fresh = [now](int64_t stamp) {
      return stamp > 0 && now >= stamp && now - stamp <= 200000000;
    };
    // Planner headers carry upstream time. Bound that age separately from
    // the time since the last actual advance of the trajectory timestamp.
    if (plan > last_plan) {
      last_plan = plan;
      plan_seen = now;
    }
    if (!allowed || !fresh(obs) || !fresh(plan_seen) || plan != last_plan ||
        plan <= 0 || now < plan || now - plan > 300000000 ||
        !std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(speed) || !std::isfinite(target) || !std::isfinite(integral) ||
        !std::isfinite(nominal) || integral >= 0.0 || target < 0.20 || nominal < -0.02 ||
        vx < -0.05 || speed >= 0.20 || (last_ns && (now <= last_ns || now - last_ns > 100000000 ||
        obs < last_obs || obs - last_obs > 150000000))) {
      reset();
      return 0.0;
    }
    const double dt = (now - last_ns) * 1e-9;
    last_ns = now;
    if (!confirmed) {
      if (speed > 0.05) {
        reset();
        return 0.0;
      }
      if (!first_obs || std::hypot(x - start_x, y - start_y) > 0.04) {
        start_x = x;
        start_y = y;
        first_obs = obs;
      }
      confirmed = obs - first_obs >= 600000000;
    }
    const bool new_sample = obs != last_obs;
    last_obs = obs;
    if (!confirmed) {
      amount = 0.0;
      return 0.0;
    }
    // The original integral remains available for deceleration. Never create a positive I.
    const double fade = std::clamp((0.20 - speed) / 0.15, 0.0, 1.0);
    // Near zero the frozen integral can cancel the drive term down to sensor noise.
    // Never increase relief with a negative residual. Wind down the existing relief
    // faster than it was introduced. A real deceleration demand resets above.
    const double step = nominal < 0.0 ? -0.80 : (new_sample ? 0.20 : 0.0);
    amount = std::clamp(amount + step * dt, 0.0, -integral * fade);
    return amount;
  }
};
}  // namespace autoware::motion::control::pid_longitudinal_controller
