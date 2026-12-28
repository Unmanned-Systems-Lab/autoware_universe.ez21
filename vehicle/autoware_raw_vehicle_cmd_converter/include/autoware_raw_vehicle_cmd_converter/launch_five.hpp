// Launch5 field trial. All speeds at the interface are in m/s.
// This limiter can only reduce the final admitted drive request.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace c_car {
class LaunchFive {
  struct Observation { double t = 0.; double v = 0.; };
  std::array<Observation, 36> history_{};
  int size_ = 0;
  int next_ = 0;
  double last_v_ = 0., sm_ = 0., lag_ = 0., cap_ = .40;
  bool filter_ready_ = false;
  static double unit(double x) { return std::clamp(x, 0., 1.); }

public:
  void reset() {
    size_ = next_ = 0;
    filter_ready_ = false;
    cap_ = .40;
  }

  double limit(double input, double last, double step, double elapsed,
               double vx, double target, double acc, bool eligible) {
    // No floor, no override on a cut, braking, reverse or a lost reference.
    if (!eligible || !(step > 0. && step <= .080) ||
        elapsed < 4.10 || elapsed >= 8.50 ||
        std::abs(target*3.6 - 5.) > .01 || vx < 1.0 || vx >= target ||
        !(acc > 0.) || !(input > 0.)) {
      reset();
      return input;
    }
    if (size_) {
      const double gap = elapsed - history_[(next_ + 35) % 36].t;
      if (!(gap > 0. && gap <= .080)) reset();
    }
    // Closest prior observation to 240 ms, independent of callback rate.
    double span = 0., rise = 0.;
    for (int i=0; i<size_; ++i) {
      const double d = elapsed - history_[i].t;
      if (d > .10 && std::abs(d - .24) < std::abs(span - .24)) {
        span = d;
        rise = (vx - history_[i].v) / d;
      }
    }
    rise = std::clamp(rise, 0., .70);
    history_[next_] = {elapsed, vx};
    next_ = (next_ + 1) % 36;
    size_ = std::min(36, size_ + 1);
    const double prior = last_v_;
    last_v_ = vx;
    if (elapsed < 4.50 || span < .18) return input;

    const double dt = std::min(.05, step);
    if (elapsed < 5.) {
      const double ahead = 3.6 * (vx + .34 * rise);
      const double cut = .40 - .18 * std::max(0., ahead - 4.70);
      return std::min(input, std::max(0., std::max(last - .65*dt, cut)));
    }

    if (!filter_ready_) {
      sm_ = prior;
      lag_ = sm_ - .22 * rise;
      filter_ready_ = true;
    }
    sm_ += step / (.07 + step) * (vx - sm_);
    lag_ += step / (.22 + step) * (sm_ - lag_);
    const double trend = (sm_ - lag_) / .22;
    const double forecast = 3.6 * (sm_ + (.26 + .07) * std::clamp(trend, 0., .80));
    const double cut = .40 - .18 * std::max(0., forecast - 4.70);
    cap_ = std::max(cut, cap_ - .65 * dt);

    // Reserve some headroom when restoring power on the second approach.
    const double a = std::clamp(trend, -.60, .75);
    const double speed = 3.6 * sm_;
    const double since = elapsed - 5.;
    double rate = .15;
    if (since < .38) {
      rate -= .125 * unit((speed - 4.45) / .20) * unit((a + .35) / .20);
    } else {
      const double error = 4.50 - speed;
      const double requested = .13 * error - .06 * 3.6 * a;
      rate = std::clamp(requested, -.36, .045);
      rate += .105 * unit((error - .12) / .33) * unit((requested - .045) / .10);
      const double quick = std::clamp((vx - sm_) / .07, -.60, .75);
      const double rebound = 3.6 * (.72 * a + .28 * quick);
      rate -= .16 * unit((speed - 4.10) / .33) * unit((since - .38) / .24)
                  * unit((rebound - .20) / .75);
    }
    return std::max(0., std::min({input, cap_, last + dt * rate}));
  }
};
}  // namespace c_car
