// Positive drive ceiling for the C-Car 3.01 km/h reference plateau.
// SI input. No downstream actuator write, retained pedal, or minimum demand.
#pragma once
#include <algorithm>
#include <cmath>

namespace c_car {
class BendThree {
  double v20_ = 0.;
  double v08_ = 0.;
  double seen_ = 0.;
  bool valid_ = false;
public:
  void reset() { *this = {}; }
  double limit(double admitted, double last, double dt, double vx, double target,
               double acc, bool eligible) {
    if (!std::isfinite(admitted) || !std::isfinite(last) || !std::isfinite(dt) ||
        !std::isfinite(vx) || !std::isfinite(target) || !std::isfinite(acc)) {
      reset();
      return 0.;
    }
    if (!eligible || dt <= 0. || dt > .080 || vx < .10 ||
        std::abs(target * 3.6 - 3.01) > .015 || acc <= 0. ||
        vx >= target || admitted <= 0.) {
      reset();
      return admitted;
    }
    if (!valid_) {
      v08_ = v20_ = vx;
      valid_ = true;
    }
    v20_ += dt / (.20 + dt) * (vx - v20_);
    v08_ += dt / (.08 + dt) * (vx - v08_);
    seen_ = std::min(.25, seen_ + dt);
    // Do not shape a transient target, or obstruct the original low-speed
    // refill after a full cut. History contains speed only.
    if (seen_ < .15 || (last < .22 && vx < .40)) return admitted;
    const double rise = std::max(0., (vx - v20_) / .20);
    const double predicted_kmh = 3.6 * (v08_ + 1.05 * rise);
    // Internal taper point, not a change to the planner's speed request.
    constexpr double onset_kmh = 2.45;
    const double gap = onset_kmh - predicted_kmh;
    const double refill = .05 + .03 * std::clamp(gap - .40, 0., 1.);
    const double rate = 3.6 * vx >= onset_kmh ? -.05 :
                        std::clamp(.14 * gap, -.05, refill);
    const double comfort = std::max(0., last + std::min(.05, dt) * rate);
    // Any smaller request (including zero) wins on the same tick.
    return std::min(admitted, comfort);
  }
};
}  // namespace c_car
