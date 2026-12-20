// SPDX-License-Identifier: Apache-2.0
#ifndef C_CAR_DRIVABLE_AREA_REAR_CAP_HPP_
#define C_CAR_DRIVABLE_AREA_REAR_CAP_HPP_

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace c_car::rear_cap
{
enum class Result { unchanged, trimmed_left, trimmed_right, reject };

// Evaluate only the closing segment between the two rear endpoints. Do not
// simplify a bank, erase a loop in front, or widen either side of the corridor.
template <class P, class Validate>
Result trim(
  std::vector<P> & left, std::vector<P> & right, const P & start, const P & next,
  Validate valid_ring, double rear_clearance = 1.655)
{
  if (left.size() < 2 || right.size() < 2) return Result::reject;
  const auto l = left.front(), r = right.front();
  const double dx = r.x - l.x, dy = r.y - l.y;
  const double cap_length = std::hypot(dx, dy);
  if (!(cap_length > 1e-6 && std::isfinite(cap_length))) return Result::reject;
  const auto side = [&](const P & p) { return dx * (p.y - l.y) - dy * (p.x - l.x); };
  struct Hit {
    size_t index{};
    double u{};
    P p{};
    unsigned count{};
  };
  bool contact = false;
  auto crossings = [&](const auto & bank) {
    Hit last;
    double d0 = side(bank[1]);
    for (size_t i = 1; i < bank.size(); ++i) {
      const auto & p = bank[i];
      if (std::abs(side(p)) <= cap_length * 1e-8) {
        const double u = ((p.x - l.x) * dx + (p.y - l.y) * dy) / cap_length;
        if (u >= -1e-6 && u <= cap_length + 1e-6) contact = true;
      }
    }
    for (size_t i = 1; i + 1 < bank.size(); ++i) {
      const double d1 = side(bank[i + 1]);
      if ((d0 < 0 && d1 > 0) || (d0 > 0 && d1 < 0)) {
        const double t = d0 / (d0 - d1);
        const P & a = bank[i];
        const P & b = bank[i + 1];
        P p = a;
        p.x += t * (b.x - a.x);
        p.y += t * (b.y - a.y);
        p.z += t * (b.z - a.z);
        const double u = ((p.x - l.x) * dx + (p.y - l.y) * dy) / cap_length;
        if (u > 1e-6 && u < cap_length - 1e-6) last = Hit{i, u, p, last.count + 1};
        else if (u >= -1e-6 && u <= cap_length + 1e-6) contact = true;
      }
      d0 = d1;
    }
    return last;
  };
  const Hit a = crossings(left), b = crossings(right);
  if (contact) return valid_ring(left, right) ? Result::unchanged : Result::reject;
  if (!a.count && !b.count) return Result::unchanged;
  if ((a.count && b.count) || a.count + b.count > 2) return Result::reject;
  const bool on_left = a.count != 0;
  auto & bank = on_left ? left : right;
  const Hit & cut = on_left ? a : b;
  const double fx = next.x - start.x, fy = next.y - start.y;
  const double len = std::hypot(fx, fy);
  if (!(len > 1e-5 && std::isfinite(len))) return Result::reject;
  // Use the current vehicle frame. All removed edges including both ends
  // of the closing line must lie entirely beyond the rear bumper plus buffer.
  if (!(rear_clearance > 0 && std::isfinite(rear_clearance))) return Result::reject;
  const auto behind = [&](const P & p) {
    const double s = ((p.x - start.x) * fx + (p.y - start.y) * fy) / len;
    return std::isfinite(s) && std::isfinite(p.z) && s < -rear_clearance;
  };
  if (!behind(cut.p) || !behind(l) || !behind(r)) return Result::reject;
  for (size_t i = 0; i <= cut.index; ++i) {
    if (!behind(bank[i])) return Result::reject;
  }
  // Last crossing along this bank, not along the cap. The retained suffix
  // is copied exactly. The new closing line is a subset of the old one.
  std::vector<P> out{cut.p};
  out.insert(out.end(), bank.begin() + cut.index + 1, bank.end());
  if (!valid_ring(on_left ? out : left, on_left ? right : out)) return Result::reject;
  bank.swap(out);
  return on_left ? Result::trimmed_left : Result::trimmed_right;
}
}  // namespace c_car::rear_cap
#endif  // C_CAR_DRIVABLE_AREA_REAR_CAP_HPP_
