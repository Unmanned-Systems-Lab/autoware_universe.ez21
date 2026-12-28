// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
// Standalone policy test, compile with C++17 and assertions enabled.
#include "../src/side_hold.hpp"
#include <cassert>
#include <iostream>
#include <limits>

int main()
{
  namespace hold = autoware::behavior_path_planner::side_hold;
  const auto check = [](bool complete, bool applied, bool eligible, std::size_t samples,
      double speed, double distance, double lateral, bool left, int64_t age) {
    return hold::acquire(complete, applied, eligible, samples, speed, distance,
      1.025, lateral, left, 0.3, age);
  };
  for (unsigned mask = 0; mask < 8; ++mask) {
    for (std::size_t n = 0; n <= 10; ++n) {
      for (bool left : {false, true}) {
        assert(check(mask & 1, mask & 2, mask & 4, n, .01, 1.31, left ? 2.3 : -2.3,
          left, 95000000) == (mask == 7 && n >= 5));
      }
    }
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (auto bad : {nan, 0.281, -0.01}) {
    assert(!check(true, true, true, 5, bad, 1.31, 2.3, true, 0));
  }
  for (auto bad : {nan, 0.50, 1.025}) {
    assert(!check(true, true, true, 5, 0., bad, 2.3, true, 0));
  }
  assert(!check(true, true, true, 5, 0., 1.31, -2.3, true, 0));
  assert(!check(true, true, true, 5, 0., 1.31, 2.3, true, -1));
  assert(!check(true, true, true, 5, 0., 1.31, 2.3, true, 200000001));
  assert(!check(true, true, true, 5, 0., 1.31, nan, true, 0));
  std::cout << "PASS admission of confirmed static side boundaries\n";
}
