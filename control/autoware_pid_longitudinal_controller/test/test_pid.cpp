// Copyright 2021 Tier IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/pid_longitudinal_controller/curve_entry.hpp"
#include "autoware/pid_longitudinal_controller/pid.hpp"
#include "gtest/gtest.h"

#include <cmath>
#include <limits>
#include <vector>

TEST(TestPID, calculate_pid_output)
{
  using ::autoware::motion::control::pid_longitudinal_controller::PIDController;
  std::vector<double> contributions;
  const double dt = 1.0;
  double target = 10.0;
  double current = 0.0;
  bool enable_integration = false;

  PIDController pid;

  // Cannot calculate before initializing gains and limits
  EXPECT_THROW(pid.calculate(0.0, dt, enable_integration, contributions), std::runtime_error);

  pid.setGains(1.0, 1.0, 1.0);
  pid.setLimits(10.0, 0.0, 10.0, 0.0, 10.0, 0.0, 10.0, 0.0);
  double error = target - current;
  double prev_error = error;
  while (current != target) {
    current = pid.calculate(error, dt, enable_integration, contributions);
    EXPECT_EQ(contributions[0], error);
    EXPECT_EQ(contributions[1], 0.0);  // integration is deactivated
    EXPECT_EQ(contributions[2], error - prev_error);
    prev_error = error;
    error = target - current;
  }
  pid.reset();

  pid.setGains(100.0, 100.0, 100.0);
  pid.setLimits(10.0, -10.0, 10.0, -10.0, 10.0, -10.0, 10.0, -10.0);
  enable_integration = true;

  // High errors to force each component to its upper limit
  EXPECT_EQ(pid.calculate(0.0, dt, enable_integration, contributions), 0.0);
  for (double error = 100.0; error < 1000.0; error += 100.0) {
    EXPECT_EQ(pid.calculate(error, dt, enable_integration, contributions), 10.0);
    EXPECT_EQ(contributions[0], 10.0);
    EXPECT_EQ(contributions[1], 10.0);  // integration is activated
    EXPECT_EQ(contributions[2], 10.0);
  }

  // Low errors to force each component to its lower limit
  EXPECT_EQ(pid.calculate(0.0, dt, enable_integration, contributions), 0.0);
  for (double error = -100.0; error > -1000.0; error -= 100.0) {
    EXPECT_EQ(pid.calculate(error, dt, enable_integration, contributions), -10.0);
    EXPECT_EQ(contributions[0], -10.0);
    EXPECT_EQ(contributions[1], -10.0);  // integration is activated
    EXPECT_EQ(contributions[2], -10.0);
  }
}

namespace
{
using autoware::motion::control::pid_longitudinal_controller::inCurveWindow;
struct Sample
{
  struct
  {
    struct
    {
      double x;
      double y;
    } position;
  } pose;
};

std::vector<Sample> path(double k, double step)
{
  std::vector<Sample> p;
  for (double s = -10; s < 24; s += step) {
    const double a = std::min(8.0, std::max(s, 0.0));
    const double tail = std::max(s - a, 0.0);
    const double x = s < 0 || k == 0 ? s : std::sin(k * a) / k + tail * std::cos(k * a);
    const double y = s < 0 || k == 0 ? 0.0 : (1 - std::cos(k * a)) / k + tail * std::sin(k * a);
    p.push_back(Sample{{{x, y}}});
  }
  return p;
}
}  // namespace

TEST(TestCurve, no_turn_on_straight)
{
  const auto p = path(0.0, 0.125);
  for (size_t i = 0; i < p.size(); ++i) {
    EXPECT_FALSE(inCurveWindow(p, i, false));
  }
}

TEST(TestCurve, entry_once_in_either_direction_and_rearm_on_exit)
{
  for (const double step : {0.125, 0.25, 0.5}) {
    for (const double k : {-1.0 / 10.2, 1.0 / 10.2}) {
      const auto p = path(k, step);
      bool prev = false;
      int count = 0;
      for (size_t i = 0; i < p.size(); ++i) {
        const bool cur = inCurveWindow(p, i, prev);
        if (cur && !prev) ++count;
        if (i * step >= 7.0 && i * step < 22.0) {
          EXPECT_TRUE(cur);
        }
        if (i * step < 4.0 || i * step >= 25.0) {
          EXPECT_FALSE(cur);
        }
        prev = cur;
      }
      EXPECT_EQ(count, 1);
      EXPECT_FALSE(prev);
    }
  }
}

TEST(TestCurve, hysteresis_and_invalid_samples)
{
  auto p = path(0.017, 0.25);
  EXPECT_FALSE(inCurveWindow(p, 56, false));
  EXPECT_TRUE(inCurveWindow(p, 56, true));
  p.at(56).pose.position.x = std::numeric_limits<double>::quiet_NaN();
  for (const bool prev : {false, true}) {
    EXPECT_EQ(inCurveWindow(p, 56, prev), prev);
    EXPECT_EQ(inCurveWindow(p, p.size(), prev), prev);
    EXPECT_EQ(inCurveWindow(std::vector<Sample>(20), 3, prev), prev);
    EXPECT_EQ(inCurveWindow(std::vector<Sample>(2), 1, prev), prev);
  }
}

TEST(TestPID, release_drive_only_while_frozen_keep_derivative)
{
  using autoware::motion::control::pid_longitudinal_controller::PIDController;
  PIDController pid;
  std::vector<double> terms;
  pid.setGains(1, 0.1, 1);
  pid.setLimits(10, -10, 10, -10, 0.3, -0.3, 10, -10);
  pid.calculate(2, 1, true, terms);
  EXPECT_NEAR(terms[1], 0.2, 1e-12);
  pid.releasePositiveIntegral();
  pid.calculate(1, 1, false, terms);
  EXPECT_DOUBLE_EQ(terms[0], 1);
  EXPECT_DOUBLE_EQ(terms[1], 0);
  EXPECT_DOUBLE_EQ(terms[2], -1);
  pid.calculate(-1, 1, true, terms);
  pid.releasePositiveIntegral();
  pid.calculate(0, 1, false, terms);
  EXPECT_NEAR(terms[1], -0.1, 1e-12);
  pid.calculate(2, 1, true, terms);
  EXPECT_NEAR(terms[1], 0.1, 1e-12);
}
