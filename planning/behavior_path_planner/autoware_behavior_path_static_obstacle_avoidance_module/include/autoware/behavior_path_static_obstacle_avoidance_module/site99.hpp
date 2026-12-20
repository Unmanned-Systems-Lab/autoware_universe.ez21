// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>
#include <cstdint>
#include <string>
namespace autoware::behavior_path_planner::native_clip {
// One reorientation per physical commitment, independent of tracker churn.
// Its lifetime is the owning Passage, so only verified vacancy, rear clearance
// or the normal route reset discards the commitment.
struct Site99 {
  std::string id;
  double x{}, y{};
  int64_t first{}, last{};
  bool committed{};
  void reset() { id.clear(); first=last=0; }
  bool ready(const std::string & key, int64_t ns, double a, double b) {
    if (committed || key.empty() || ns<=0 || !std::isfinite(a+b)) return false;
    if (key!=id || ns<last || ns-last>400000000LL || std::hypot(a-x,b-y)>.20) {
      id=key; first=last=ns; x=a; y=b; return false;
    }
    last=ns;
    return last-first>=800000000LL;
  }
};
}  // namespace autoware::behavior_path_planner::native_clip
