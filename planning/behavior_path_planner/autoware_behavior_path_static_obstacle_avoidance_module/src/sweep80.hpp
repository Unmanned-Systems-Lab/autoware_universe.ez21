// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
namespace autoware::behavior_path_planner::native_clip
{
// R73 geometry-only classifier. No authority over the velocity planner or clip
// acceptance. The hull of ALL inputs must clear EVERY swept body segment.
struct Sweep80 {
  struct Pose { double x, y, yaw; };
  struct Vertex { double x,y; };
  double front, rear, half, pad;
  std::vector<Vertex> hull; // support of the convex hull computed by projection
  bool clear(const Pose & a, const Pose & b) const {
    if (!(front>0 && rear>0 && half>0 && pad>=0.30) ||
        !std::isfinite(front+rear+half+pad+a.x+a.y+b.x+b.y+a.yaw+b.yaw) ||
        hull.size()<4) return false;
    const double dx=b.x-a.x,dy=b.y-a.y;
    const double angle=std::abs(std::remainder(b.yaw-a.yaw,2.*std::acos(-1.)));
    if (angle>0.45 || dx*dx+dy*dy>3.5*3.5) return false;
    // Project onto initial vehicle axes. Minkowski sum of the actual asymmetric
    // body, interval of base_link positions and a disk bounding corner rotation.
    // The rotation bound includes the continuum between poses, not just samples.
    const double c=std::cos(a.yaw),s=std::sin(a.yaw);
    const double ds=c*dx+s*dy, dt=c*dy-s*dx;
    const double extra=pad+std::hypot(std::max(front,rear),half)*angle;
    const double l=std::min(0.,ds)-rear-extra,r=std::max(0.,ds)+front+extra;
    const double down=std::min(0.,dt)-half-extra,up=std::max(0.,dt)+half+extra;
    bool before=true,after=true,left=true,right=true;
    for (auto q:hull) {
      const double u=c*(q.x-a.x)+s*(q.y-a.y),v=c*(q.y-a.y)-s*(q.x-a.x);
      if (!std::isfinite(u+v)) return false;
      before &= u<l; after &= u>r; left &= v>up; right &= v<down;
      if(!(before||after||left||right))return false;
    }
    return true;
  }
};
} // namespace
