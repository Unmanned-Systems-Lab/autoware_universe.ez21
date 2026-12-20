// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace autoware::behavior_path_planner::canopy98 {
struct Profile {
  double x{},y{},z{},radius{},road{},floor{};
};
struct Track {
  int64_t first{},last{};
  double x{},y{},z{};
  unsigned n{};
  // Re-evaluating the same source cannot manufacture evidence.
  bool observe(int64_t ns, const Profile & p) {
    if (ns<=0 || ns<last) { *this={}; return false; }
    const bool consistent=std::hypot(p.x-x,p.y-y)<=.8 && std::abs(p.z-z)<=.65;
    if (ns==last) { if(!consistent)*this={}; return consistent && n>=3 && last-first>=150000000; }
    if (!n || ns-last>300000000 || !consistent) { first=ns; n=0; }
    ++n; last=ns; x=p.x;y=p.y;z=p.z;
    return n>=3 && last-first>=150000000;
  }
};
struct Memory {
  std::unordered_map<std::string,Track> tracks;
  std::unordered_set<std::string> omit;
  int64_t last{};
  void clear() {tracks.clear();omit.clear();last=0;}
};
// Use the height of the local path, not a fixed map Z. Evaluate the upper
// road envelope across the footprint, including any nearby crossing segments.
// Missing, discontinuous or multi-level support is never free space.
template<class Points>
bool overhead(const Points & pts, double roof, Profile & q) {
  if (pts.size()<2 || !std::isfinite(roof) || !(roof>0. && roof<10.) ||
      !std::isfinite(q.x+q.y+q.z+q.radius) || !(q.radius>0. && q.radius<=5.))return false;
  double mn=std::numeric_limits<double>::infinity(),mx=-mn,nearest=1.e20;
  const double reach=6.5+q.radius;
  for(size_t j=1;j<pts.size();++j) {
    const auto &a=pts[j-1].point.pose.position;
    const auto &b=pts[j].point.pose.position;
    if(!std::isfinite(a.x+a.y+b.x+b.y))return false;
    if(std::min(a.x,b.x)>q.x+reach || std::max(a.x,b.x)<q.x-reach ||
       std::min(a.y,b.y)>q.y+reach || std::max(a.y,b.y)<q.y-reach)continue;
    const double dx=b.x-a.x,dy=b.y-a.y,sq=dx*dx+dy*dy;
    if (sq<1.e-8)continue;
    const double t=std::clamp(((q.x-a.x)*dx+(q.y-a.y)*dy)/sq,0.,1.);
    const double r=std::hypot(q.x-a.x-t*dx,q.y-a.y-t*dy);
    if (r>reach) continue;
    if (sq>12.25 || !std::isfinite(a.z+b.z) || std::abs(b.z-a.z)>.2*std::sqrt(sq)+.02)return false;
    nearest=std::min(nearest,r);
    mn=std::min({mn,a.z,b.z});mx=std::max({mx,a.z,b.z});
  }
  if (nearest>6.25 || !std::isfinite(mx) || mx-mn>.75)return false;
  q.road=mx;
  // Trial only. Extra provision for cross-slope and uncertain flat-map grade.
  q.floor=mx+roof+.50+.05*(nearest+q.radius);
  return q.z>q.floor;
}
}  // namespace
