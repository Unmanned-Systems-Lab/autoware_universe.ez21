// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "receipt_history.hpp"
#include <autoware_perception_msgs/msg/shape.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
namespace autoware::behavior_path_planner::native_clip
{
// Compare the same face of each *oriented* box in one road frame.
// Extrema are conservative. A small or missed return cannot remove an edge.
struct RoadWindow {
  double s0=1.e9, s1=-1.e9, d0=1.e9, d1=-1.e9;
  double common0=-1.e9, common1=1.e9, inner0=-1.e9, inner1=1.e9;
  double first=0., last=0.;
  // Raw geometry eligibility is distinct from permission to move a boundary.
  bool geometry_ready=false;
  bool build(const std::vector<Reading> & samples, double x,double y,double yaw,int side) {
    *this=RoadWindow{};
    if(samples.size()<4 || samples.size()>5 || (side!=1 && side!=-1) ||
       !std::isfinite(yaw) || !std::isfinite(x) || !std::isfinite(y)) return false;
    const double u=std::cos(yaw), v=std::sin(yaw);
    bool initial=true;
    for (const auto & r : samples) {
      // For POLYGON the independent receipt reader stores a containing box
      // in the object's own frame. Never mix types within a reviewed series.
      using ShapeMsg = autoware_perception_msgs::msg::Shape;
      if (r.label!=0 || r.shape!=samples.front().shape ||
          (r.shape!=ShapeMsg::BOUNDING_BOX && r.shape!=ShapeMsg::POLYGON) ||
          r.id!=samples.front().id ||
          !std::isfinite(r.x) || !std::isfinite(r.y) || !std::isfinite(r.yaw) ||
          !(r.speed>=0 && r.speed<=0.28) || !(r.dx>0 && r.dy>0 && r.dz>0) ||
          !std::isfinite(r.dx+r.dy+r.dz)) return false;
      const double c=std::abs(std::cos(r.yaw-yaw)),s=std::abs(std::sin(r.yaw-yaw));
      const double a=u*(r.x-x)+v*(r.y-y), b=side*(u*(r.y-y)-v*(r.x-x));
      const double da=.5*(c*r.dx+s*r.dy), db=.5*(s*r.dx+c*r.dy);
      if (!(b-db>History::side_band_m)) return false;
      s0=std::min(s0,a-da); s1=std::max(s1,a+da);
      d0=std::min(d0,b-db); d1=std::max(d1,b+db);
      common0=std::max(common0,a-da); common1=std::min(common1,a+da);
      inner0=std::max(inner0,b-db); inner1=std::min(inner1,b+db);
      if(initial) first=b-db;
      initial=false; last=b-db;
    }
    geometry_ready=true;
    // All footprints need common support on BOTH axes. Same consistency
    // limits as History::settled, measured on the collision-facing support.
    return common1>common0 && inner1>inner0 && inner0-d0<History::displacement_m &&
           std::abs(last-first)<=.32;
  }
  // Check all current extrema including margins in the same road frame.
  // The only allowed action based on this test is to KEEP the applied clip.
  // Its convex half-planes must contain the complete padded window and every
  // vertex of the new native constraint. Invalid, degenerate and open rings fail.
  template<class Ring>
  bool encloses(const Ring & held, const Ring & fresh,
                double x, double y, double yaw, int side, double pad) const
  {
    if (!geometry_ready || held.size()<4 || fresh.size()<4 || !(pad>=0.) ||
        !std::isfinite(x+y+yaw+pad+s0+s1+d0+d1) || !(s0<s1 && d0<d1) ||
        (side!=1 && side!=-1)) return false;
    const auto closed=[](const auto & r) {
      return r.front().x()==r.back().x() && r.front().y()==r.back().y();
    };
    if (!closed(held) || !closed(fresh)) return false;
    // Clip boxes should have a small fixed number of vertices. Avoid quadratic
    // work for detailed polygons. The caller also checks validity and holes.
    if (held.size()>32 || fresh.size()>32) return false;
    const double c=std::cos(yaw), s=std::sin(yaw);
    double sum=0.;
    for(size_t i=1; i<held.size(); ++i)
      sum+=held[i-1].x()*held[i].y()-held[i-1].y()*held[i].x();
    if(!std::isfinite(sum) || std::abs(sum)<1.e-8) return false;
    const double sign=sum>0.?1.:-1.;
    for(size_t i=1; i<held.size(); ++i) {
      const auto & origin=held[i-1];
      const double dx=held[i].x()-origin.x(), dy=held[i].y()-origin.y();
      if (!(std::hypot(dx,dy)>1.e-8)) return false;
      const auto inside=[&](double a,double b){
        const auto det=sign*(dx*(b-origin.y())-dy*(a-origin.x()));
        return std::isfinite(det) && det>=0.;
      };
      for(const auto & p:held) if(!inside(p.x(),p.y())) return false;
      for(const auto & p:fresh) if(!inside(p.x(),p.y())) return false;
      for(double a : {s0-pad,s1+pad}) for(double b : {d0-pad,d1+pad})
        if(!inside(x+c*a-s*side*b,y+s*a+c*side*b)) return false;
    }
    return true;
  }
};
} // namespace
