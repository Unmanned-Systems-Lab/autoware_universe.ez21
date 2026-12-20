// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <boost/geometry.hpp>
#include <cmath>
#include <vector>
#include <limits>
#include <algorithm>
namespace autoware::behavior_path_planner::native_clip
{
namespace sweep87
{
namespace bg = boost::geometry;
using P = bg::model::d2::point_xy<double>;
using Poly = bg::model::polygon<P>;
struct Pose {double x,y,yaw;};
struct Body {
  double front,rear,half;
  double radius() const {return std::hypot(std::max(front,rear),half);}
  bool valid() const {return front>0 && rear>0 && half>0 && std::isfinite(front+rear+half);}
};
inline double turn(Pose a,Pose b) {return std::abs(std::remainder(a.yaw-b.yaw,2*M_PI));}
inline bool valid(Pose a){return std::isfinite(a.x+a.y+a.yaw);}
inline double gap(Pose a,Pose b){return std::hypot(a.x-b.x,a.y-b.y);}
struct Sweep {
  struct Step {Poly poly; double sag; double xmin,ymin,xmax,ymax;};
  std::vector<Step> steps;
  double minimum=std::numeric_limits<double>::infinity();
  bool segment(Body body,Pose a,Pose b){
    if(!body.valid() || !valid(a) || !valid(b) || turn(a,b)>.45 || gap(a,b)>3.5)return false;
    bg::model::multi_point<P> vertices;
    for(auto p:{a,b}) {
      const auto c=std::cos(p.yaw),s=std::sin(p.yaw);
      for(double x:{body.front,-body.rear})for(double y:{body.half,-body.half})
        vertices.emplace_back(p.x+x*c-y*s,p.y+x*s+y*c);
    }
    // Linear translation plus shortest-angle interpolation. The chord misses
    // a rotating corner by no more than the sagitta of its circular arc.
    Step t{};
    t.sag=body.radius()*(1.-std::cos(.5*turn(a,b)));
    bg::convex_hull(vertices,t.poly);
    if(t.poly.outer().size()<4 || !(bg::area(t.poly)>0.))return false;
    bg::model::box<P> box;
    bg::envelope(t.poly,box);
    t.xmin=box.min_corner().x();t.ymin=box.min_corner().y();
    t.xmax=box.max_corner().x();t.ymax=box.max_corner().y();
    steps.emplace_back(std::move(t));
    return true;
  }
  bool path(Body body,Pose ego,const std::vector<Pose>& line){
    if(!valid(ego)||line.size()<2)return false;
    size_t k=0;
    double len=0.;
    for(size_t i=0;i<line.size();++i){
      if(!valid(line[i]))return false;
      if(gap(line[i],ego)<gap(line[k],ego))k=i;
      if(i && !segment(body,line[i-1],line[i]))return false;
    }
    for(size_t i=k+1;i<line.size();++i)len+=gap(line[i-1],line[i]);
    return len>=8.0 && segment(body,ego,line[k]);
  }
  // AABB lower bound only prunes distant steps. Never convexify the obstacle
  // or connect unrelated vertices across observations. Treat contact as blocked.
  bool test(const Poly& obstacle,double required,double motion){
    if(steps.empty() || !(required>=.30 && motion>=0.) || !std::isfinite(required+motion)
       || !bg::is_valid(obstacle) || !(bg::area(obstacle)>0.))return false;
    bg::model::box<P> box;
    bg::envelope(obstacle,box);
    for(const auto & t:steps){
      const auto lower=std::max({box.min_corner().x()-t.xmax,t.xmin-box.max_corner().x(),
        box.min_corner().y()-t.ymax,t.ymin-box.max_corner().y(),0.})-t.sag-motion;
      if(lower>=minimum && minimum>required+1.e-6)continue;
      const auto d=bg::distance(t.poly,obstacle)-t.sag-motion;
      if(!std::isfinite(d))return false;
      minimum=std::min(minimum,d);
      if(!(d>required+1.e-6))return false;
    }
    return true;
  }
};
}  // namespace sweep87
}  // namespace autoware::behavior_path_planner::native_clip
