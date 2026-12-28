#pragma once
#include <algorithm>
#include <cmath>
#include "handoff.hpp"
// D forward straight-line response. Launch timing is independent.
namespace rise87 {
// The planning factor stream can report a wall before the final speed profile does.
// A missing feed can only disqualify the quicker slope.
struct StopView {
  int64_t stamp=0;
  double nearest=0.;
  bool valid=false;
  template<class Factors>
  void update(int64_t source, const Factors &m){
    valid=false;
    if(source<=0 || source<=stamp || m.header.frame_id!="map") return;
    stamp=source;
    nearest=1.e4;
    for(const auto &factor:m.factors){
      if(!factor.is_driving_forward || factor.control_points.empty())return;
      for(const auto &p:factor.control_points){
        const double d=p.distance;
        if(!std::isfinite(d))return;
        nearest=std::min(nearest,d);
      }
    }
    valid=true;
  }
  bool clear(int64_t now,int64_t residence,double v)const{
    if(!valid || residence<0 || residence>200000000LL || now<stamp ||
       now-stamp>200000000LL || !std::isfinite(v) || v<0.)return false;
    return nearest - v*(double(now-stamp)*1.e-9) >= std::max(25.,5.*v);
  }
};
struct Ramp {
 static constexpr double above=.15;
 // A transient missing wall must not immediately earn the faster rate.
 // Prove a continuous clear preview across distinct, fresh plans. A veto resets it.
 long long since=0,stamp=0;
 void clear(){since=stamp=0;}
 bool permit(const g6::Evidence &e,double v,bool stable){
  const long long ts=e.stamp86;
  if (!stable||!e.clear87||!e.ok()||!e.geometry86||!std::isfinite(v+e.stop)||v<=0.||
      e.stop<std::max(25.,5.*v)||ts<=0){clear();return false;}
  if(!stamp||ts<stamp||ts-stamp>150000000LL)since=ts;
  stamp=ts;
  return stamp-since>=600000000LL;
 }
 double slope(bool confirmed,double gap,double preview,double trend,double acc,double elapsed,
              double ref,double stop)const{
  if(!confirmed||!std::isfinite(above+gap+preview+trend+acc+elapsed+ref+stop)||
     elapsed<5.||ref<12./3.6||acc<=0||trend>0.||stop<15.)return .075;
  const double q=std::clamp((std::min(gap,preview)-.35)/.5,0.,1.);
  return .075+q*(std::clamp(above,.075,.15)-.075);
 }
};
}