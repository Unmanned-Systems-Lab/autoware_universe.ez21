// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>
namespace autoware::behavior_path_planner::native_clip {
// Independent of the five-reading geometry check. This can only veto treating
// a real track as stationary. Units are map metres and source nanoseconds.
class Motion86 {
  struct Fix { int64_t ns; double x,y; };
  static constexpr int64_t group=500000000LL, gap=550000000LL;
  static constexpr int64_t rest=8000000000LL;
  std::deque<Fix> history_;
  int64_t first_yes_=0, last_yes_=0;
  unsigned votes_=0;
  bool moving_=false;
  static double median(std::vector<double> & a){
    std::sort(a.begin(),a.end());
    return (a[a.size()/2]+a[(a.size()-1)/2])*.5;
  }
  bool center(int64_t t,Fix & q) const {
    std::vector<double> x,y;
    for(auto it=history_.rbegin();it!=history_.rend() && it->ns>t;++it) {
      if(it->ns<=t+group){x.push_back(it->x);y.push_back(it->y);}
    }
    if(x.size()<3)return false;
    q=Fix{t,median(x),median(y)};
    x.clear();
    for(auto it=history_.rbegin();it!=history_.rend() && it->ns>t;++it){
      if(it->ns<=t+group)x.push_back(std::hypot(it->x-q.x,it->y-q.y));
    }
    return median(x)<=.12;
  }
  bool progressing(int64_t stamp, int64_t span) const {
    if(history_.empty()||stamp-history_.front().ns<span-300000000LL)return false;
    Fix a{},b{},c{};
    if(!center(stamp-span,a) || !center(stamp-group,c))return false;
    const auto dx=c.x-a.x,dy=c.y-a.y;
    const auto d=std::hypot(dx,dy);
    if(!(d>=.32) || !center(stamp-(span+group)/2,b))return false;
    const auto along=((b.x-a.x)*dx+(b.y-a.y)*dy)/d;
    const auto across=((b.x-a.x)*dy-(b.y-a.y)*dx)/d;
    return along>=.07 && d-along>=.07 && std::abs(across)<=.14;
  }
  bool settled(int64_t now) const {
    if(now-last_yes_<rest || history_.empty()||now-history_.front().ns<rest)return false;
    std::array<Fix,16> centers{};
    for(size_t j=0;j<centers.size();++j){
      auto & q=centers[j];
      if(!center(now-(static_cast<int64_t>(j)+1)*group,q))return false;
      for(size_t i=0;i<j;++i)
        if(std::hypot(q.x-centers[i].x,q.y-centers[i].y)>.22)return false;
    }
    return true;
  }
public:
  int64_t latest=0;
  bool moving()const{return false;} // OFFLINE ONLY. Ignore Motion86 votes in this isolated A-B replay.
  void breakSeries(){history_.clear();votes_=0;first_yes_=0;}
  void observe(int64_t t,double x,double y){
    if(t<=latest||!std::isfinite(x)||!std::isfinite(y))return;
    if(t-latest>gap)breakSeries();
    latest=t;
    history_.push_back({t,x,y});
    while(history_.size()>160 || t-history_.front().ns>rest+group)history_.pop_front();
    if(progressing(t,1500000000LL)||progressing(t,3000000000LL)){
      if(!votes_)first_yes_=t;
      ++votes_;
      if(votes_>=3&&t-first_yes_>=180000000LL){moving_=true;last_yes_=t;}
    }else{
      votes_=0;
      if(moving_ && settled(t)) moving_=false;
    }
  }
};
}
