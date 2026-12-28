// Supplementary straight-road evidence. No commands, cached throttle or changes to the trajectory.
#pragma once
#include "drive_slew.hpp"
#include <algorithm>
#include <cstdint>
#include <cstddef>
#include <cmath>

namespace c_car {
constexpr double rad = 0.017453292519943295;
enum class Road { uncertain, straight, limited };

// Trajectory headers are inherited from the beginning of the planning chain.
// Bound computation age, time since actual publication, and total age separately.
// Existing odometry, steering, gear, control and CAN deadlines are independent.
inline bool recentPlan(int64_t stamp, int64_t sent, int64_t now, int64_t resident) {
  return stamp > 0 && sent >= stamp && now >= sent && resident >= 0 &&
    sent - stamp <= 200000000 && now - sent <= 400000000 &&
    resident <= 300000000 && now - stamp <= 400000000;
}

struct Scan86 {
  // Keep geometric continuity separate from the instantaneous speed veto.
  // First restriction: 1 low plateau, 2 immediate speed, 3 curve, 4 invalid/short.
  int reason=0;
  bool straight=false;
  double edge=-1,span=0,vmin=-1,caprange=-1;
  double lateral=1.e4,heading=1.e4,gap=100.,stop=1.e4;
};
template<class Points>
Road roadAhead(const Points & pts, double x, double y, double yaw, double speed,Scan86 *obs=nullptr,double extra_horizon=0.) {
  if(obs)*obs={4,false,-1.,0.,-1.,-1.};
  bool blocked=false;
  if (pts.size()<5 || pts.size()>1500 || !std::isfinite(x) || !std::isfinite(y) ||
      !std::isfinite(yaw) || !std::isfinite(speed) || speed<0.) return Road::uncertain;
  const double horizon=std::max(extra_horizon,std::max(15.,3.*speed));
  double best=1e6, fraction=0.;
  size_t index=0;
  for (size_t j=1; j<pts.size(); ++j) {
    const auto & a=pts[j-1].pose.position;
    const auto & b=pts[j].pose.position;
    const double dx=b.x-a.x, dy=b.y-a.y;
    const double len2=dx*dx+dy*dy;
    if (!std::isfinite(len2)) return Road::uncertain;
    if (len2<1e-10) continue;
    const double u=std::clamp(((x-a.x)*dx+(y-a.y)*dy)/len2,0.,1.);
    const double ex=x-a.x-u*dx,ey=y-a.y-u*dy;
    const double d2=ex*ex+ey*ey;
    if (d2<best) { best=d2; fraction=u; index=j; }
  }
  if (!index || best>.45*.45) return Road::uncertain;
  if(obs)obs->lateral=std::sqrt(best);
  double previous=0.,prev_len=0.,arc=0.,sum=0.;
  for (size_t j=index; j<pts.size(); ++j) {
    const auto & a=pts[j-1].pose.position;
    const auto & b=pts[j].pose.position;
    const double dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy);
    const double v=std::min<double>(pts[j-1].longitudinal_velocity_mps,pts[j].longitudinal_velocity_mps);
    if (!std::isfinite(pts[j-1].longitudinal_velocity_mps) ||
        !std::isfinite(pts[j].longitudinal_velocity_mps) || len>1.5 || len<1e-5)
      return Road::uncertain;
    // Require a forward, non-stopping corridor. Never add power against
    // the local speed profile, even on a geometrically straight road.
    // ROS uses float32 velocities. Include the rounded 2 km/h plateau and
    // a 0.01 km/h buffer in the veto only; this never increases a speed cap.
    if (v<=2.01/3.6 || (arc<=std::max(4.,speed) && v<=speed+.01/3.6)) {
      if(!obs)return Road::limited;
      if(!blocked){
        obs->reason=v<=2.01/3.6 ? 1:2;
        obs->edge=arc;obs->span=len;obs->vmin=v*3.6;obs->caprange=horizon;
      }
      blocked=true;
    }
    const double angle=std::atan2(dy,dx);
    if(obs) {
      if(j==index)obs->heading=std::remainder(angle-yaw,360.*rad)/rad;
      if(arc<=std::max(4.,speed))obs->gap=std::min(obs->gap,v-speed);
      if(v<.01)obs->stop=std::min(obs->stop,arc);
    }
    if (j==index) {
      if (std::abs(std::remainder(angle-yaw,360.*rad))>3.*rad) return Road::uncertain;
    } else {
      const double turn=std::abs(std::remainder(angle-previous,360.*rad));
      sum+=turn;
      // Use unsigned direction changes so consecutive S bends cannot cancel.
      if (turn>=.010*.5*(prev_len+len) || sum>=3.*rad) {
        if(obs)*obs={3,false,arc,len,v*3.6,horizon};
        return Road::limited;
      }
    }
    previous=angle;prev_len=len;
    arc+=j==index ? (1.-fraction)*len : len;
    if (arc>=horizon){
      if(obs){obs->straight=true;if(!blocked)obs->reason=0;}
      return blocked?Road::limited:Road::straight;
    }
  }
  return Road::uncertain;
}
inline double heading(double x,double y,double z,double w) {
  const double n=x*x+y*y+z*z+w*w;
  if (!std::isfinite(n) || std::abs(n-1.)>.01) return NAN;
  return std::atan2(2.*(w*z+x*y),n-2.*(y*y+z*z));
}
inline double previewAllowance(double cmd,double measured,bool fresh,double yaw_rate,double speed,
                               Road road,bool confirmed) {
  const double baseline=straightAllowance(cmd,measured,fresh);
  if (road==Road::limited) return 0.;
  if (road!=Road::straight || !confirmed || !fresh || !std::isfinite(cmd) ||
      !std::isfinite(measured) || !std::isfinite(yaw_rate) || std::abs(yaw_rate)>=3.*rad ||
      speed<=.6 || !std::isfinite(speed) ||
      std::abs(cmd-measured)>1.5*rad) return baseline;
  // The same angular rate represents a tighter turn at low speed.
  // Blend out extra authority below the smoother's 0.02/m curve threshold.
  const double observed=std::abs(yaw_rate)/speed;
  const double weight=std::clamp((.015-observed)/.005,0.,1.);
  const double largest=std::max(std::abs(cmd),std::abs(measured));
  return std::max(baseline,weight*std::clamp((3.5*rad-largest)/(.5*rad),0.,1.));
}
class Preview {
  int64_t last_=0;
  bool confirmed_=false;
public:
  // Supplemental scan only. Never replace the existing Preview::apply veto.
  template<class Points>
  g6::Evidence qualification(const Points& pts, int64_t stamp,int64_t sent,int64_t now,
      int64_t residence,double x,double y,double yaw,double speed,double cmd,double report,
      bool fresh,double yaw_rate,double elapsed,bool moved) const {
    g6::Evidence e; e.flags=27;
    e.fresh=fresh && recentPlan(stamp,sent,now,residence);
    if(!e.fresh ||
       !std::isfinite(speed+cmd+report+yaw_rate+elapsed) || speed<=.60 ||
       elapsed<5. || !moved)return e;
    Scan86 s;
    const auto road=roadAhead(pts,x,y,yaw,speed,&s);
    if(!s.straight)return e;
    e.kp8=.052;e.kd8=0.;e.reserve8=.1;e.fall8=.065;
    e.trend_gain=.05;e.trend_gap=0.;e.trend_damp=.12;e.trend_down=.21;
    e.angle=std::max(std::abs(cmd),std::abs(report))/rad;
    e.yaw_curv=std::abs(yaw_rate)/speed;
    e.current=road==Road::straight;e.confirmed=confirmed_ && last_==stamp;
    e.lateral=s.lateral;e.heading=s.heading;e.stop=s.stop;e.gap=s.gap;
    // Called inside the existing AUTO, DRIVE, positive request, no-brake branch.
    // CAN feedback/limit enforcement remains in the final chassis interface.
    e.authorized=e.fresh && std::abs(cmd-report)<=1.5*rad && std::abs(yaw_rate)<3.*rad &&
      s.stop>=15. && speed<27./3.6;
    e.stamp86=stamp;e.geometry86=s.straight;
    // Longer look-ahead qualifies only the faster rise. Missing horizon, a bend,
    // a stop or invalid geometry falls back to the original rise rate.
    e.clear87=e.ok() && roadAhead(pts,x,y,yaw,speed,nullptr,
      std::max(25.,5.*speed))==Road::straight;
    e.tail86=s.reason==1 && s.edge>=s.caprange-.55 && s.stop>=15.;
    return e;
  }
  bool confirmsStraight() const { return confirmed_; }
  void reset() {last_=0; confirmed_=false;}
  template<class Points>
  double apply(const Points & pts, int64_t stamp,int64_t sent,int64_t now,int64_t residence,
               double x,double y,double yaw,double speed,double cmd,double report,
               bool fresh,double yaw_rate) {
    if (!recentPlan(stamp,sent,now,residence) || !fresh || stamp<last_) {
      reset();
      return straightAllowance(cmd,report,fresh);
    }
    const Road state=roadAhead(pts,x,y,yaw,speed);
    if (state!=Road::straight) reset();
    else if (stamp!=last_) {
      confirmed_=last_>0 && stamp-last_<=150000000;
      last_=stamp;
    }
    return previewAllowance(cmd,report,fresh,yaw_rate,speed,state,confirmed_);
  }
};
} // namespace c_car
