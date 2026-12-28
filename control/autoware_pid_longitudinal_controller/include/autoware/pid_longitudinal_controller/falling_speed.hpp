#pragma once
#include <algorithm>
#include <cmath>
namespace ccar {
// In DRIVE, before the PID feedback and jerk clamps, only with positive net effort.
class FallingSpeed {
  double filtered_=0.;
  bool active_=false;
public:
  void reset(){active_=false;}
  double update(bool enable,double dt,double v,double goal,double raw){
    if(!enable || !std::isfinite(v+goal+raw+dt) || dt<=0 ||dt>.20 ||
       v<=.10 || raw<=0. || goal<=v){ reset();return 0.;}
    if(!active_)filtered_=v;
    active_=true;
    filtered_+=dt/(.20+dt)*(v-filtered_);
    auto sat=[](double x){return std::clamp(x,0.,1.);};
    // SI values except the smooth target-speed band in km/h. No integrator.
    const double loss=(filtered_-v)/.20;
    const double gap=goal-v;
    const double head=sat((gap-.10)/.17)*sat((v-.10)/.07);
    const double band=sat((goal*3.6-1.6)/.35)*sat((4.5-goal*3.6)/.45);
    const double low=sat((2.6-goal*3.6)/.4);
    return band*((1.-low)*std::min(raw,0.10)*head*sat(loss/.145)
       +low*std::min(raw*2.,0.16)*sat((gap-.055)/.09)*sat((v-.10)/.07)*sat((loss-.03)/.12));
  }
};
}
