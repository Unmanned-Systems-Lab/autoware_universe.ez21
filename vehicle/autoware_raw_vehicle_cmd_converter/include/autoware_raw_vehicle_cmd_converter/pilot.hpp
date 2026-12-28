// G8.6 D-gear taper. Cap discretionary demand only; never override the power veto.
#pragma once
#include <cmath>
#include <algorithm>
namespace g8 {
struct Cruise{
 double prev=0.,dwell=0.,flat=0.;
 void reset(){*this={};}
 // speed, target and acceleration in SI; throttle as fraction.
 double shape(double limit,const g6::Evidence&e,double dt,double v,double target,double acc,
 double filt,double tg_filter,double prevOut,double demand,double earned,double top,
 double step_down,bool &reject){
  double km=3.6*target;
  // Reject a genuine falling reference, stale/unconfirmed geometry, and any veto.
  if(!std::isfinite(dt+v+target+acc+limit+prevOut+demand) ||
     dt<=0||dt>.20||v<1.6||target<=5.01/3.6||target-v<=.28||acc<=0||
     demand<=.40||limit<=.40||prevOut<.39999) {reset();return limit;}
  if(!e.ok()) {reset();return limit;}
  double dent=top-km;
  dwell=(dent>.035)?dwell+dt:0.;
  if(reject && earned>=1.3999 && dent<.14 && 3.6*step_down<.085 && dwell<.4
       && (tg_filter-target)*3.6<.09 && target-v>.35 && e.gap>.12)reject=false;
  if(reject){reset();return std::min(limit,.40);}
  double speed=v*3.6, gap=km-speed;
  double a=std::clamp((v-filt)/.20,-2.,1.6);
  // Only throttle that the current map and every independent limit have
  // already allowed may be used. No hold, floor or increase on falling speed commands.
  const double residual=gap-std::max(.0,a)*3.6*.34;
  const double support=std::clamp(.531+.012*(speed-18.),.40,.58);
  double intent=support+e.kp8*(residual-e.reserve8)-e.kd8*std::max(0.,a);
  const double allowance=std::min({demand,limit,std::max(.40,intent)});
  // Predictive taper acts only in the discretionary range. Actual ceiling
  // and pending cuts remain authoritative on this exact sample.
  return std::min({limit,demand,std::max(allowance,prevOut-e.fall8*std::min(dt,.05))});
 }
};
}
