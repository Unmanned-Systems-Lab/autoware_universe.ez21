// G8.1. This object can keep qualification time only.
// It cannot issue a pedal request. The caller always applies the latest instantaneous ceiling.
#pragma once
#include <algorithm>
#include <cmath>
#include "handoff.hpp"
namespace g81 {
struct Grant { bool count=false, pause=false, clear=false; };
struct Timer {
 double low_age=0., coast_age=0., held=0.;
 bool changed=false, waiting=false;
 int reason=0;
 void reset() { *this={}; }
 Grant decide(const g6::Evidence &e,double dt,double elapsed,bool rolling,double a,
              double v,double target,double step_down,double filtered_target,
              double request,double cap,double previous,double seconds,double peak,
              bool refused) {
   reason=0;
   const bool saved=changed;
   auto drop=[&](int why) {
     reset();reason=why;return Grant{false,false,saved};
   };
   if(!rolling || !(dt>0&&dt<=.20) || elapsed<5. || a<=0 || v<1.6 ||
      target<=5.01/3.6 || target<=v || request<=.40 ||
      !std::isfinite(v+target+step_down+filtered_target+a+request+cap+elapsed+previous+seconds+peak))
     return drop(1);
   if(!e.ok()) return drop(2);
   const double km=3.6*target;
   double dent=peak-km;
   double step=3.6*step_down;
   low_age=(dent>.035 || step>.035)?low_age+dt:0.;
   // A wider freeze band grants no extra output: the 0.085 single-step veto
    // in G8 is still applied immediately. The saved time is not used until recovery.
    const bool freeze=e.flags>=12;
    bool soft=(step<(freeze?.14:.085) && dent<.14 && low_age<.40 &&
               (filtered_target-target)*3.6<(freeze?.14:.09));
   if(!soft)return drop(3);
   if(seconds<=0. || previous<.39999) return drop(4);
   // Do not preserve credit across an invalid plan, a curve, a real stop, a
   // steering/feedback veto, a deceleration request or a larger target cut.
   if(freeze){
      if(waiting && dent<=.035 && step<=.035)waiting=false;
      if(refused || waiting) {
        if(target-v>.18 && e.gap>.12 && soft && (dent>.035 || step>.035)){
          changed=waiting=true;reason=9;
          return {false,true,false};
        }
        return drop(6);
      }
    }
    if(refused) {
     if(target-v>.35 && e.gap>.12 && cap>.40 && seconds<1.39999){
       coast_age=0.;changed=true;reason=5;
       return {true,false,false};
     }
     return drop(6);
   }
   // The instantaneous taper may briefly reduce permitted pedal to 40%.
   // Freeze previously earned time only. Never retain the pedal itself.
   if(cap<=.40){
     coast_age+=dt;
     if(e.flags>=10 && seconds>=1.39999 && coast_age<=.18 && held+dt<=.28 &&
        target-v>.18 && e.gap>.12 && dent<=.035 && step<=.035){
        held+=dt;changed=true;reason=7;
        return {false,true,false};
     }
     return drop(8);
   }
   coast_age=0.;
   if(seconds>=1.39999 && previous>.40 && dent<=.035 && step<=.035){
     held=std::max(0.,held-dt*.25);
   }
   return {};
 }
};

// Reserve time to ease back toward steady traction while approaching the reference.
// Use both the instantaneous target and the minimum speed margin further ahead.
// The existing instantaneous limit and the ramp are applied independently.
inline double anticipate(double ceiling,const g6::Evidence&e,double step,double speed,
                         double filtered,double target,double previous){
 const double closing=3.6*std::clamp((speed-filtered)/.20,0.,1.6);
 const double headroom=3.6*std::min(target-speed,e.gap);
 const double reserve=headroom-e.trend_damp*closing-e.trend_gap;
 const double balance=std::clamp(.531+.012*(3.6*speed-18.),.40,.58);
 const double shape=std::max(.40,balance+e.trend_gain*reserve);
 const double taper=std::max(previous-e.trend_down*step,shape);
 return std::min(ceiling,taper);
}
}
