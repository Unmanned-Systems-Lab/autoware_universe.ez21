#pragma once
#include "handoff.hpp"
#include <cstdint>
// Straight-road qualification time only. No stored pedal demand.
// Never modifies the current speed limit, Preview's independent two-plan test, or any veto.
namespace g86 {
struct EvidenceClock {
  int mode=0,clear_count=0,event=0;
  double elapsed=0,peak=0,nearest=0,paid=0;
  int64_t plan=0;
  bool previous_clear=false;
  double lockout=0;
  void reset(){*this={};}
  void discard(int code){
    const bool pending=mode!=0;
    const double hold=lockout;
    reset();lockout=pending?.5:hold;event=pending?code:0;
  }
  bool tick(const g6::Evidence&e,double dt,bool rolling,double v,double goal,double stepdown,
            double acc,double prev,double timer,double old_peak,double start,double demand) {
    event=0;lockout=std::max(0.,lockout-dt);
    if (e.flags<25) {reset();return false;}
    const double km=goal*3.6,delta=stepdown*3.6;
    const bool good=dt>0 && dt<=.2 && rolling && start>=5. && acc>0. && prev>=.39999 &&
      demand>=.39999 && v>=1.6 && goal-v>.35 && km>5.01 && e.stamp86>0 &&
      e.geometry86 && e.authorized && e.fresh &&
      std::isfinite(km+v+acc+prev+delta+e.gap+e.stop+e.heading+e.angle+e.yaw_curv+e.lateral) &&
      e.stop>=15. && e.gap>.35 && e.angle>=0 && e.angle<=3. && std::abs(e.heading)<=3. &&
      e.yaw_curv>=0 && e.yaw_curv<=.010 && e.lateral>=0 && e.lateral<=.45;
    if(!good){discard(4);return false;}
    const bool ready=e.ok() && demand>.40;
    const bool armed=previous_clear&&prev>.40001&&timer>=1.39999&&old_peak>0.&&lockout<=0.;
    previous_clear=ready;
    if(!mode && armed){
      const double dent=old_peak-km;
      // A one-frame setpoint step may freeze credit, but the old step veto
      // must still cut power on that very sample. A second larger fall cancels it.
      if((e.flags==25||e.flags>=27)&&ready&&dent<=.20 && delta<=.20 &&
         (dent>=.14 || delta>=.085)) mode=1;
      if((e.flags>=26)&&e.tail86 && dent<=.035 && delta<=.035)mode=2;
      if(mode){paid=timer;peak=old_peak;nearest=e.stop;plan=e.stamp86;}
    }
    if(!mode)return false;
    elapsed+=dt;
    if(e.stamp86<plan || e.stamp86-plan>150000000 || elapsed>.30 ||
       delta>(mode==1?.20:.035) || peak-km>(mode==1?.20:.035)) {
      discard(5);return false;
    }
    // While a dip persists, or the speed-tail veto is still real, never award new time.
    if(mode==1 && !ready){discard(6);return false;}
    if(mode==2 && e.tail86){
      if(clear_count){discard(6);return false;}
      plan=e.stamp86;event=2;return false;
    }
    if(mode==1 && (peak-km>.035 || delta>.035)) {
      if(clear_count){discard(6);return false;}
      plan=e.stamp86;event=1;return false;
    }
    if(!e.current || e.stop<nearest || demand<=.40){discard(6);return false;}
    if(e.stamp86>plan){plan=e.stamp86;++clear_count;}
    event=mode;
    if(clear_count<2 || !ready)return false;
    const bool restore=paid>=1.39999;
    discard(3);
    return restore;
  }
};
}