// G8.5. No floor, extra integrator, change to authorization or to slew.
#pragma once
#include "handoff.hpp"
namespace g85 {
inline double cap(double allowed,const g6::Evidence& e,double step,double v,double filtered,
                  double target,double previous,double step_down,double acc){
 if(!e.ok() || e.flags<14 || step<=0 || step>.05 || step_down>.000001 ||
    !std::isfinite(v+filtered+step+target+previous+step_down+acc+allowed) ||
    v<3.8 || target<5. || v>=target || acc<=0 || allowed<=.40 || previous<.39999)
    return allowed;
 // Lead the hard 320 ms taper. A falling measured speed restores the
 // untrimmed request through the existing 7.5 percentage points/s limiter.
 const double rise=std::clamp(3.6*(v-filtered)/.20,0.,5.5);

 // Increase anticipation only after the vehicle is already close, and
 // drop the extra taper if the measured acceleration dies away.
 const double gap=3.6*std::min(target-v,e.gap);
 const double near=std::clamp((4.0-gap)/1.8,0.,1.);
 const double horizon=e.flags>=21 ? (.45+.15*(e.flags>=25?3:e.flags-20)*near) : e.flags==18?.45:e.flags==19?.50:e.flags==20?.55:e.flags==14?.60:e.flags==15?.85:e.flags==16?1.10:1.35;
 const double ahead=gap-horizon*rise;
 const double support=std::clamp(.531+.012*(3.6*v-18.),.49,.58);
 const double trim=std::clamp(support+.036*(ahead-.30),.49,.90);
 const double blend=std::clamp((v-3.8)/.65,0.,1.)*std::clamp(rise/.65,0.,1.);
 const double soft=allowed-std::max(0.,allowed-trim)*blend;
 return std::min(allowed,std::max(soft,previous-(e.flags>=21 ? .15+.12*near:.15)*step));
}
}