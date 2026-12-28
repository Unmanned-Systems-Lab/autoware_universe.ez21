// C-Car D-gear demand shaping. The brake path remains separate.
#pragma once
#include <algorithm>
#include <cmath>
#include "forward_pedal.hpp"
#include "launch_five.hpp"
#include "bend_three.hpp"
#include "handoff.hpp"
#include "pilot.hpp"
#include "rise87.hpp"
#include "approach85.hpp"
#include "evidence86.hpp"
#include "recovery.hpp"
namespace c_car {
constexpr double kCruiseMax = .60;  // original G3 control envelope
constexpr double kG4Max = .70;
constexpr double kTrialMax = .90;
constexpr double kMapEnd = .53;
inline bool allowHighRange(
  double original, double mapped, double corrected, double velocity, double speed,
  double target, double acc, double elapsed, bool moved, bool straight, double allowance,
  double cmd, double feedback, double rate, double cfg)
{
  // No extrapolated row in the start, low speed, turn, lift or degraded branches.
  return std::isfinite(cfg) && cfg > kMapEnd && cfg <= kTrialMax &&
    moved && elapsed >= 5. && velocity >= 1.6 && speed >= 1.6 && target > 5.01 / 3.6 &&
    target - speed > .28 && acc > 0. && straight && allowance >= .999999 &&
    original >= kMapEnd && mapped >= kMapEnd && corrected >= kMapEnd &&
    std::max(std::abs(cmd),std::abs(feedback)) <= .05235987756 &&
    std::abs(cmd-feedback) <= .02617993878 && std::abs(rate) < .05235987756 &&
    std::abs(rate) <= .010 * speed;
}
constexpr double kNormalMax = .40;
// Preserve the validated low-speed tuning. For higher targets only, require
// small commanded AND reported tire angles. Scale the extra allowance back
// to zero by the vehicle's turn threshold (1.98 m wheelbase, 0.02 /m).
constexpr double kTrimTargetMax = 5.01 / 3.6;
inline double straightAllowance(double command, double report, bool fresh)
{
  if (!fresh || !std::isfinite(command) || !std::isfinite(report)) return 0.;
  const double limit = std::atan(1.98 * .02);
  const double angle = std::max(std::abs(command), std::abs(report));
  return std::clamp((limit - angle) / (.10 * limit), 0., 1.);
}
class DriveSlew {
  LaunchFive launch_five_;
  BendThree bend_three_;
  g86::EvidenceClock clock86_;
  bool used86_=false; double base_time_=0.,base_peak_=0.; g8::Cruise pilot_; g81::Timer credit_;
  // Short-lived, rolling-only evidence of a substantial lift. No retained demand.
  double lift_age_ = 0.;
  double previous_peak_ = 0.;
  rise87::Ramp rise87_;
  double saturated_time_ = 0.;
  double straight_time_ = 0., straight_peak_kmh_ = 0.;
  double last_ = 0.0;
  double previous_t_ = 0.0;
  double filtered_vx_ = 0.0;
  double filtered_target_ = 0.0;
  bool valid_ = false;
  // Offline candidate. The estimate is an upper bound, never a pedal floor.
  double cruise_bias_ = 0.27;
  double goal_ref_ = 0.;
  bool cruise_ = false;
  double prior_vx_ = 0.;
  double scatter_ = 0.;
  // Low-speed trim is a ceiling, not a keep-alive or a minimum throttle.
  double exit_time_ = 0.;
  double reference_age_ = 0., reference_kmh_ = 0.;
  bool low_active_ = false;
  double low_bias_ = 0.128;
  // Two speed time constants distinguish sustained acceleration from an isolated sample.
  double short_ = 0., slow_ = 0., recent_target_ = 0.;
  bool ramping_=false;
  double descending_=0., last_target_=0.;
  double low_ref_ = 0.;
  void clearLow() { low_active_ = false; low_bias_ = .128; low_ref_ = 0.; }
  void clearCruise() {
    cruise_bias_ = 0.27;
    goal_ref_ = 0.;
    cruise_ = false;
    prior_vx_ = 0.;
    scatter_ = 0.;
  }
public:
#ifdef G8_OBSERVE
 int event86()const{return clock86_.event;}
 double paid86()const{return clock86_.paid;}
 int reason8()const{return credit_.reason;}
 double clock8()const{return straight_time_;}
 double peak8()const{return straight_peak_kmh_;}
 double hard85=0.,pre85=0.,rise85=0.;double allowance8=0.;bool refused8=false;
#endif
  void reset() { bend_three_.reset(); launch_five_.reset(); rise87_.clear(); clock86_.reset();credit_.reset();pilot_.reset(); used86_=false;base_time_=base_peak_=0.; lift_age_=previous_peak_=0.; saturated_time_=straight_time_=straight_peak_kmh_=0.; ramping_=false; exit_time_ = reference_age_ = reference_kmh_ = 0.; clearLow(); clearCruise(); filtered_vx_ = filtered_target_ = 0.; last_ = previous_t_ = 0.0; valid_ = false; }
  double update(double now, double demand, bool launch, double rate,
                double vx, double target, double acc, double elapsed, bool moved, double tested_limit = kCruiseMax, const g6::Evidence& guard = {}) {
    if (!std::isfinite(now) || !std::isfinite(demand) || !std::isfinite(rate) ||
        rate <= 0.0 || rate > 0.15 || !std::isfinite(vx) || !std::isfinite(target) ||
        !std::isfinite(acc) || !std::isfinite(elapsed) || elapsed < 0.0) {
      reset();
      return 0.0;
    }
    const double dt = valid_ ? now - previous_t_ : 0.0;
    if (dt < 0.0 || dt > 0.2) { reset(); return 0.0; }
    // The caller retains AUTO, freshness, gear, brake, map, startup and headroom gates.
    // Only a positive demand already admitted by all gates can recover faster.
    // Reset the approach estimate before measuring a new rolling interval.
    if (!valid_ || !moved || launch || vx<.10) {short_=slow_=vx; recent_target_=last_target_=target; descending_=0.;}
    if (launch) ramping_=true;
    if (elapsed>=5.) ramping_=false;
    if (std::abs(target-last_target_)>.10 || target>last_target_+.012 || target<=vx || !moved) descending_=0.;
    else if (target<recent_target_-.01) descending_=std::min(.4,descending_+dt);
    else descending_=std::max(0.,descending_-dt);
    const double step_down=last_target_-target;
    last_target_=target;
    recent_target_+=dt/(.25+dt)*(target-recent_target_);
    short_+=dt/(.06+dt)*(vx-short_);
    slow_+=dt/(.24+dt)*(short_-slow_);
    const double step = std::min(0.05, dt);
    const bool moving = valid_ && !launch && moved && elapsed>=5. && rate==.15 &&
      vx>.10 && target>=1.60/3.6 && target<=5.01/3.6;
    if (!moving) {
      lift_age_=previous_peak_=0.;
    } else {
      previous_peak_ = std::max(last_,previous_peak_-.12*dt);
      lift_age_ = std::max(0.,lift_age_-dt);
      if (previous_peak_>=.14 && previous_peak_-last_>=.07 && last_<.13) {
        lift_age_=.90;
        previous_peak_=last_;
      }
    }
    double upper = !valid_ && launch ? 0.15 : last_ + step * rate;
    const bool rolling = valid_ && !launch && moved && elapsed >= 5.0 &&
      vx >= 0.10 && target > 0.60 && target - vx > 0.03 && acc > 0.0 &&
      demand > last_ && rate == 0.15;
    // A lift during established forward travel can straddle the 0.60 m/s seam.
    // Compare both signals over the SAME horizon. Even a falling reference
    // may need recovery if the measured speed is dropping markedly faster.
    // No fast recovery on a sharp target drop, launch, zero demand or braking.
    const auto unit=[](double x){return std::clamp(x,0.,1.);};
    const double deficit=target-vx;
    const double fall=filtered_vx_-vx;
    const double target_fall=filtered_target_-target;
    double catchup=0.;
    if (moving && lift_age_>0. && last_<.18 && dt>0. &&
        acc>0. && demand>last_ && deficit>.08 && fall>0. && short_<slow_ &&
        step_down<.10 && target_fall<.10 && target>=1.90/3.6) {
      const double falling=unit((fall-.015)/.115)*unit((slow_-short_)/.08);
      const double losing=unit((fall-target_fall-.01)/.065);
      const double room=unit((deficit-.08)/.15);
      catchup=falling*losing*room*unit(lift_age_/.20)*
              unit((.10-target_fall)/.05)*unit((target*3.6-1.90)/.10);
    }
    if (catchup>0. && last_<.15) {
      // Respect the established 2 km/h refill slope. Blend the extra
      // allowance only above the low-speed band; retain the same trigger.
      const double extra=.15+.15*unit((target-.60)/.40);
      const double slope=rate+extra*catchup;
      const double fast=std::min(step,(.15-last_)/slope);
      upper=last_+fast*slope+(step-fast)*rate;
    }
    if (rolling && last_ < 0.22) {
      const double strength=unit((target-.60)/.40);
      const double recovery_rate=rate+.30*strength;
      const double fast=std::min(step,(.22-last_)/recovery_rate);
      upper=std::max(upper,last_+fast*recovery_rate+(step-fast)*rate);
    }
    // When both speeds are rising, back off before the full cut. Only trim
    // already admitted demand. The hard equality and brake cuts are unchanged.
    if (valid_ && moved && !launch && elapsed>=2. && target>.60 &&
        target<=5.01/3.6 && vx>.35 && rate==.15 && target>vx &&
        target>recent_target_+.02 && acc>0. && demand>0.) {
      const double approach=std::clamp((vx-short_)/.06,0.,1.6);
      const double rise=std::clamp((target-recent_target_)/.25,0.,1.);
      const double lead=std::max(0.,approach-.5*rise);
      const double blend=std::clamp((approach-.28)/.4,0.,1.);
      const double forecast=target-vx-.19*lead;
      const double taper=std::clamp(.21+.45*forecast,.115,.40);
      upper=std::min(upper,.40+blend*(taper-.40));
    }
    // On faster straights, taper *before* reaching the target, never delay a cut.
    // No extra taper for targets up to 2.16 km/h or during startup.
    if (!valid_ || !moved || elapsed < 5.0) filtered_vx_ = vx;
    // Discard rise history on a downward reference step beyond the existing deadband.
    if (!valid_ || !moved || launch || elapsed < 5.0 || demand <= 0. ||
        rate != .15 || vx < .10 || acc <= 0. || target <= vx ||
        3.6 * target < reference_kmh_ - .035) {
      filtered_target_ = target;
    }
    filtered_target_ += (dt / (.20 + dt)) * (target - filtered_target_);
    filtered_vx_ += (dt / (0.20 + dt)) * (vx - filtered_vx_);
    // Only the forward cruise path below may use the extra calibrated demand.
    // Never increase the old approach taper, even before the equality cutoff.
    double cruise_limit = kNormalMax;
#ifdef G8_OBSERVE
      hard85=pre85=0.;rise85=(vx-filtered_vx_)*18.;
#endif
    if (moved && elapsed >= 5.0 && rate == 0.15 && target > 0.60 && vx >= 0.10) {
      const double closing = (vx - filtered_vx_) / 0.20;
      const double max_band = std::clamp(0.35 * (target - 0.60), 0.03, 0.28);
      const double band = std::clamp(0.32 * closing, 0.03, max_band);
      const double fraction = std::clamp((target - vx) / band, 0.0, 1.0);
      if (valid_ && !launch && acc > 0. && vx > .60 && target >= 1.25 &&
          demand > kNormalMax && fraction >= 1.0) {
        // Blend out the extra margin when the gap is closing. The quantities here
        // are speed differences in km/h. Do not raise the 2 km/h turn ceiling.
        const double reserve = 3.6 * (target - vx - .32 * std::max(0., closing));
        const double factor = std::clamp((reserve - .35) / .65, 0., 1.) *
          std::clamp((target * 3.6 - 4.5) / .5, 0., 1.);
        // Allow additional demand on stable targets from 5 km/h up. Blend it out below
        // 4 km/h so it cannot boost a low-speed restart or carry into a turn.
        const double rolling_factor =
          std::clamp((std::min(vx, filtered_vx_) * 3.6 - 3.6) / (4. - 3.6), 0., 1.) *
          std::clamp((target * 3.6 - 4.99) / .01, 0., 1.);
        const double max_here = demand > kMapEnd && std::isfinite(tested_limit)
          ? std::clamp(tested_limit,kCruiseMax,kTrialMax) : kCruiseMax;
        // Keep the G4 approach taper and every demand through 70% unchanged.
        // Only the excess request can use the extrapolated range. Fade that
        // excess out before the G4 taper starts, without delaying any cut.
        cruise_limit += (std::min(max_here, kG4Max) - kNormalMax) * factor * rolling_factor;
        if (max_here > kG4Max && demand > kG4Max && factor == 1. && rolling_factor == 1.) {
          const double extra = std::min(max_here, demand) - kG4Max;
          cruise_limit += extra * std::clamp((reserve - 1.) / .65, 0., 1.);
        }
      }
      upper = std::min(upper, cruise_limit * fraction);
#ifdef G8_OBSERVE
      hard85=cruise_limit*fraction;
#endif
    }
    // Low-speed rolling cruise only, 1.6 to 2.16 km/h. SI at the interface.
    // Disable on a new launch, a commanded cut, a lower reference or stale samples.
    const double kmh = 3.6 * target;
    if (!valid_ || std::abs(reference_kmh_ - kmh) > .035) {
      reference_kmh_ = kmh; reference_age_ = 0.;
    } else {
      reference_age_ += step;
    }
    // Above the low-speed trim band, a rising target is expected. Qualify
    // sustained saturation independently of the low-speed steady-state timer.
    // Demand above .40 already requires fresh, straight command AND feedback.
    if (target > kTrimTargetMax) {
      const bool recover86=clock86_.tick(guard,dt,valid_ && !launch && moved,vx,target,step_down,
        acc,last_,straight_time_,straight_peak_kmh_,elapsed,demand);
      if(recover86 && guard.ok() && cruise_limit>kNormalMax){
        straight_time_=1.40;straight_peak_kmh_=kmh;
        credit_.reset();pilot_.reset();
      }
      // Keep independent G4 time. Only current G4 demand, direction and taper
      // enter this counter. Never transfer G8.6 credit into a fallback.
      // Expired, missing or out-of-order data cannot keep G4 time either.
      // A lost live qualification while boosting starts a full new interval.
      const bool lose_time = used86_ && (!guard.fresh || (last_>kNormalMax && !guard.ok()));
      const bool base_reject = lose_time || kmh < base_peak_-.035 || 3.6*step_down>.035;
      const double prior_base=base_time_,prior_top=base_peak_;
      if (cruise_limit<=kNormalMax || last_<kNormalMax-.0001 ||
          demand<=kNormalMax || base_reject) {
        base_time_=base_peak_=0.;
      } else {
        base_time_=std::min(1.40,base_time_+step);
        base_peak_=std::max(base_peak_,kmh);
      }
      // No preview at all retains the original G4 low-authority path.
      const bool old_reject = kmh<straight_peak_kmh_-.035 || 3.6*step_down>.035;
      g6::Result h{old_reject,false,cruise_limit};
      if (guard.flags==27 && guard.ok()) {
        used86_=true;
        bool reject=kmh<straight_peak_kmh_-.035 || 3.6*step_down>.035;
        h.ceiling=pilot_.shape(cruise_limit,guard,dt,vx,target,acc,filtered_vx_,filtered_target_,
                last_,demand,straight_time_,straight_peak_kmh_,step_down,reject);
        h.reject=reject;h.remember=false;
        // The 1.40 s timer is separate from all instantaneous pedal ceilings.
        // Keep already earned evidence on valid straight frames only. Do not
        // retain a command, ignore a stale plan, or bridge a stop.
        if(guard.ok() && !reject && straight_time_>=1.3999 &&
           kmh>=straight_peak_kmh_-.035 && std::abs(guard.heading)<3 &&
           target-vx>.28 && acc>0 && last_>=.39999 && demand>.40)
          h.remember=true;
        if(guard.flags>=9) {
          auto grant=credit_.decide(guard,dt,elapsed,moved&&!launch,acc,vx,target,step_down,
                    filtered_target_,demand,cruise_limit,last_,straight_time_,straight_peak_kmh_,h.reject);
          if(grant.clear){
            straight_time_=straight_peak_kmh_=0.;
            h.remember=false;
          }
          // No power added on a jitter sample. Credit the portion that qualified.
          if(grant.count){
            straight_time_=std::min(1.40,straight_time_+step);
            h.remember=true;
          }
          if(grant.pause){
            h.remember=true;
            if(credit_.waiting){
              h.reject=true;
              h.ceiling=std::min(.40,h.ceiling);
            }
          }
          if((guard.flags==11||guard.flags>=13)&&!h.reject&&guard.ok()&&h.ceiling>.40&&
             straight_time_>=1.39999&&last_>=.39999&&vx>1.6){
            h.ceiling=g81::anticipate(h.ceiling,guard,step,vx,filtered_vx_,target,last_);
#ifdef G8_OBSERVE
            pre85=h.ceiling;
#endif
            if(guard.flags>=14 && valid_ && moved && !launch && elapsed>=5. && straight_time_>=1.4)
              h.ceiling=g85::cap(h.ceiling,guard,step,vx,filtered_vx_,target,last_,step_down,acc);
          }
        }
      } else {
        credit_.reset();pilot_.reset();
        straight_time_=prior_base;
        straight_peak_kmh_=prior_top;
        h.reject=base_reject;
        // Do not delay a veto. Limit actual output before last_ is stored.
        // A fresh qualification cannot skip the normal positive slew.
        if (guard.flags==27 || used86_) upper=std::min(upper,kNormalMax);
      }
      if(clock86_.mode){
        // A pending reference has no authority. A new sample must still
        // qualify against all original instantaneous and slew limits.
        h.ceiling=std::min(kNormalMax,h.ceiling);
        h.remember=false;
      }
      cruise_limit=std::min(h.ceiling,cruise_limit);
      #ifdef G8_OBSERVE
      allowance8=cruise_limit;refused8=h.reject;
#endif
      saturated_time_ = 0.;
      if (cruise_limit <= kNormalMax || last_ < kNormalMax - .0001 ||
          demand <= kNormalMax || h.reject) {
        if (!h.remember) straight_time_ = straight_peak_kmh_ = 0.;
        cruise_limit = std::min(kNormalMax,cruise_limit);
      } else {
        straight_peak_kmh_ = std::max(straight_peak_kmh_, kmh);
        straight_time_ = std::min(1.40, straight_time_ + step);
      }
      if (straight_time_ < 1.40) cruise_limit = kNormalMax;
    } else {
      clock86_.reset();used86_=false;base_time_=base_peak_=0.;credit_.reset();pilot_.reset();
      straight_time_ = straight_peak_kmh_ = 0.;
      if (reference_age_ < .40 || cruise_limit <= kNormalMax || last_ < kNormalMax - .0001) {
        saturated_time_ = 0.;
      } else {
        saturated_time_ = std::min(1., saturated_time_ + step);
      }
      if (saturated_time_ < 1.) cruise_limit = kNormalMax;
    }
    const bool low = valid_ && !launch && moved && elapsed >= 5.0 && rate == .15 &&
      vx >= .10 && vx < target && demand > 0. && acc > 0. &&
      kmh > 1.60 && target <= .60;
    // For a rolling handoff to a rising target, only lower the cap. Expire the
    // lead correction after 2.5 s or when propulsion is withdrawn. No carry
    // from startup, stationary, invalid or brake inputs into faster cruise.
    if (!valid_ || !moved || launch || elapsed < 5. || rate != .15 ||
        vx < .10 || acc <= 0. || demand <= 0. || vx >= target) {
      exit_time_ = 0.;
    } else if (low) {
      exit_time_ = 2.50;
    } else {
      exit_time_ = std::max(0., exit_time_ - dt);
      if (exit_time_ > 0. && target > .60 && reference_age_ < .40) {
        const double rise = std::clamp((vx - filtered_vx_) / .20, 0., 1.10);
        const double gap_mps = target - vx;
        const double reserve = std::clamp(.35 * rise + .016, .030, .36);
        const double weight = std::clamp(exit_time_/.40, 0., 1.) *
          std::clamp((rise - .15)/.25, 0., 1.);
        upper = std::min(upper,.40 * (1. - weight * std::clamp(1. - gap_mps/reserve,0.,1.)));
      }
    }
    // During an upward handoff to 2 km/h, separate motion of the target
    // from closure on the vehicle. Keep both the immediate cut at the
    // actual target and the independent lookahead to the bend ceiling.
    double handoff = 0.;
    if (low && reference_age_ < .40 && kmh <= 2. && descending_ == 0. &&
        target >= recent_target_ && !ramping_) {
      auto unit=[](double x){ return std::clamp(x,0.,1.); };
      const double drift = 3.6 * (target - filtered_target_) / .20;
      const double trend = std::max({0., 3.6*(short_-slow_)/.24,
                                      3.6*(vx-filtered_vx_)/.20});
      handoff = unit((drift-.08)/.18) * unit((kmh-3.6*vx-.085)/.095) *
                unit((2.-3.6*vx-.14*trend-.015)/.085);
    }
    // While the reference is moving, do not learn the steady trim.
    // Allow only a lead cut on a fast rise near the low speed ceiling.
    if (low && reference_age_ < .40) {
      const double approach = std::clamp(3.6 * (vx - filtered_vx_) / .20, 0., 3.);
      const double reserve = 3.6 * (target - vx);
      // Use the same lag for the speed and its target. When both rise at
      // similar rates the speed deficit is not closing. Fade the anticipatory
      // cap only while there is still room before the current speed limit.
      const double reference_rise = 3.6 * (target - filtered_target_) / .20;
      const double closing = approach - reference_rise;
      const double moving_away = std::clamp((reference_rise - .40) / .40, 0., 1.) *
        std::clamp((.65 - closing) / .35, 0., 1.) *
        std::clamp((reserve - .12) / .10, 0., 1.);
      const double margin = std::clamp(.53 * approach + .12, .20, .80);
      const double cut = std::clamp(.21 * reserve / margin, 0., .40);
      const double blend = std::clamp((kmh - 1.72) / .08, 0., 1.) *
        std::clamp((approach - .35) / .15, 0., 1.) * (1. - moving_away);
      upper = std::min(upper, .40 + blend * ((cut + handoff * std::max(0.,.16-cut)) - .40));
    }
    if (!low || reference_age_ < .40) {
      clearLow();
    } else {
      const bool stable = low_active_ && std::abs(low_ref_ - kmh) <= .035;
      if (!stable) { clearLow(); low_ref_ = kmh; low_active_ = true; }
      const double blend = std::clamp(std::min((kmh - 1.60)/.25,(2.16-kmh)/.08),0.,1.);
      const double gap = 3.6 * (target - vx);
      const double trend = std::clamp(3.6 * (vx - filtered_vx_) / .20, -3., 3.);
      const double smooth=std::clamp(3.6*(short_-slow_)/.24,0.,3.);
      const double confidence=std::clamp((gap-.16)/.22,0.,1.);
      const double rising = std::max(0., trend) - confidence*std::max(0.,trend-smooth);
      // Recovery is only for a prior rolling request. Taper the rate down as the
      // speed deficit closes. No extra recovery after a downward reference step.
      if (stable && gap > .32 && demand > last_ && last_ < .18 && trend < .45) {
        const double extra = .15 * blend * std::clamp((gap - .32) / .36, 0., 1.);
        const double fast = std::min(step, (.18 - last_) / (rate + extra));
        upper = std::max(upper, last_ + (rate + extra) * fast + rate * (step - fast));
      }
      // Lead the measured rise, then adapt only where the caller still requests
      // positive propulsion. Do not integrate against the pedal map or slew cap.
      const double err = gap - .30;
      const double trim = .080 * err - .065 * rising;
      const double available = std::min({demand,upper,.40});
      if (stable && ((err < 0. && gap < .28) ||
          (std::abs(trend) < .40 && available >= low_bias_ + trim - .002))) {
        low_bias_ = std::clamp(low_bias_ + step * std::clamp(.035 * err, -.025, .018),
                               .082, .215);
      }
      // Preserve the original request as a slow turn builds load, unless speed is rising.
      const double release = std::clamp((gap - .43 - .36 * rising) / .27, 0., 1.);
      const double ceiling = std::clamp(low_bias_ + trim + .23 * release, 0., .40);
      const double margin = std::clamp((gap-.17-.16*smooth)/.15,0.,1.);
      // Bridge a noisy low-speed trim only. The limit decays, can never raise
      // demand, and still gives way to a smaller table value or a lower target.
      const double relaxed = ceiling+margin*std::max(0.,std::min(.18,last_-.14*step)-ceiling);
      upper = std::min(upper, (1. - blend) * .40 + blend * relaxed);
    }
    // Learn only when the existing positive D demand supports it. Speed errors
    // below are in km/h; the reserve keeps the taper active ahead of a cut.
    if (!valid_ || !moved || launch || elapsed < 5.0 || rate != 0.15 ||
        vx < .10 || target < 1.25 || target > kTrimTargetMax || vx >= target ||
        demand <= 0. || acc <= 0.) {
      clearCruise();
    } else {
      if (!cruise_ || std::abs(goal_ref_ - target) > .015) {
        const bool had_reference = cruise_;
        clearCruise();
        // Keep a higher already delivered pedal on a weak response. Never
        // transfer this preference across a release, or into a reduced goal.
        if (!had_reference && vx < target - .05 && (vx - filtered_vx_) < .02) {
          cruise_bias_ = std::max(cruise_bias_, std::min(last_, .40));
        }
        cruise_ = true;
        goal_ref_ = target;
        prior_vx_ = vx;
      }
      const double gap = 3.6 * (target - vx);
      const double trend = 3.6 * (vx - filtered_vx_) / .20;
      const double lead = std::clamp(trend, 0., 4.);
      // Reduce the cruise ceiling earlier in unsteady feedback. The innovation
      // includes held speed samples at control ticks and decays at steady speed.
      const double innovation = std::abs(3.6 * (vx - prior_vx_) - trend * dt);
      prior_vx_ = vx;
      const double noise = std::clamp(innovation - .02, 0., .12);
      scatter_ += step / (.40 + step) * (noise - scatter_);
      const double margin = std::min(.35, 18. * scatter_);
      const double error = gap - .18 - margin - .23 * lead;
      const double close = std::clamp(1. - gap, 0., 1.);
      const double correction = .060 * (gap - close * margin) - (.012 + .018 * close) * lead;
      const double available = std::min({demand, upper, cruise_limit});
      // Anti-windup: do not learn a larger ceiling while the upstream PID,
      // original slew rate or taper is limiting the output.
      if ((error < 0. && gap < .35 + margin) || (available >= cruise_bias_ + correction - .001 && trend < .45)) {
        const double delta = std::clamp(.070 * error, -.05, .040);
        cruise_bias_ = std::clamp(cruise_bias_ + step * delta, .18, cruise_limit);
      }
      cruise_bias_ = std::min(cruise_bias_, cruise_limit);
      upper = std::min(upper, std::clamp(cruise_bias_ + correction, 0., cruise_limit));
    }
    // Approaching a rising crawl target while already rolling: start unloading
    // before the hard target cut. Do not carry a pedal floor into the next tick.
    if (valid_ && !launch && moved && elapsed >= 5. && vx>.10 && target>vx &&
        acc>0. && rate==.15 && demand>0. && target>=recent_target_ &&
        kmh>=.88 && kmh<1.7 && reference_age_<.40) {
      const double rise = std::clamp(3.6*(vx-filtered_vx_)/.20,0.,3.);
      const double dtgt = std::clamp(3.6*(target-filtered_target_)/.20,0.,3.);
      const double fading = std::clamp((1.70-kmh)/.20,0.,1.);
      const double active = fading*std::clamp((rise-.35)/.55,0.,1.)*
                            std::clamp(dtgt/.30,0.,1.);
      const double reserve = kmh-3.6*vx-.25*std::max(0.,rise-.5*dtgt);
      const double ceiling=std::clamp(.17+.38*reserve,.075,.40);
      upper=std::min(upper,.40+active*(ceiling-.40));
    }
    // Independent ceilings can only reduce the existing output. Include a
    // real launch once moving and blend away its longer preview by 5 s.
    if (valid_ && moved && (ramping_ || elapsed>=5.) && vx>.10 && target > vx && target*3.6>1.6 && target<=.60 && rate==.15) {
      const double rise=std::clamp(3.6*(short_-slow_)/.24,0.,3.);
      const double ahead=std::min(2.,3.6*target);
      const double band=std::clamp((kmh-1.6)/.20,0.,1.)*std::clamp((2.16-kmh)/.08,0.,1.);
      const double weight=std::clamp((rise-.2)/.70,0.,1.)*band;
      const double lead=.23 + (.38-.23)*std::clamp(5.-elapsed,0.,1.);
      const double cap=std::clamp(.16+.40*(ahead-3.6*vx-lead*rise),0.,.40);
      const double near=.045+.355*std::clamp((ahead-3.6*vx-.24*rise)/.26,0.,1.);
      const double eased = near + handoff * std::max(0., .16-near);
      upper=std::min(upper,.4+band*(eased-.4));
      // Use the same closing-speed allowance in both early cut stages.
      // Neither stage can increase the upstream request or the slew ceiling.
      const double preview = cap + handoff * std::max(0., .16-cap);
      upper=std::min(upper,.40+weight*(preview-.40));
    }
    // Approach to the 2 km/h plateau. Require sustained changes in the
    // reference to avoid applying the extra taper on a normal straight.
    if (valid_ && moved && elapsed>=5. && vx>.10 && target>vx && rate==.15 &&
        kmh>2.08 && kmh<3.25) {
      const auto sat=[](double x){return std::clamp(x,0.,1.);};
      const double lift=std::clamp(3.6*(short_-slow_)/.24,0.,3.);
      const double falling=3.6*(recent_target_-target)/.25;
      const double ease=sat((descending_-.12)/.12)*sat((falling-.04)/.20);
      const double w=ease*sat((lift-.12)/.4)*sat((kmh-2.08)/.10)*sat((3.25-kmh)/.4);
      const double near=.125+.275*sat((2.-3.6*vx-.14*lift)/.24);
      upper=std::min(upper,.4+ease*sat((kmh-2.08)/.05)*sat((2.7-kmh)/.32)*(near-.4));
      const double cap=std::clamp(.19+.28*(2.-3.6*vx-.07*lift),.0,.40);
      upper=std::min(upper,.40+w*(cap-.40));
    }
    if (target <= 0.01 || vx >= target) upper = 0.0;
    // No held command. Only change the rising edge of an already admitted request.
    const bool clear87 = rise87_.permit(guard,vx,valid_ && moved && !launch && elapsed>=5. &&
      clock86_.lockout<=0. && !clock86_.mode && !credit_.waiting && step_down<=0. &&
      dt>0. && dt<=.20 && demand>0. && acc>0. && target>vx);
    if (upper > kNormalMax) {
      const double rise = rise87_.slope(clear87,target-vx,guard.gap,step_down,acc,elapsed,
        target,guard.stop);
      upper = std::min(upper, std::max(kNormalMax, last_) + step * rise);
    }
    const double admitted = std::min(std::clamp(demand,0.0,cruise_limit),upper);
    const double startup_limited = launch_five_.limit(admitted, last_, dt, elapsed, vx, target, acc,
      valid_ && moved && !launch && rate == .15 && step_down <= .00001);
    last_ = bend_three_.limit(startup_limited, last_, dt, vx, target, acc,
      valid_ && moved && !launch && rate == .15 && elapsed >= 5. &&
      std::abs(step_down) <= .001 && reference_age_ >= .15);
    valid_ = true;
    previous_t_ = now;
    return last_;
  }
};
inline double revisedForward(double requested, double revised, double vx, double speed,
  double target, double acc, double start_limit, double config_max,
  double progress, double elapsed, bool moved, double straight = 0.) {
  if (!std::isfinite(revised) || !std::isfinite(requested) || revised <= 0.0 ||
      requested <= 0.0) return 0.0;
  if (!std::isfinite(config_max) || config_max <= 0.) return 0.;
  const bool cruise = moved && elapsed >= 5. && progress >= 1. && vx > .60 &&
    acc > 0. && target >= 1.25;
  const double extra = target <= kTrimTargetMax ? 1. :
    (std::isfinite(straight) ? std::clamp(straight, 0., 1.) : 0.);
  const double cap = std::min(config_max, kNormalMax +
    (cruise ? extra * (kCruiseMax - kNormalMax) : 0.));
  return forwardPedal(std::min({requested,revised,cap}),vx,speed,target,acc,
                      start_limit,cap,progress,elapsed,moved);
}
}  // namespace c_car
