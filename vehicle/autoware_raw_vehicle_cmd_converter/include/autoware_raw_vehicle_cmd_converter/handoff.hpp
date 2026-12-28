#pragma once
#include <cmath>
#include <cstdint>
namespace g6 {
struct Evidence {
 int64_t stamp86=0;bool geometry86=false,tail86=false,clear87=false;
 double trend_gain=0.,trend_gap=0.,trend_damp=0.,trend_down=0.;int flags=0; double kp8=.048,kd8=.012,reserve8=.75,fall8=.10;
 double down=0.;
 bool anticipate=false;
 bool fresh=false, current=false, confirmed=false, authorized=false;
 double lateral=1., angle=1., heading=1., stop=0., gap=0., yaw_curv=1.;
 bool ok() const {
  return fresh && current && confirmed && authorized && std::isfinite(lateral+angle+heading+stop+gap+yaw_curv) &&
     lateral>=0 && lateral<=.45 && angle>=0 && angle<=3. && std::abs(heading)<=3. &&
     stop>=15. && gap>.01/3.6 && yaw_curv>=0 && yaw_curv<=.010;
 }
};
struct Result { bool reject,remember; double ceiling; };
}
