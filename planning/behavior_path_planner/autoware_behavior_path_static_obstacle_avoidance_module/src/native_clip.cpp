// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#include "autoware/behavior_path_static_obstacle_avoidance_module/scene.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/utils.hpp"
#include "autoware/behavior_path_planner_common/utils/drivable_area_expansion/static_drivable_area.hpp"
#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_planner_common/utils/utils.hpp"
#include <autoware/motion_utils/trajectory/trajectory.hpp>
#include <autoware_utils_geometry/boost_geometry.hpp>
#include <boost/geometry/algorithms/distance.hpp>
#include <boost/geometry/algorithms/covered_by.hpp>
#include "autoware/behavior_path_static_obstacle_avoidance_module/road72.hpp"
#include <boost/geometry/algorithms/is_valid.hpp>
#include "sweep80.hpp"
#include "side_hold.hpp"
#include "sweep87.hpp"
#include "native_shape85.hpp"
#include "context97.hpp"
#include <algorithm>
#include <cstdlib>
#include <optional>
#include <cmath>
#include <limits>
#include <tf2/utils.h>
#include <unordered_set>
#include <utility>

namespace autoware::behavior_path_planner
{
namespace avoidance = utils::static_obstacle_avoidance;

namespace
{
// Keep the measured polygon for overlap, clipping and association. Only a
// valid footprint may contribute to a changed or retained static constraint.
template<class Object>
bool validFootprint85(const Object & o)
{
  if (o.shape.type != Shape::POLYGON) return true;
  const auto d = native_clip::reviewSize(o.shape);
  if (!std::isfinite(d.x + d.y)) return false;
  const auto poly = autoware_utils::to_polygon2d(o);
  return poly.outer().size() >= 4 && boost::geometry::is_valid(poly);
}

template<class Object>
bool supportChanged85(const Object & old, const Object & fresh)
{
  if (old.shape.type != Shape::POLYGON && fresh.shape.type != Shape::POLYGON) return false;
  if (old.shape.type != fresh.shape.type ||
      !validFootprint85(old) || !validFootprint85(fresh)) return true;
  const auto prior = native_clip::reviewSize(old.shape);
  const auto size = native_clip::reviewSize(fresh.shape);
  constexpr auto delta = native_clip::History::displacement_m;
  if (size.x - prior.x >= delta || size.y - prior.y >= delta) return true;
  // A protruding corner can appear without a centre or dimensions change.
  const auto before = autoware_utils::to_polygon2d(old);
  const auto after = autoware_utils::to_polygon2d(fresh);
  for (const auto & p : after.outer()) {
    if (!(boost::geometry::distance(p, before) < delta)) return true;
  }
  return false;
}
}  // namespace

// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
// Include inside autoware::behavior_path_planner, after sweep87.hpp.
// This is a geometric choice between two banks, not a trajectory publisher.
// Call only at a fresh, stationary first-lock opportunity. Never alter the
// tracked side, native collision checks, stop distance or input detections.
namespace
{
struct Side94
{
  double offset = 0.;              // reference coordinates: positive left
  double gap = -1.;                // minimum over all measured footprints
  double target_gap = -1.;         // minimum to the selected footprint
  double curvature = 0.;           // max abs sampled heading rate per metre
  bool feasible = false;           // geometric only, actual MPT still required
};
struct Corridors94 { Side94 left, right; };

template<class Path, class Ego, class Polygon, class Objects>
Corridors94 corridors94(
  const Path & path, const Ego & ego, const Polygon & footprint, const Objects & scene,
  double width, double margin, double front, double rear)
{
  namespace sw = native_clip::sweep87;
  namespace bg94 = boost::geometry;
  using Point94 = sw::P;
  using Poly94 = sw::Poly;
  using Box94 = bg94::model::box<Point94>;
  const sw::Body body{front, rear, width * .5};
  const sw::Pose start{ego.position.x, ego.position.y, tf2::getYaw(ego.orientation)};
  if (!body.valid() || !sw::valid(start) || !(margin > 0.) || !std::isfinite(margin) ||
      path.points.size() < 2 || path.left_bound.size() < 2 || path.right_bound.size() < 2)
    return {};

  // Use signed station on the local reference, never distance to a fixed map
  // location. Do not search through another lap on a loop.
  struct Node { double x, y, s, yaw; };
  std::vector<Node> ref;
  ref.reserve(path.points.size());
  for (const auto & point : path.points) {
    const auto & pose = point.point.pose;
    const double x = pose.position.x, y = pose.position.y, yaw = tf2::getYaw(pose.orientation);
    if (!std::isfinite(x+y+yaw)) return {};
    const double ds = ref.empty() ? 0. : std::hypot(x-ref.back().x,y-ref.back().y);
    if (!ref.empty() && ds < 1.e-5) continue;
    ref.push_back({x,y,ref.empty() ? 0. : ref.back().s + ds,yaw});
  }
  if (ref.size()<2) return {};
  const auto at = [&](double s) {
    auto it = std::lower_bound(ref.begin()+1,ref.end(),s,[](const Node & n,double d){return n.s<d;});
    if (it == ref.end()) it = ref.end()-1;
    const auto & a = *(it-1);
    const double u = std::clamp((s-a.s)/(it->s-a.s),0.,1.);
    return Node{a.x+(it->x-a.x)*u, a.y+(it->y-a.y)*u, s,
      a.yaw+u*std::remainder(it->yaw-a.yaw,2*M_PI)};
  };
  const auto project = [&](double x, double y, double lo, double hi) {
    double best = std::numeric_limits<double>::infinity(), s = -1.;
    for (size_t i=1;i<ref.size();++i) {
      const auto & a = ref[i-1];
      const auto & b = ref[i];
      if (b.s<lo || a.s>hi) continue;
      const double dx=b.x-a.x, dy=b.y-a.y;
      const double u = std::clamp(((x-a.x)*dx+(y-a.y)*dy)/((b.s-a.s)*(b.s-a.s)),0.,1.);
      const double ex = x-a.x-u*dx, ey = y-a.y-u*dy;
      if (ex*ex+ey*ey < best) {best=ex*ex+ey*ey; s=a.s+u*(b.s-a.s);}
    }
    const auto p=at(s);
    return std::make_pair(s, (y-p.y)*std::cos(p.yaw)-(x-p.x)*std::sin(p.yaw));
  };
  const auto origin = project(start.x,start.y,0.,ref.back().s);
  const double s0=origin.first, d0=origin.second;
  const auto base=at(s0);
  const double dh=std::remainder(start.yaw-base.yaw,2*M_PI);
  if (s0<0. || std::abs(dh)>.6 || !std::isfinite(s0+d0+dh)) return {};

  // Convert only once per evaluation. Preserve concavities and all current
  // footprints, including roadside objects omitted by the avoidance filter.
  struct Obstacle { Poly94 poly; Box94 box; };
  std::vector<Obstacle> obstacles;
  obstacles.reserve(scene.objects.size()+1);
  const auto add = [&](const auto & source) {
    Obstacle o;
    for (const auto & p:source.outer()) {
      if (!std::isfinite(p.x()+p.y())) return false;
      o.poly.outer().emplace_back(p.x(),p.y());
    }
    bg94::correct(o.poly);
    if (o.poly.outer().size()<4 || !bg94::is_valid(o.poly) || !(bg94::area(o.poly)>0.)) return false;
    bg94::envelope(o.poly,o.box);
    obstacles.emplace_back(std::move(o));
    return true;
  };
  if (!add(footprint)) return {};
  double near=1.e9,far=-1.e9,dmin=1.e9,dmax=-1.e9;
  for (const auto & p:obstacles.front().poly.outer()) {
    const auto sd=project(p.x(),p.y(),s0,s0+front+2.*8.);
    if (!std::isfinite(sd.first+sd.second)) return {};
    near=std::min(near,sd.first); far=std::max(far,sd.first);
    dmin=std::min(dmin,sd.second); dmax=std::max(dmax,sd.second);
  }
  if (!(near>s0+front+margin && far>=near && far+rear+front<ref.back().s)) return {};
  for (const auto & obj:scene.objects) {
    if (!add(autoware_utils::to_polygon2d(obj))) return {};
  }
  // Shift the reference point smoothly from its actual initial tangent.
  // A manoeuvre is not accepted just because a side point is clear. Include
  // the yawed front corners during approach and the tail during return.
  const double lead=near-s0, hold=far+rear+margin-s0;
  const double finish=std::min(hold+lead,ref.back().s-s0-front);
  if (!(finish>hold+front)) return {};
  const double step=.40;
  const size_t count=static_cast<size_t>(std::ceil(finish/step));
  std::vector<Node> basis;
  basis.reserve(count+1);
  for (size_t i=0;i<=count;++i) basis.push_back(at(s0+finish*i/count));

  // Keep the original banks. A candidate may not cross a bank even between
  // samples. Compute a local upper bound on each offset at the target.
  struct Edge { Point94 a,b; Box94 box; };
  std::vector<Edge> edges;
  const auto bank = [&](const auto & bound, double sign) {
    const auto mid=at(.5*(near+far));
    double best=1.e12, extent=-1.;
    for (size_t i=1;i<bound.size();++i) {
      const auto & a=bound[i-1];
      const auto & b=bound[i];
      if (!std::isfinite(a.x+a.y+b.x+b.y)) return -1.;
      const double dx=b.x-a.x,dy=b.y-a.y;
      if (dx*dx+dy*dy<1.e-12) continue;
      const double u=std::clamp(((mid.x-a.x)*dx+(mid.y-a.y)*dy)/(dx*dx+dy*dy),0.,1.);
      const double x=a.x+u*dx-mid.x,y=a.y+u*dy-mid.y;
      if (x*x+y*y<best) {
        best=x*x+y*y;
        extent=sign*(y*std::cos(mid.yaw)-x*std::sin(mid.yaw));
      }
      edges.push_back({Point94(a.x,a.y),Point94(b.x,b.y),
        Box94(Point94(std::min(a.x,b.x),std::min(a.y,b.y)),
              Point94(std::max(a.x,b.x),std::max(a.y,b.y)))});
    }
    return extent-body.half;
  };
  const double left=bank(path.left_bound,1.), right=bank(path.right_bound,-1.);
  if (!(left>0. && right>0.)) return {};
  // Prune once with a conservative search envelope, then by per-step AABBs.
  const double range=finish+std::max({left,right,std::abs(d0)})+2.*body.radius();
  const auto distant = [&](const Edge & e) {
    return e.box.max_corner().x()<start.x-range || e.box.min_corner().x()>start.x+range ||
      e.box.max_corner().y()<start.y-range || e.box.min_corner().y()>start.y+range;
  };
  edges.erase(std::remove_if(edges.begin(),edges.end(),distant),edges.end());
  const auto lower = [](const sw::Sweep::Step & a,const Box94 & b) {
    return std::max({b.min_corner().x()-a.xmax,a.xmin-b.max_corner().x(),
      b.min_corner().y()-a.ymax,a.ymin-b.max_corner().y(),0.})-a.sag;
  };
  const auto smooth=[](double u) {return u*u*u*(10.+u*(-15.+6.*u));};
  std::vector<sw::Pose> poses(count+1);
  sw::Sweep swept;
  swept.steps.reserve(count);
  const auto trial = [&](double shift) {
    Side94 out;
    out.offset=shift;
    poses[0]=start;
    for (size_t i=1;i<=count;++i) {
      const auto & p=basis[i];
      const double s=p.s-s0;
      double d=shift;
      if (s<lead) {
        const double u=s/lead, v=1.-u;
        d=d0+(shift-d0)*smooth(u)+std::tan(dh)*lead*u*v*v*v*(1.+3.*u);
      } else if (s>hold) {
        d*=1.-smooth(std::min(1.,(s-hold)/(finish-hold)));
      }
      poses[i]={p.x-d*std::sin(p.yaw),p.y+d*std::cos(p.yaw),p.yaw};
    }
    swept.steps.clear();
    for (size_t i=1;i<=count;++i) {
      if (i<count) poses[i].yaw=std::atan2(poses[i+1].y-poses[i-1].y,poses[i+1].x-poses[i-1].x);
      const auto & a=poses[i-1];
      const auto & b=poses[i];
      const double ds=sw::gap(a,b);
      if (!(ds>1.e-4) || !swept.segment(body,a,b)) return out;
      out.curvature=std::max(out.curvature,sw::turn(a,b)/ds);
    }
    double gap=std::numeric_limits<double>::infinity();
    for (size_t i=0;i<obstacles.size();++i) {
      const auto & o=obstacles[i];
      for (const auto & segment:swept.steps) {
        if (lower(segment,o.box)>=gap) continue;
        const double g=bg94::distance(segment.poly,o.poly)-segment.sag;
        if (!std::isfinite(g)) return out;
        gap=std::min(gap,std::max(0.,g));
      }
      if (i==0) out.target_gap=gap;
    }
    out.gap=gap;
    if (!(gap>=margin && std::isfinite(gap))) return out;
    for (const auto & segment:swept.steps) {
      for (const auto & edge:edges) {
        if (lower(segment,edge.box)>0.) continue;
        const bg94::model::segment<Point94> line(edge.a,edge.b);
        if (!(bg94::distance(segment.poly,line)>segment.sag)) return out;
      }
    }
    out.feasible=true;
    return out;
  };
  // Prefer clearance. Once a reserve of 27% of vehicle width exists, prefer
  // smaller offsets over sending the vehicle unnecessarily far to the side.
  const double reserve=margin+.27*width;
  const auto search = [&](double sign, double begin, double end) {
    Side94 best;
    if (!(begin<=end && std::isfinite(begin+end))) return best;
    const auto consider=[&](double x) {
      const auto r=trial(sign*x);
      if (r.feasible!=best.feasible) {
        if (r.feasible) best=r;
        return;
      }
      const double a=std::min(r.gap,reserve), b=std::min(best.gap,reserve);
      if (a>b+1.e-5 || (std::abs(a-b)<=1.e-5 && std::abs(r.offset)<std::abs(best.offset))) best=r;
    };
    const double stride=std::max(.15,(end-begin)/16.);
    for (int i=0;i<=16;++i) {
      const double x=std::min(end,begin+stride*i);
      consider(x);
      if (x>=end || (best.feasible && best.gap>=reserve)) break;
    }
    const double anchor=std::abs(best.offset);
    for (int j : {-3,-2,-1,1,2,3}) {
      const double x=anchor+stride*j/4.;
      if (x>=begin && x<=end) consider(x);
    }
    return best;
  };
  return {search(1.,std::max(0.,dmax+body.half+margin),left),
          search(-1.,std::max(0.,-dmin+body.half+margin),right)};
}
}  // namespace

// getAvoidMargin() has already added half of the **full** body width.
// Give the native polygon builder the full width to avoid double padding.
// Bound only the soft part by the available channel. Never reduce hard
// spacing. Unstable/moving sites and unrelated observations keep R93.
namespace {
template<class Params>
std::optional<DrivableAreaInfo::Obstacle> fitBank94(
  ObjectData o,const Params & params,double width,double gap,bool passRight)
{
  if(!o.avoid_margin || o.object.classification.empty() ||
      !std::isfinite(gap+width+o.distance_factor+*o.avoid_margin) || !(gap>0. && width>0.))return {};
  const auto label=utils::getHighestProbLabel(o.object.classification);
  if(label!=ObjectClassification::UNKNOWN)return {};
  const auto & limits=params->object_parameters.at(label);
  const double hard=(o.is_parked?limits.lateral_hard_margin_for_parked_vehicle:
    limits.lateral_hard_margin)*std::max(1.,o.distance_factor);
  if(!std::isfinite(hard) || gap<hard || *o.avoid_margin<width*.5+hard)return {};
  o.avoid_margin=std::min(*o.avoid_margin,width*.5+gap);
  auto fit=avoidance::generateObstaclePolygonsForDrivableArea(ObjectDataArray{o},params,width);
  if(fit.size()!=1 || !boost::geometry::is_valid(fit.front().poly))return {};
  fit.front().is_left=passRight;
  return fit.front();
}
}

void StaticObstacleAvoidanceModule::refreshNativeClips(
  const AvoidancePlanningData & data, const ObjectDataArray & fresh)
{
  using native_clip::History;
  const auto ns = rclcpp::Time(planner_data_->dynamic_object->header.stamp).nanoseconds();
  const auto age = clock_->now().nanoseconds() - ns;
  const bool live = ns > 0 && age >= -100000000 && age <= 750000000;
  std::unordered_set<std::string> retained;
  current_native_targets_.clear();
  for (const auto & o : fresh) {
    if (o.avoid_margin && std::isfinite(*o.avoid_margin) && *o.avoid_margin > 0.0 &&
        o.envelope_poly.outer().size() >= 4) {
      current_native_targets_.insert(to_hex_string(o.object.object_id));
    }
  }
  confirmed_clips_.clear();
  waiting_for_clip_ = false;

  // For an obstacle measured wholly on the shoulder limit the
  // optional *soft* part only. Never shrink a held constraint, the hard
  // clearance, central obstacles, or change the obstacle_stop inputs.

  const auto allocate95=[&](ObjectData & obj) {
    namespace bg=boost::geometry;
    if(!live || !obj.avoid_margin || obj.object.classification.empty() ||
       obj.object.shape.type!=Shape::POLYGON || !validFootprint85(obj.object) ||
       utils::getHighestProbLabel(obj.object.classification)!=ObjectClassification::UNKNOWN ||
       obj.is_classification_unstable || data.reference_path.points.size()<2 ||
       !std::isfinite(*obj.avoid_margin+obj.distance_factor))return;
    const auto & pts=data.reference_path.points;
    const auto & ref=pts[autoware::motion_utils::findNearestIndex(pts,obj.getPosition())].point.pose;
    const auto angle=tf2::getYaw(ref.orientation);
    const double u=std::cos(angle),v=std::sin(angle);
    const int side=calc_lateral_deviation(ref,obj.getPosition())>0?1:-1;
    const auto & limits=parameters_->object_parameters.at(ObjectClassification::UNKNOWN);
    const double width=planner_data_->parameters.vehicle_width;
    const double hard=std::max(limits.lateral_hard_margin,limits.lateral_hard_margin_for_parked_vehicle)*
      std::max(1.,obj.distance_factor);
    const auto bounds=[&](const auto & item,int sign){
      std::array<double,3> edge{{1.e6,-1.e6,1.e6}};
      const auto poly=autoware_utils::to_polygon2d(item);
      for(const auto & a:poly.outer()){
        const double x=a.x()-ref.position.x,y=a.y()-ref.position.y;
        edge[0]=std::min(edge[0],u*x+v*y);
        edge[1]=std::max(edge[1],u*x+v*y);
        edge[2]=std::min(edge[2],sign*(u*y-v*x));
      }
      return edge;
    };
    const auto edge=bounds(obj.object,side);
    if(!(edge[2]>.5 && edge[2]<width*.5+hard+.5 && edge[0]<edge[1] && edge[1]-edge[0]<10.))return;
    // Allocate a bounded comfort strip for a road-edge polygon. Do not
    // release it just because the opposite observation blinks for a frame.
    if(!(hard>=.50 && std::abs(edge[1]-edge[0])>=.70))return;
    const double margin=width*.5 + hard + .15;
    if(*obj.avoid_margin>margin) obj.avoid_margin=margin;
  };
  // Leave native disappearance compensation in charge of clip lifetime. Only
  // observations that passed filtering *before* compensation may move a clip.
  for (auto & cached : clip_objects_) {
    allocate95(cached);
    const auto id = to_hex_string(cached.object.object_id);
    retained.insert(id);
    auto & state = clip_history_[id];
    if(!state.pending)state.missing_margin_ns=0;
    const auto previous_wait95=state.missing_margin_ns;
    const bool physical_pending95=state.pending && previous_wait95==0;
    auto candidate = cached;
    const auto it = std::find_if(fresh.begin(), fresh.end(), [&](const auto & obj) {
      return obj.object.object_id == cached.object.object_id;
    });
    const bool support_changed = it != fresh.end() &&
      supportChanged85(cached.object, it->object);
    // Age controls permission to REPLACE a clip, not whether an unchanged
    // obstacle is moving. Preserve existing geometry, any pending change,
    // native freshness diagnostics and obstacle_stop when a source is late.
    if (!live && it != fresh.end()) {
      const auto & pos = it->getPosition();
      const auto & pts = data.reference_path.points;
      const bool side_change = it->direction != cached.direction && !pts.empty() &&
        std::abs(calc_lateral_deviation(
          pts[autoware::motion_utils::findNearestIndex(pts, pos)].point.pose, pos)) >=
          History::side_band_m;
      if (side_change || support_changed || calc_distance2d(pos, cached.getPosition()) >= History::displacement_m ||
          it->object.shape.dimensions.y - cached.object.shape.dimensions.y >= History::displacement_m ||
          it->object.shape.dimensions.x - cached.object.shape.dimensions.x >= History::displacement_m) {
        state.pending = true;
        state.missing_margin_ns=0;
      }
    }
    if (live && it != fresh.end() && !data.reference_path.points.empty()) {
      auto obj = *it;
      allocate95(obj);
      const auto pos = obj.getPosition();
      const auto idx = autoware::motion_utils::findNearestIndex(data.reference_path.points, pos);
      const auto & ref = data.reference_path.points[idx].point.pose;
      const double lat = calc_lateral_deviation(ref, pos);
      const bool opposite = obj.direction != cached.direction;
      const bool changed_side = opposite && std::abs(lat) >= History::side_band_m;
      const double moved = calc_distance2d(pos, cached.getPosition());
      const bool valid = validFootprint85(obj.object) && obj.avoid_margin && std::isfinite(*obj.avoid_margin) &&
        *obj.avoid_margin > 0.0 && !obj.envelope_poly.outer().empty();
      if(valid)state.missing_margin_ns=0;
      if (!valid) {
        const bool same95= !physical_pending95 && !obj.avoid_margin &&
          !obj.is_classification_unstable && !opposite && !support_changed &&
          moved<=.32 && validFootprint85(obj.object) && validFootprint85(cached.object) &&
          obj.object.shape.type==cached.object.shape.type && !obj.object.classification.empty() &&
          utils::getHighestProbLabel(obj.object.classification)==ObjectClassification::UNKNOWN &&
          std::any_of(passages_.begin(),passages_.end(),[&](const auto & p) {
            return p.bank_margin94>0. && p.matches(id) && p.offset92==0.;
          });
        state.missing_margin_ns=same95 ? std::max(previous_wait95,ns) : 0;
        state.pending = true;
        state.window.clear();
      } else if (state.observe({ns, pos.x, pos.y, lat})) {
        const double width_change = obj.object.shape.dimensions.y - cached.object.shape.dimensions.y;
        const double length_change = obj.object.shape.dimensions.x - cached.object.shape.dimensions.x;
        if (changed_side || support_changed || moved >= History::displacement_m ||
            width_change >= History::displacement_m || length_change >= History::displacement_m ||
            !cached.avoid_margin) state.pending = true;
      }
      const bool in_band = std::abs(lat) < History::side_band_m;
      // Stable position is a receipt-side decision. A planner may process only
      // one out of several source frames. Side/shape and fresh target checks
      // still belong to the path that would actually consume that decision.
      bool ready = false;
      if (valid && receipts_ && state.latest_ns == ns && !obj.object.classification.empty()) {
        const auto dims = native_clip::reviewSize(obj.object.shape);
        const native_clip::Reading reading{obj.object.object_id.uuid, pos.x, pos.y,
          dims.x, dims.y, static_cast<uint8_t>(utils::getHighestProbLabel(obj.object.classification)),
          obj.object.shape.type};
        native_clip::History window;
        const auto check = receipts_->check(reading, ns, clock_->now().nanoseconds(), &window);
        ready = !check.reason && check.latest == ns;
        if (ready && opposite && !in_band) {
          for (const auto & sample : window.window) {
            auto pt = pos;
            pt.x = sample.x;
            pt.y = sample.y;
            const auto & refs = data.reference_path.points;
            const auto & pose = refs[autoware::motion_utils::findNearestIndex(refs, pt)].point.pose;
            const auto offset = calc_lateral_deviation(pose, pt);
            if (!std::isfinite(offset) || std::abs(offset) < History::side_band_m ||
                std::signbit(offset) != std::signbit(lat)) { ready = false; break; }
          }
        }
      }
      // A changing axis-aligned length or centre is not necessarily a change
      // of the road-facing support of an oriented box. Never use this alternative
      // for side changes, filtered-out tracks, stale data, or moving objects.
      if (valid && !in_band && !opposite && state.pending &&
          state.latest_ns == ns && receipts_ && !obj.object.classification.empty() &&
          !cached.object.classification.empty() &&
          (obj.object.shape.type == Shape::BOUNDING_BOX || obj.object.shape.type == Shape::POLYGON) &&
          cached.object.shape.type == obj.object.shape.type && validFootprint85(cached.object) &&
          utils::getHighestProbLabel(obj.object.classification)==ObjectClassification::UNKNOWN &&
          utils::getHighestProbLabel(cached.object.classification)==ObjectClassification::UNKNOWN &&
          cached.avoid_margin && std::isfinite(*cached.avoid_margin) && *cached.avoid_margin>0. &&
          cached.envelope_poly.outer().size()>=4 && !obj.is_classification_unstable &&
          std::count_if(fresh.begin(),fresh.end(),[&](const auto & r){
            return r.object.object_id==obj.object.object_id;})==1) {
        const auto dim=native_clip::reviewSize(obj.object.shape);
        const auto & vel=obj.object.kinematics.initial_twist_with_covariance.twist.linear;
        const native_clip::Reading applied{obj.object.object_id.uuid,pos.x,pos.y,dim.x,dim.y,
                                          ObjectClassification::UNKNOWN, obj.object.shape.type,
                                          tf2::getYaw(obj.getPose().orientation),std::hypot(vel.x,vel.y),dim.z};
        const auto yaw=tf2::getYaw(ref.orientation);
        const int side=lat>0.0?1:-1;
        const auto stable_shape=[&]() {
          if ((side<0)!=avoidance::isOnRight(obj) ||
              side*calc_lateral_deviation(ref,cached.getPosition())<=History::side_band_m)
            return "different_side";
          std::vector<native_clip::Reading> series;
          int64_t collected=0,checked=0;
          if(!receipts_->snapshot(applied,ns,clock_->now().nanoseconds(),series,collected))
            return "unconfirmed_input";
          native_clip::RoadWindow box;
          const bool stable=box.build(series,ref.position.x,ref.position.y,yaw,side);
          if(!box.geometry_ready) return "uncertain_support";
          // Do not join a distinct object or bridge a sudden new intrusion.
          const auto old_shape=autoware_utils::to_polygon2d(cached.object);
          const auto raw=autoware_utils::to_polygon2d(obj.object);
          if(old_shape.outer().size()<4 || raw.outer().size()<4 ||
             !(boost::geometry::distance(old_shape,raw)<1.e-5)) return "detached";
          const double c=std::cos(yaw),s=std::sin(yaw);
          double old_edge=1.e9;
          for(const auto & q:old_shape.outer()) old_edge=std::min(old_edge,
            side*(c*(q.y()-ref.position.y)-s*(q.x()-ref.position.x)));
          const bool growing=!(old_edge-box.d0<History::displacement_m);
          // Only a fully observed, overlapping and stable collision-facing
          // surface can be re-certified. Do not treat a lone intrusion as static.
          if(growing) ready=false;
          if(growing && (!stable || series.size()!=5 || collected!=ns ||
             std::max(obj.object.shape.dimensions.x,obj.object.shape.dimensions.y)<1.6)) return "inward_growth";
          const auto & param=parameters_->object_parameters.at(ObjectClassification::UNKNOWN);
          const double factor=std::max({1.,cached.distance_factor,obj.distance_factor});
          const double pad=param.envelope_buffer_margin*factor;
          if(!std::isfinite(pad) || pad<0.)return "invalid_padding";
          auto current=obj;
          current.avoid_margin=std::max(*cached.avoid_margin,*obj.avoid_margin);
          current.distance_factor=factor;
          // Preserve previously applied vertices and include all recent
          // observations, including a new extremum, in the actual constraint.
          auto combined=cached.envelope_poly;
          auto & vertices=combined.outer();
          for (const auto & q : obj.envelope_poly.outer())vertices.emplace_back(q);
          for (double a:{box.s0-pad,box.s1+pad}) for(double b:{box.d0-pad,box.d1+pad})
            vertices.emplace_back(ref.position.x+c*a-s*side*b,ref.position.y+s*a+c*side*b);
          const auto previous=avoidance::generateObstaclePolygonsForDrivableArea(
            ObjectDataArray{cached,obj},parameters_,planner_data_->parameters.vehicle_width);
          if(previous.size()!=2)return "missing_input";
          // For a static roadside box, a centre/size discrepancy can trigger
          // pending even when nothing changes on the road. Do not move or
          // shrink an existing constraint in that case. Keep the measured
          // footprint, identity and side tied to the original applied clip.
          const double clip_pad=*current.avoid_margin-param.envelope_buffer_margin-
            planner_data_->parameters.vehicle_width*0.5;
          const auto & old_bank=previous.front();
          const auto & new_bank=previous.back();
          // An already settled observation of a locked road edge should
          // advance the measured identity even if the old box is larger.
          // Run the conservative union below (including the old vertices).
          // Otherwise a later split is compared against a stale centroid.
          const bool stable_bank95=stable && std::any_of(passages_.begin(),passages_.end(),
            [&](const auto & p){return p.matches(id) && p.offset92==0. && p.bank_margin94==0.;});
          if (!growing && !stable_bank95 && clip_pad>=0. && old_bank.is_left==(side>0) && new_bank.is_left==old_bank.is_left &&
              old_bank.poly.inners().empty() && new_bank.poly.inners().empty() &&
              boost::geometry::is_valid(old_bank.poly) && boost::geometry::is_valid(new_bank.poly) &&
              box.encloses(old_bank.poly.outer(),new_bank.poly.outer(),
                           ref.position.x,ref.position.y,yaw,side,pad+clip_pad)) {
            if(!receipts_->snapshot(applied,ns,clock_->now().nanoseconds(),series,checked) ||
               collected!=checked) return "updated_during_check";
            candidate=cached;
            ready=false;
            state.pending=false;
            return "held_contained";
          }
          // Any change of geometry still requires the original stability test.
          if(!stable) return "uncertain_support";
          // Work in the frame of the applied box, to avoid re-rotating and growing
          // the same corners each tick. Preserve the native mitered corners too.
          const auto & base=cached.envelope_poly.outer();
          const auto angle=std::atan2(base[1].y()-base[0].y(),base[1].x()-base[0].x());
          const double u=std::cos(angle),v=std::sin(angle);
          double l=1.e9,r=-1.e9,m=1.e9,n=-1.e9;
          const auto accumulate=[&](const auto & pt,double offset) {
            const double a=u*pt.x()+v*pt.y(),b=u*pt.y()-v*pt.x();
            l=std::min(l,a+offset);r=std::max(r,a-offset);
            m=std::min(m,b+offset);n=std::max(n,b-offset);
          };
          for(const auto & p:vertices)accumulate(p,0.);
          const double extra=*current.avoid_margin-param.envelope_buffer_margin-
            planner_data_->parameters.vehicle_width*0.5;
          if(!(extra>=0.0))return "unsupported_margin";
          for(const auto & prior:previous)for(const auto & p:prior.poly.outer())accumulate(p,extra);
          if(!(r>l && n>m && r-l<=12. && n-m<=12.))return "extent";
          current.envelope_poly.clear();
          auto & ring=current.envelope_poly.outer();
          const auto add=[&](double a,double b){ring.emplace_back(u*a-v*b,u*b+v*a);};
          add(l,m); add(l,n); add(r,n); add(r,m); add(l,m);
          if(!boost::geometry::is_valid(current.envelope_poly))return "invalid_hull";
          const auto proposal=avoidance::generateObstaclePolygonsForDrivableArea(
            ObjectDataArray{current},parameters_,planner_data_->parameters.vehicle_width);
          if(previous.size()!=2 || proposal.size()!=1 || proposal.front().is_left!=(side>0) ||
             !boost::geometry::is_valid(proposal.front().poly))return "invalid_clip";
          for(const auto & a:previous) {
            if(a.is_left!=(side>0) || a.poly.outer().size()<4)return "invalid_input_clip";
            for(const auto & p:a.poly.outer())
              if(!(boost::geometry::distance(p,proposal.front().poly)<1.e-6))return "not_conservative";
          }
          if(!receipts_->snapshot(applied,ns,clock_->now().nanoseconds(),series,checked) || collected!=checked)
            return "updated_during_check";
          if(growing) {
            ready=false;  // no legacy replacement on a failed union sweep
            // The old edge may be far outboard after a split or merge. Never
            // clear the hold on a merely stable centroid: verify the complete
            // union (incl. old and new constraints) along the full reference.
            using Sweep=native_clip::Sweep80;
            const auto & v=planner_data_->parameters.vehicle_info;
            const auto hard=factor*std::max(param.lateral_hard_margin,
                                    param.lateral_hard_margin_for_parked_vehicle);
            if(!(hard>=.30) || data.reference_path.points.size()<2)return "r83_margin";
            Sweep envelope{v.max_longitudinal_offset_m,v.rear_overhang_m,
              planner_data_->parameters.vehicle_width*.5,hard+History::displacement_m,{}};
            for(const auto & q:current.envelope_poly.outer())
              envelope.hull.push_back({q.x(),q.y()});
            const auto pose83=[](const auto & p) {
              return Sweep::Pose{p.position.x,p.position.y,tf2::getYaw(p.orientation)};
            };
            // Keep dynamic predictions out of this static recovery branch.
            for(const auto * p:{&cached.object, &current.object}) {
              const auto & twist=p->kinematics.initial_twist_with_covariance.twist.linear;
              if(!(std::hypot(twist.x,twist.y)<=.28))return "r83_moving";
              const auto & origin=p->kinematics.initial_pose_with_covariance.pose;
              for (const auto & path:p->kinematics.predicted_paths) for (const auto & pred:path.path)
                if(!(calc_distance2d(origin.position,pred.position)<=1.e-5 &&
                  std::abs(std::remainder(tf2::getYaw(pred.orientation)-
                  tf2::getYaw(origin.orientation),2.*M_PI))<=1.e-5))return "r83_prediction";
            }
            const auto dense83=utils::resamplePathWithSpline(
              data.reference_path,planner_data_->parameters.output_path_interval);
            const auto & pts=dense83.points;
            if(pts.size()<2)return "r83_short";
            const auto ego=getEgoPose();
            const auto i=autoware::motion_utils::findNearestIndex(pts,ego.position);
            if(!envelope.clear(pose83(ego),pose83(pts[i].point.pose)))return "r83_ego";
            for(size_t j=1;j<pts.size();++j)
              if(!envelope.clear(pose83(pts[j-1].point.pose),pose83(pts[j].point.pose)))
                return "r83_intrusion";
            if(!receipts_->snapshot(applied,ns,clock_->now().nanoseconds(),series,checked) ||
              collected!=checked) return "r83_changed";
            RCLCPP_INFO(getLogger(),"r83 verified wider clip id=%s ns=%ld",id.c_str(),long(ns));
          }
          current.is_clip_target=true;
          ready=false;
          cached=current;
          candidate=current;
          state.pending=false;
          return "covered";
        };
        const auto reason=stable_shape();
        RCLCPP_DEBUG_THROTTLE(getLogger(),*clock_,400,
          "road support id=%s result=%s pending=%d source=%ld",id.c_str(),reason,
          static_cast<int>(state.pending),static_cast<long>(ns));
      }



      if (ready) {
        // Rebuild from this observation. Do not retain the spatial union of all
        // positions observed while the obstacle moved across the reference.
        auto current = obj;
        if (in_band) current.direction = cached.direction;
        const auto label = utils::getHighestProbLabel(obj.object.classification);
        const auto & param = parameters_->object_parameters.at(label);
        current.envelope_poly = avoidance::createEnvelopePolygon(
          obj, ref, param.envelope_buffer_margin * obj.distance_factor);
        if (current.envelope_poly.outer().size() >= 4) {
          current.is_clip_target = true;
          candidate = current;
          if (state.pending) {
            RCLCPP_INFO(getLogger(),
              "native clip refreshed id=%s source=%ld shift=%.3f lateral=%.3f side_changed=%d",
              id.c_str(), static_cast<long>(ns), moved, lat, static_cast<int>(opposite && !in_band));
            allocate95(current);
            // R97. Only stabilize a confirmed, far, same-side static bank.
            // Use the last applied axes and retain or extend them outwards,
            // never average an edge inward. Keep the exact fresh bank as
            // the R96 retry if the conservative attempt would block the way.
            // Measurements, prediction, locked sites and stop logic are unchanged.
            const auto keep_far97=[&]() {
              namespace bg=boost::geometry;
              if (!receipts_ || opposite || in_band || !valid || !live ||
                  !cached.avoid_margin || !current.avoid_margin ||
                  *cached.avoid_margin!=*current.avoid_margin ||
                  cached.direction==Direction::NONE ||
                  current.direction!=cached.direction ||
                  !(moved<=0.15) || label!=ObjectClassification::UNKNOWN ||
                  current.object.shape.type!=Shape::POLYGON ||
                  cached.object.shape.type!=Shape::POLYGON ||
                  current.is_classification_unstable || cached.is_classification_unstable ||
                  cached.object.classification.empty() ||
                  utils::getHighestProbLabel(cached.object.classification)!=label ||
                  !validFootprint85(cached.object) ||
                  !planner_data_->self_odometry ||
                  planner_data_->dynamic_object->header.frame_id!="map" ||
                  std::any_of(passages_.begin(),passages_.end(),[&](const auto & a){return a.matches(id);}))
                return false;
              const auto & ego=planner_data_->self_odometry->pose.pose;
              const auto & origin=ego.position;
              const double heading=tf2::getYaw(ego.orientation);
              const double horizon=20.+planner_data_->parameters.vehicle_info.max_longitudinal_offset_m;
              const auto ahead=[&](double x, double y){
                return (x-origin.x)*std::cos(heading)+(y-origin.y)*std::sin(heading)>horizon;
              };
              if(!ahead(pos.x,pos.y) ||
                 !(std::abs(lat)>History::side_band_m) ||
                 (lat>0.)!=(!avoidance::isOnRight(current)) ||
                 (lat>0.?1.:-1.)*calc_lateral_deviation(ref,cached.getPosition())<=History::side_band_m ||
                 std::count_if(fresh.begin(),fresh.end(),[&](const auto & o) {
                   return o.object.object_id==current.object.object_id;
                 })!=1)return false;
              const auto before=autoware_utils::to_polygon2d(cached.object);
              const auto after=autoware_utils::to_polygon2d(current.object);
              if(!(bg::distance(before,after)<1.e-6))return false;
              const auto pair=avoidance::generateObstaclePolygonsForDrivableArea(
                ObjectDataArray{cached,current},parameters_,planner_data_->parameters.vehicle_width);
              if(pair.size()!=2 || pair.front().is_left!=pair.back().is_left)return false;
              const auto & held=pair.front().poly;
              const auto & proposal=pair.back().poly;
              if(!held.inners().empty() || !proposal.inners().empty() ||
                 !bg::is_valid(held) || !bg::is_valid(proposal))return false;
              for(const auto & q:held.outer()) {
                if(!ahead(q.x(),q.y()) || !(bg::distance(q,proposal)<=.15))return false;
              }
              // The replacement can already be a subset of the held bank.
              // Otherwise construct an enclosing rectangle in its original
              // orientation. Bound both excess and growth after applying the
              // native margins. No accumulating spatial union along the road.
              auto proposed=current;
              proposed.envelope_poly=cached.envelope_poly;
              if(!bg::covered_by(proposal,held)) {
                const auto & base=cached.envelope_poly.outer();
                if(base.size()!=5 || current.envelope_poly.outer().size()!=5 ||
                   !bg::is_valid(cached.envelope_poly) || !bg::is_valid(current.envelope_poly))
                  return false;
                const double dx=base[1].x()-base[0].x(),dy=base[1].y()-base[0].y();
                const double len=std::hypot(dx,dy);
                if(!(len>1.e-5 && std::isfinite(len)))return false;
                const double cx=dx/len,sy=dy/len;
                double lo=1.e12,hi=-1.e12,bot=1.e12,top=-1.e12;
                const auto absorb=[&](const auto & ring) {
                  for(const auto & q:ring){
                    const double x=cx*q.x()+sy*q.y(),y=cx*q.y()-sy*q.x();
                    lo=std::min(lo,x); hi=std::max(hi,x);
                    bot=std::min(bot,y); top=std::max(top,y);
                  }
                };
                absorb(base);absorb(current.envelope_poly.outer());
                if(!(hi>lo && top>bot && hi-lo<12. && top-bot<12.))return false;
                constexpr double pad97=2.e-6;
                lo-=pad97;hi+=pad97;bot-=pad97;top+=pad97;
                proposed.envelope_poly.clear();
                auto & out=proposed.envelope_poly.outer();
                const auto add=[&](double x,double y){out.emplace_back(cx*x-sy*y,cx*y+sy*x);};
                add(lo,bot);add(lo,top);add(hi,top);add(hi,bot);add(lo,bot);
                if(!bg::is_valid(proposed.envelope_poly))return false;
              }
              const auto proof=avoidance::generateObstaclePolygonsForDrivableArea(
                ObjectDataArray{proposed},parameters_,planner_data_->parameters.vehicle_width);
              if(proof.size()!=1 || proof.front().is_left!=pair.front().is_left)return false;
              const auto & bank=proof.front().poly;
              if(!bank.inners().empty() || !bg::is_valid(bank) ||
                 !bg::covered_by(held,bank) || !bg::covered_by(proposal,bank) ||
                 !bg::covered_by(after,bank) || !bg::covered_by(before,bank))return false;
              for(const auto & q:bank.outer()){
                if(!ahead(q.x(),q.y()) ||
                   !(bg::distance(q,held)<=.15 && bg::distance(q,proposal)<=.15))return false;
              }
              const auto dim=native_clip::reviewSize(current.object.shape);
              const native_clip::Reading key{current.object.object_id.uuid,pos.x,pos.y,
                dim.x,dim.y,static_cast<uint8_t>(label),current.object.shape.type};
              const auto tick=clock_->now().nanoseconds();
              const auto stamp=rclcpp::Time(planner_data_->self_odometry->header.stamp).nanoseconds();
              if(stamp<=0 || tick<stamp || tick-stamp>200000000LL || ns>tick ||
                 !(param.moving_speed_threshold>=0.))return false;
              const auto v=receipts_->check(key,ns,tick,nullptr,std::min(.28,double(param.moving_speed_threshold)));
              if(v.reason || v.latest!=ns)return false;
              current.envelope_poly=std::move(proposed.envelope_poly);
              return true;
            };
            if (keep_far97()) {
              RCLCPP_INFO_THROTTLE(getLogger(),*clock_,500,
                "R97 far bank retained id=%s source=%ld shift=%.3f",id.c_str(),long(ns),moved);
            }
            cached = current;
            state.pending = false;
          }
        }
      }
    }
    // R94. If the filter can no longer generate a *new* margin abreast
    // of a committed obstacle, distinguish this from a physical change.
    // Acknowledgement never moves or deletes the previously verified bank.
    if (live && state.pending && state.missing_margin_ns && receipts_ && !passages_.empty() && it!=fresh.end() && !it->avoid_margin && !it->is_classification_unstable) {
      const auto p=std::find_if(passages_.begin(),passages_.end(),[&](const auto & site){
        return site.bank_margin94>0. && site.offset92==0. && site.matches(id);});
      if(p!=passages_.end() && !support_changed && it->direction==cached.direction &&
         calc_distance2d(it->getPosition(),cached.getPosition())<=.32) {
        const auto validate94=[&]()->const char*{
          namespace sw=native_clip::sweep87;
          namespace bg=boost::geometry;
          const auto & msg=*planner_data_->dynamic_object;
          const auto & car=planner_data_->parameters.vehicle_info;
          const auto & lim=parameters_->object_parameters.at(ObjectClassification::UNKNOWN);
          const double hard=std::max(lim.lateral_hard_margin,lim.lateral_hard_margin_for_parked_vehicle)*
            std::max(1.,cached.distance_factor);
          const auto & raw=msg.objects;
          if(msg.header.frame_id!="map" || !std::isfinite(hard) || hard<.30 ||
             receipts_->recentlyMoving(cached.object.object_id.uuid) ||
             std::count_if(raw.begin(),raw.end(),[&](const auto & a){return a.object_id==cached.object.object_id;})!=1)
            return "motion_or_identity";
          const auto & src=*std::find_if(raw.begin(),raw.end(),[&](const auto & a){return a.object_id==cached.object.object_id;});
          const auto point=[](const auto & a){return sw::Pose{a.position.x,a.position.y,tf2::getYaw(a.orientation)};};
          const auto & kin=src.kinematics;
          const auto dim=native_clip::reviewSize(src.shape);
          const auto pos=point(kin.initial_pose_with_covariance.pose);
          const auto & vel=kin.initial_twist_with_covariance.twist.linear;
          const native_clip::Reading key{src.object_id.uuid,pos.x,pos.y,dim.x,dim.y,
            ObjectClassification::UNKNOWN,src.shape.type,pos.yaw,std::hypot(vel.x,vel.y),dim.z};
          std::vector<native_clip::Reading> samples;
          const auto tick=clock_->now().nanoseconds();
          int64_t revision=0,after=0;
          if(!receipts_->snapshot(key,ns,tick,samples,revision) || samples.size()<4 ||
             revision<ns || ns>tick)return "source";
          // This certifies a duplicate observation, never a new trajectory.
          // Use a fresh measured pose and the full reachable body for the
          // next 200 ms. No old trajectory or stale control is used as evidence.
          const auto & od=*planner_data_->self_odometry;
          const auto stamp=rclcpp::Time(od.header.stamp).nanoseconds();
          if(stamp>tick || tick-stamp>200000000LL)return "odom";
          const auto ego=point(getEgoPose());
          const auto & twist=od.twist.twist;
          const double speed=std::hypot(twist.linear.x,twist.linear.y);
          if(!(speed<=.80 && std::abs(twist.angular.z)<=.20))return "motion";
          if(receipts_->check(key,ns,tick,nullptr,lim.moving_speed_threshold).reason)return "unstable";
          const sw::Body body{car.max_longitudinal_offset_m,car.rear_overhang_m,
                        planner_data_->parameters.vehicle_width*.5};
          const double reach=.20*(speed+.20*body.radius())+.5*1.*.20*.20;
          sw::Sweep sweep;
          if(!sweep.segment(body,ego,ego))return "sweep";
          if(!bg::is_valid(p->constraint.poly))return "invalid_bank";
          autoware_utils_geometry::LineString2d ring;
          for(const auto & pt:p->constraint.poly.outer())ring.emplace_back(pt.x(),pt.y());
          const auto contained=[&](const auto & a) {
            if(a.object_id!=src.object_id || a.shape.type!=Shape::POLYGON ||
               a.classification.empty() || utils::getHighestProbLabel(a.classification)!=ObjectClassification::UNKNOWN ||
               !validFootprint85(a))return false;
            const auto & v=a.kinematics.initial_twist_with_covariance.twist.linear;
            if(!(std::hypot(v.x,v.y)<=std::min(.28,lim.moving_speed_threshold)))return false;
            const auto q=point(a.kinematics.initial_pose_with_covariance.pose);
            if(!sw::valid(q) || sw::gap(point(p->observed.pose),q)>.32)return false;
            const auto poly=autoware_utils::to_polygon2d(a);
            if(bg::distance(poly,p->observed.poly)>1.e-5 || !(bg::distance(poly,ring)>hard))return false;
            sw::Poly shape;
            for(const auto & vertex:poly.outer()) {
              if(!bg::within(vertex,p->constraint.poly))return false;
              shape.outer().emplace_back(vertex.x(),vertex.y());
            }
            bg::correct(shape);
            if(!sweep.test(shape,hard,reach))return false;
            // Predictions are not current measurements. Test their complete
            // swept footprints separately against the prior corridor instead
            // of inflating the current polygon in *every* direction.
            for(const auto & track:a.kinematics.predicted_paths) {
              if(track.path.empty())return false;
              for(const auto & dest:track.path) {
                const auto pred=point(dest);
                if(!sw::valid(pred)||sw::turn(q,pred)>1.e-5)return false;
              }
              sw::Poly hull;
              bg::model::multi_point<sw::P> cloud;
              double radius=0.;
              for(const auto & v:shape.outer()) {
                radius=std::max(radius,std::hypot(v.x()-q.x,v.y()-q.y));
                cloud.emplace_back(v);
                for(const auto & dest:track.path) {
                  const auto r=point(dest);
                  cloud.emplace_back(v.x()+r.x-q.x,v.y()+r.y-q.y);
                }
              }
              bg::convex_hull(cloud,hull);
              if(!sweep.test(hull,.30,reach+radius*1.e-5))return false;
            }
            return true;
          };
          if(!contained(cached.object))return "old_site_or_sweep";
          if(!contained(src))return "new_site_or_sweep";
          bool same=false;
          for(const auto & a:samples) {
            if(!a.observed || !contained(*a.observed))return "history";
            if(a.source_ns==ns && *a.observed==src)same=true;
          }
          const auto end=clock_->now().nanoseconds();
          if(!same || end-stamp>200000000LL || receipts_->recentlyMoving(key.id) ||
             !receipts_->snapshot(key,ns,end,samples,after) || after!=revision)return "changed_in_check";
          return nullptr;
        };
        auto answer=validate94();
        // If a callback overlapped the snapshot, validate every observation
        // again under the new revision. Never reuse a stale verdict.
        if(answer && std::string(answer)=="changed_in_check") answer=validate94();
        if(!answer && previous_wait95 && ns<=previous_wait95) answer="need_new_source";
        if(!answer && !physical_pending95) {
          state.pending=false;
          state.missing_margin_ns=0;
          candidate=cached;
        }
        if(answer || previous_wait95) {
          RCLCPP_INFO(getLogger(),"R95 metadata id=%s result=%s source=%ld prior=%ld pending=%d time=%.3f",
            id.c_str(),answer?answer:"reconfirmed",long(ns),long(previous_wait95),
            int(state.pending),clock_->now().seconds());
        }
      }
    }

    // No fresh or stable observation means no relaxation of a pending constraint.
    // A repeated frame cannot complete a pending change.
    if (state.pending) {
      waiting_for_clip_ = true;
      if (std::getenv("CCAR_TRACE_SWEEP") && std::any_of(passages_.begin(),passages_.end(),
           [&](const auto & p){return p.matches(id);})) {
        RCLCPP_INFO(getLogger(),"R95 pending id=%s ns=%ld metadata=%d live=%d found=%d margin=%d support=%d time=%.3f",
          id.c_str(),long(ns),int(state.missing_margin_ns>0),int(live),int(it!=fresh.end()),
          int(it!=fresh.end()&&it->avoid_margin.has_value()),int(support_changed),clock_->now().seconds());
      }
      RCLCPP_DEBUG(getLogger(),"r83 pending id=%s fresh=%d ns=%ld",id.c_str(),
        static_cast<int>(live && it!=fresh.end()),long(ns));
    }
    allocate95(candidate);
    confirmed_clips_.push_back(std::move(candidate));
  }
  for (auto it = clip_history_.begin(); it != clip_history_.end();) {
    if (!retained.count(it->first)) it = clip_history_.erase(it);
    else ++it;
  }
}

namespace
{
using ClipConstraint = DrivableAreaInfo::Obstacle;

// Project the WHOLE buffered obstacle onto the measured longitudinal axis.
// The frontmost vertex relative to the rear plane is the last to clear.
double rearClearanceRemaining(
  const ClipConstraint & clip, const geometry_msgs::msg::Pose & ego, const double rear)
{
  const double yaw = tf2::getYaw(ego.orientation);
  const double c = std::cos(yaw), s = std::sin(yaw);
  double far = -std::numeric_limits<double>::infinity();
  for (const auto & p : clip.poly.outer()) {
    const double projected =
      (p.x() - ego.position.x) * c + (p.y() - ego.position.y) * s + rear;
    if (!std::isfinite(projected)) return std::numeric_limits<double>::infinity();
    far = std::max(far, projected);
  }
  return far;
}

// Keep the applied boundary unchanged until the last buffered corner is
// behind the rear bumper. Only the retained planning constraint then recedes
// outwards over one vehicle width of clearance. This leaves the longitudinal
// coordinates unchanged. Never move a live observation or change its margin.
ClipConstraint trailingConstraint(
  const ClipConstraint & held, const geometry_msgs::msg::Pose & ego,
  const double rear, const double width)
{
  const double remaining = rearClearanceRemaining(held, ego, rear);
  if (!std::isfinite(remaining) || remaining >= 0.0 || !(width > 0.0)) return held;
  const double yaw = tf2::getYaw(ego.orientation);
  const double lateral = std::min(-remaining, width) * (held.is_left ? 1.0 : -1.0);
  const double dx = -std::sin(yaw) * lateral, dy = std::cos(yaw) * lateral;
  auto clip = held;
  clip.pose.position.x += dx;
  clip.pose.position.y += dy;
  for (auto & v : clip.poly.outer()) {
    v.x() += dx;
    v.y() += dy;
  }
  return clip;
}

bool sameConstraint(const ClipConstraint & a, const ClipConstraint & b)
{
  const auto & x = a.poly.outer();
  const auto & y = b.poly.outer();
  return a.is_left == b.is_left && x.size() == y.size() &&
    std::equal(x.begin(), x.end(), y.begin(), [](const auto & p, const auto & q) {
      return p.x() == q.x() && p.y() == q.y();
    });
}
}  // namespace

// Bind a replacement ID only to the original measured footprint. Never extend
// a track by chaining overlapping padded polygons. The association does not
// manufacture stability, bypass obstacle_stop, or suppress a new observation.
void StaticObstacleAvoidanceModule::associatePassages(
  const AvoidancePlanningData & data, const ObjectDataArray & /*filtered*/)
{
  if (!receipts_ || data.reference_path.points.empty()) return;
  const auto & msg = *planner_data_->dynamic_object;
  // UUID turnover may happen while a replacement is still acquiring a
  // classification in the avoidance filter. Associate from measured frames
  // only. This never adds a new boundary or changes a real detection.
  const auto & fresh=msg.objects;
  const int64_t ns = rclcpp::Time(msg.header.stamp).nanoseconds();
  const auto & pts=data.reference_path.points;
  std::set<std::string> live;
  for (const auto & o : msg.objects) live.insert(to_hex_string(o.object_id));
  std::vector<std::pair<size_t,std::string>> links;
  for (size_t i=0; i<passages_.size(); ++i) {
    auto & p=passages_[i];
    if (live.count(p.last_track)) {
      p.last_seen_ns=std::max(ns,p.last_seen_ns);
      continue;
    }
    if (ns<=p.last_seen_ns || ns-p.last_seen_ns>2500000000LL) continue;
    for (const auto & o : fresh) {
      const auto id=to_hex_string(o.object_id);
      if (!live.count(id) ||
          std::any_of(passages_.begin(),passages_.end(),[&](const auto & x){
            return x.matches(id); })) continue;
      if (o.classification.empty() || o.shape.type!=p.shape ||
          utils::getHighestProbLabel(o.classification)!=p.label) continue;
      const auto & vel=o.kinematics.initial_twist_with_covariance.twist.linear;
      if (!(std::hypot(vel.x,vel.y)<=0.28)) continue;
      const auto & pos=o.kinematics.initial_pose_with_covariance.pose.position;
      if (!(std::hypot(pos.x-p.observed.pose.position.x,pos.y-p.observed.pose.position.y)<=0.85)) continue;
      const auto & ref=pts[autoware::motion_utils::findNearestIndex(pts,pos)].point.pose;
      const auto lat=calc_lateral_deviation(ref,pos);
      if (!std::isfinite(lat) || std::abs(lat)<native_clip::History::side_band_m ||
          (lat>0)!=p.observed.is_left) continue;
      if (!validFootprint85(o)) continue;
      const auto now_shape=autoware_utils::to_polygon2d(o);
      if (now_shape.outer().size()<4) continue;
      const auto contains=[](const auto & poly,const auto & center) {
        return boost::geometry::distance(
          autoware_utils::Point2d(center.x,center.y),poly)<1.e-4;
      };
      if (!contains(p.observed.poly,pos) || !contains(now_shape,p.observed.pose.position)) continue;
      links.emplace_back(i,id);
    }
  }
  for (const auto & link:links) {
    if (std::count_if(links.begin(),links.end(),[&](const auto & x){
          return x.first==link.first || x.second==link.second; })!=1) continue;
    const auto it=std::find_if(fresh.begin(),fresh.end(),[&](const auto & x){
      return to_hex_string(x.object_id)==link.second; });
    if (it==fresh.end()) continue;
    auto & p=passages_[link.first];
    const auto d=native_clip::reviewSize(it->shape);
    const auto pos=it->kinematics.initial_pose_with_covariance.pose.position;
    const native_clip::Reading reading{
      it->object_id.uuid,pos.x,pos.y,d.x,d.y,p.label,p.shape};
    const auto check=receipts_->check(reading,ns,clock_->now().nanoseconds());
    if (check.reason) {
      RCLCPP_DEBUG(getLogger(),"native association deferred previous=%s next=%s reason=%s",
        p.last_track.c_str(),link.second.c_str(),check.reason);
      continue;
    }
    RCLCPP_INFO(getLogger(),"native passage associated id=%s previous=%s next=%s n=%zu time=%.3f",
      p.id.c_str(),p.last_track.c_str(),link.second.c_str(),check.count,clock_->now().seconds());
    p.last_track=link.second;
    p.last_seen_ns=ns;
  }
}



bool StaticObstacleAvoidanceModule::coversSite91(
  const Passage & p, const ObjectData & o) const
{
  if (!p.matches(to_hex_string(o.object.object_id))) return false;
  // Keep the previous site until the tail really clears it. A track that
  // slides sideways, jitters, or overlaps the old site must not accumulate
  // duplicate constraints. Use the gap between measured polygons, not centres.
  if (p.label != ObjectClassification::UNKNOWN || o.object.classification.empty() ||
      utils::getHighestProbLabel(o.object.classification) != p.label ||
      !validFootprint85(o.object) || p.observed.poly.outer().size() < 4) return true;
  const auto now_poly = autoware_utils::to_polygon2d(o.object);
  const auto ego = getEgoPose();
  const auto yaw = tf2::getYaw(ego.orientation);
  const auto along = [&](const auto & q) {
    return (q.x()-ego.position.x)*std::cos(yaw)+(q.y()-ego.position.y)*std::sin(yaw);
  };
  if (!std::isfinite(yaw) || now_poly.outer().size() < 4) return true;
  double last = -std::numeric_limits<double>::infinity();
  double next = std::numeric_limits<double>::infinity();
  for (const auto & q : p.observed.poly.outer()) {
    if (!std::isfinite(along(q))) return true;
    last = std::max(last, along(q));
  }
  for (const auto & q : now_poly.outer()) {
    if (!std::isfinite(along(q))) return true;
    next = std::min(next, along(q));
  }
  const auto & v = planner_data_->parameters.vehicle_info;
  const auto length = v.max_longitudinal_offset_m + v.rear_overhang_m;
  return !(length > 0.0 && next > 0.0 && next-last > length);
}

// A receipt is evidence about a track. Vacancy is evidence about a place.
// Require BOTH unoccluded free grid cells and no intersecting raw object,
// including IDs rejected by the static avoidance filter. No expiry frees a bank.
void StaticObstacleAvoidanceModule::checkVacancy92(Passage & p)
{
  const auto & obj = planner_data_->dynamic_object;
  const auto & grid = planner_data_->occupancy_grid;
  const auto & odom = planner_data_->self_odometry;
  const auto now = clock_->now().nanoseconds();
  const auto reset = [&](const char * why) {
    if (p.offset92>0.) RCLCPP_INFO(getLogger(),
      "R92 hold original id=%s reason=%s time=%.3f",p.id.c_str(),why,now*1e-9);
    p.clear92=0; p.start92=0; p.retreat92=0; p.offset92=0.;
    p.stopped_site93=false;
  };
  // A timing gap cannot certify more free space. Freeze the last accepted
  // taper (never advance it from wall time) and require full fresh evidence
  // before continuing. Reoccupation still restores the original constraint.
  const auto pause=[&]() {
    if(p.retreat92)RCLCPP_INFO(getLogger(),"R92 paused id=%s offset=%.3f time=%.3f",
      p.id.c_str(),p.offset92,now*1e-9);
    p.clear92=0; p.start92=0; p.retreat92=0;
  };
  if (!obj || !grid || !odom || obj->header.frame_id!="map" || grid->header.frame_id!="map" ||
      odom->header.frame_id!="map") return reset("frame");
  const auto g=rclcpp::Time(grid->header.stamp).nanoseconds();
  const auto t=rclcpp::Time(obj->header.stamp).nanoseconds();
  const auto u=rclcpp::Time(odom->header.stamp).nanoseconds();
  const auto fresh=[&](int64_t x) {return x>0 && now>=x && now-x<=500000000LL;};
  if (!fresh(g) || !fresh(t) || !fresh(u) || std::abs(t-g)>250000000LL ||
      t<p.objects92 || g<p.grid92) return pause();
  const auto & pose=odom->pose.pose;
  const auto & v=planner_data_->parameters.vehicle_info;
  const double yaw=tf2::getYaw(pose.orientation);
  const auto & o=pose.position;
  const double c=std::cos(yaw), s=std::sin(yaw);
  const auto & raw=p.observed.poly;
  if (!std::isfinite(o.x+o.y+yaw) || raw.outer().size()<4 || !boost::geometry::is_valid(raw) ||
      p.constraint.poly.outer().size()<4) return reset("geometry");
  double near=1e6;
  for (const auto & a:p.constraint.poly.outer()) {
    const double ds=c*(a.x()-o.x)+s*(a.y()-o.y)-v.max_longitudinal_offset_m;
    if (!std::isfinite(ds)) return reset("invalid");
    near=std::min(near,ds);
  }
  // A planning buffer can be close to a stopped vehicle while the physical
  // site remains well ahead. Never start this branch alongside the vehicle.
  constexpr double buffer=.50;
  const auto & vel=odom->twist.twist.linear;
  const double speed=std::hypot(vel.x,vel.y);
  const bool stopped_review=p.stopped_site93 || (p.offset92==0. && near<2.0);
  if (near<1.0 || !(speed<0.20)) return reset("committed");
  double raw_front=1e6;
  if (stopped_review) {
    for(const auto & a:raw.outer()) {
      const double ds=c*(a.x()-o.x)+s*(a.y()-o.y)-v.max_longitudinal_offset_m;
      if (!std::isfinite(ds)) return reset("invalid_site");
      raw_front=std::min(raw_front,ds);
    }
    // Check physical clearance including the full occupancy review band.
    // Keep this stricter motion test active throughout retraction and pauses.
    if (!(raw_front-buffer>=2.0 && speed<=0.05 &&
          std::abs(odom->twist.twist.angular.z)<=0.05)) {
      return reset("near_site_not_stationary_or_too_close");
    }
    if (!p.stopped_site93) {
      p.clear92=0; p.start92=0;
      p.stopped_site93=true;
      p.x93=o.x; p.y93=o.y; p.heading93=yaw;
    }
    const double dh=yaw-p.heading93;
    if (!(std::hypot(o.x-p.x93,o.y-p.y93)<=0.10 &&
          std::abs(std::atan2(std::sin(dh),std::cos(dh)))<=0.04)) {
      return reset("near_site_pose_drift");
    }
  }
  const auto & m=grid->info;
  const auto & origin=m.origin;
  const double cell=m.resolution;
  const auto & q=origin.orientation;
  if (!(cell>0.01 && cell<=0.51) || !std::isfinite(origin.position.x+origin.position.y) ||
      !(std::abs(q.x)+std::abs(q.y)+std::abs(q.z)<1e-6 && std::abs(std::abs(q.w)-1.)<1e-6) ||
      !m.width || !m.height || grid->data.size()!=size_t(m.width)*m.height)
    return reset("grid");
  double xl=1e9,yl=1e9,xh=-1e9,yh=-1e9;
  for (const auto & a:raw.outer()) {
    if (!std::isfinite(a.x()+a.y())) return reset("invalid");
    xl=std::min(xl,a.x()); xh=std::max(xh,a.x()); yl=std::min(yl,a.y()); yh=std::max(yh,a.y());
  }
  // Keep large, partially observed or out-of-map sites on the R91 rear-clear path.
  if (xh-xl>3.0 || yh-yl>3.0) return reset("large");
  for (const auto & sample:obj->objects) {
    const auto & pos=sample.kinematics.initial_pose_with_covariance.pose.position;
    if (!std::isfinite(pos.x+pos.y)) return reset("invalid_object");
    const auto shape=autoware_utils::to_polygon2d(sample);
    if (shape.outer().size()<4) return reset("missing_footprint");

    double ax=1e9,ay=1e9,bx=-1e9,by=-1e9;
    for (const auto & a:shape.outer()) {
      if(!std::isfinite(a.x()+a.y()))return reset("invalid_object");
      ax=std::min(ax,a.x());bx=std::max(bx,a.x());ay=std::min(ay,a.y());by=std::max(by,a.y());
    }
    const bool intersects=!(ax>xh+buffer || ay>yh+buffer || bx<xl-buffer || by<yl-buffer);
    if (intersects && (!boost::geometry::is_valid(shape) ||
        !(boost::geometry::distance(raw,shape)>buffer))) return reset("occupied");
  }
  // All cells touching the buffered footprint must be explicitly free.
  // Half a cell diagonal conservatively covers cells grazed by the perimeter.
  const double pad=buffer+cell*0.707107;
  if (xl-pad<origin.position.x || yl-pad<origin.position.y ||
      xh+pad>=origin.position.x+cell*m.width || yh+pad>=origin.position.y+cell*m.height)
    return reset("unobserved");
  const size_t x0=(xl-pad-origin.position.x)/cell,x1=(xh+pad-origin.position.x)/cell;
  const size_t y0=(yl-pad-origin.position.y)/cell,y1=(yh+pad-origin.position.y)/cell;
  if (x1>=m.width || y1>=m.height || (x1-x0+1)*(y1-y0+1)>1024) return reset("coverage");
  size_t checked=0;
  for(size_t y=y0;y<=y1;++y)for(size_t x=x0;x<=x1;++x){
    const autoware_utils::Point2d pt(origin.position.x+(x+.5)*cell,origin.position.y+(y+.5)*cell);
    if(boost::geometry::distance(pt,raw)>pad)continue;
    const auto val=grid->data[y*m.width+x];
    if(val<0)return reset("unknown_cell");
    if(val>20)return reset("occupied_cell");
    ++checked;
  }
  if(!checked)return reset("no_cells");
  if(g==p.grid92 || t==p.objects92)return;
  if (g-p.grid92>450000000LL || t-p.objects92>450000000LL) pause();
  p.grid92=g;p.objects92=t;
  if (!p.clear92) p.start92=std::max(g,t);
  ++p.clear92;
  if(p.clear92<5 || std::min(g,t)-p.start92<800000000LL)return;
  if(!p.retreat92) {
    if(p.offset92==0.)p.yaw92=yaw;
    if(p.stopped_site93) {
      RCLCPP_INFO(getLogger(),"R93 stopped clearance id=%s inflated=%.3f raw=%.3f speed=%.3f time=%.3f",
        p.id.c_str(),near,raw_front,speed,now*1e-9);
    }
    RCLCPP_INFO(getLogger(),"R92 vacancy id=%s cells=%zu frames=%u ahead=%.2f time=%.3f",
      p.id.c_str(),checked,p.clear92,near,now*1e-9);
  }
  // Recede towards the original obstacle side, leaving all live clips intact.
  const double dt=p.retreat92 ? (now-p.retreat92)*1e-9 : 0.1;
  p.offset92+=std::clamp(dt,0.,0.16);
  p.retreat92=now;
}

void StaticObstacleAvoidanceModule::retireSiteCache92(const Passage & p)
{
  const auto at_old_site=[&](const ObjectData & obj) {
    if(!p.matches(to_hex_string(obj.object.object_id)) || !validFootprint85(obj.object))return false;
    const auto poly=autoware_utils::to_polygon2d(obj.object);
    return poly.outer().size()>=4 && boost::geometry::distance(p.observed.poly,poly)<=.50;
  };
  // Remove only record(s) at this site. A same-ID observation elsewhere
  // must keep its geometry, pending flag and native stopping constraints.
  for (auto * cache:{&clip_objects_,&confirmed_clips_,&stored_objects_}) {
    cache->erase(std::remove_if(cache->begin(),cache->end(),at_old_site),cache->end());
  }
  for (const auto & id:{p.id,p.last_track}) {
    if(std::none_of(clip_objects_.begin(),clip_objects_.end(),[&](const ObjectData & x){
      return to_hex_string(x.object.object_id)==id;})) {
      clip_history_.erase(id);denial_log_.erase(id);
    }
  }
  provisional91_.erase(std::remove_if(provisional91_.begin(),provisional91_.end(),
    [&](const AppliedBank91 & bank){return at_old_site(bank.sample);}),provisional91_.end());
}

bool StaticObstacleAvoidanceModule::oppositeSite92(const ObjectData & o,const bool left) const
{
  const auto pos=o.getPosition();
  const auto now=clock_->now().nanoseconds();
  return std::any_of(recent92_.begin(),recent92_.end(),[&](const RecentSite92 & q){
    const auto delta=std::hypot(pos.x-q.x,pos.y-q.y);
    return left!=q.left && delta>=1.0 && delta<=8.0 && now>=q.released &&
      now-q.released<=15000000000LL;
  });
}


void StaticObstacleAvoidanceModule::releasePassedClips()
{
  const auto ego = getEgoPose();
  const auto rear = planner_data_->parameters.vehicle_info.rear_overhang_m;
  const auto now=clock_->now().nanoseconds();
  recent92_.erase(std::remove_if(recent92_.begin(),recent92_.end(),[&](const auto & r){
    return now<r.released || now-r.released>15000000000LL;
  }),recent92_.end());
  // This history only admits a new lock after a confirmed relocation.
  // It never classifies a target for obstacle_stop or edits a live detection.
  if(recent92_.empty() || !planner_data_->dynamic_object) {
    observed92_.clear();
  } else {
    const auto & raw=*planner_data_->dynamic_object;
    const auto stamp=rclcpp::Time(raw.header.stamp).nanoseconds();
    if(stamp<=0 || stamp>now || now-stamp>500000000LL || raw.header.frame_id!="map") {
      observed92_.clear();
    } else {
      std::unordered_map<std::string, StableSite92> incoming;
      std::unordered_set<std::string> duplicates;
      for (const auto & obj:raw.objects) {
        const auto & x=obj.kinematics.initial_pose_with_covariance.pose.position;
        const auto & vel=obj.kinematics.initial_twist_with_covariance.twist.linear;
        const double h=obj.shape.dimensions.z;
        const auto id=to_hex_string(obj.object_id);
        if (!duplicates.insert(id).second) {incoming.erase(id); continue;}
        if (!std::isfinite(x.x+x.y+h) || !(h>0.) || !(std::hypot(vel.x,vel.y)<=0.28) ||
            std::none_of(recent92_.begin(),recent92_.end(),[&](const auto & site){
              return std::hypot(x.x-site.x,x.y-site.y)<=8.;
            }))continue;
        auto prev=observed92_.find(id);
        StableSite92 a{x.x,x.y,h,stamp,stamp};
        if(prev!=observed92_.end()) {
          const auto & y=prev->second;
          if(stamp>=y.last && stamp-y.last<=450000000LL &&
             std::hypot(x.x-y.x,x.y-y.y)<=.32 && std::abs(h-y.height)<=.30) {
            a=y;
            a.last=stamp;
          }
        }
        incoming.emplace(id,a);
      }
      observed92_.swap(incoming);
    }
  }
  const auto passed = [&](Passage & p) {
    checkVacancy92(p);
    if(p.offset92>=planner_data_->parameters.vehicle_width+1.) {
      const auto & pos=p.observed.pose.position;
      recent92_.push_back({pos.x,pos.y,p.observed.is_left,now});
      retireSiteCache92(p);
      RCLCPP_INFO(getLogger(),"R92 vacant released id=%s frames=%u offset=%.3f time=%.3f",
        p.id.c_str(),p.clear92,p.offset92,now*1e-9);
      return true;
    }
    const auto remaining = rearClearanceRemaining(p.constraint, ego, rear);
    if (!std::isfinite(remaining) || remaining >= -planner_data_->parameters.vehicle_width) return false;
    RCLCPP_INFO(
      getLogger(), "native passage released id=%s rear_remaining=%.3f time=%.3f",
      p.id.c_str(), remaining, clock_->now().seconds());
    return true;
  };
  passages_.erase(std::remove_if(passages_.begin(), passages_.end(), passed), passages_.end());
}

void StaticObstacleAvoidanceModule::includePassages(DrivableAreaInfo & current, bool own95) const
{
  // Limit rear trimming to polygons supplied by this module, before combining
  // any upstream constraints. Do not edit the track, raw target or stop logic.
  // Clip on the complete buffered footprint, never the centre or a single corner.
  const auto & car95=planner_data_->parameters.vehicle_info;
  const auto ego95=getEgoPose();
  const auto & od95=*planner_data_->self_odometry;
  const auto age95=clock_->now().nanoseconds()-rclcpp::Time(od95.header.stamp).nanoseconds();
  const auto & pts95=avoid_data_.reference_path.points;
  const bool forward95=age95>=0 && age95<=200000000LL && od95.twist.twist.linear.x>=-.05 &&
    pts95.size()>1 && autoware::motion_utils::isDrivingForward(pts95).value_or(false);
  const auto clear95=[&](const ClipConstraint & bank){
    if(!forward95 || bank.poly.outer().size()<4 || !boost::geometry::is_valid(bank.poly))return false;
    const double rem=rearClearanceRemaining(bank,ego95,car95.rear_overhang_m);
    if(!(rem<-.20 && std::isfinite(rem)))return false;
    // Also require the polygon to project behind the ego on the road.
    const auto start=planner_data_->findEgoIndex(pts95);
    for(const auto & a:bank.poly.outer()){
      auto q=ego95.position;
      q.x=a.x();q.y=a.y();
      const auto k=autoware::motion_utils::findNearestIndex(pts95,q);
      if(k>=start)return false;
    }
    return true;
  };
  if(own95 && forward95) {
    auto & items=current.obstacles;
    const auto original=items.size();
    items.erase(std::remove_if(items.begin(),items.end(),clear95),items.end());
    if(original!=items.size())RCLCPP_DEBUG(getLogger(),"R95 cleared rear clips n=%zu",original-items.size());
  }

  // Use both the retained constraint and all current polygons, including changed targets.
  // The native clipping code merges overlapping polygons on the same side.
  for (const auto & p : passages_) {
    // R94: a selected detour side is NOT a measurement. Map only an
    // unchanged, matched, static observation to that side. Never drop another polygon.
    if(p.bank_margin94>0. && receipts_) {
      for (const auto & o:clip_objects_) {
        const auto key=to_hex_string(o.object.object_id);
        const auto hit=clip_history_.find(key);
        if(!p.matches(key) || hit==clip_history_.end() || (hit->second.pending && !hit->second.missing_margin_ns) ||
           receipts_->recentlyMoving(o.object.object_id.uuid) ||
           !validFootprint85(o.object) || boost::geometry::distance(
             p.observed.poly,autoware_utils::to_polygon2d(o.object))>1e-4) continue;
        const auto src=avoidance::generateObstaclePolygonsForDrivableArea(
          ObjectDataArray{o},parameters_,planner_data_->parameters.vehicle_width);
        if(src.size()!=1 || src[0].is_left!=p.observed.is_left)continue;
        const auto fitted=fitBank94(o,parameters_,planner_data_->parameters.vehicle_width,
          p.bank_margin94,p.constraint.is_left);
        if(!fitted)continue;
        // Do not replace an unconfirmed physical bank. For a missing
        // recommendation only, keep the *identical* certified geometry.
        if(hit->second.pending && !sameConstraint(*fitted,p.constraint)) continue;
        for(auto & a:current.obstacles)if(sameConstraint(a,src.front()))a=*fitted;
      }
    }
    const auto & params = planner_data_->parameters;
    auto next = trailingConstraint(
      p.constraint, getEgoPose(), params.vehicle_info.rear_overhang_m, params.vehicle_width);
    if (p.offset92>0.) {
      const auto delta=p.offset92*(next.is_left?1.:-1.);
      const double dx=-std::sin(p.yaw92)*delta,dy=std::cos(p.yaw92)*delta;
      next.pose.position.x+=dx; next.pose.position.y+=dy;
      for(auto & a:next.poly.outer()){a.x()+=dx;a.y()+=dy;}
    }
    if(own95 && clear95(p.constraint)) {
      for(auto & bank:current.obstacles)if(sameConstraint(bank,p.constraint))bank=next;
    }
    if (std::none_of(current.obstacles.begin(), current.obstacles.end(), [&](const auto & o) {
        return sameConstraint(p.constraint, o) || sameConstraint(next, o);
      })) {
      current.obstacles.push_back(next);
    }
  }
}

void StaticObstacleAvoidanceModule::retainAppliedClips(const PathWithLaneId & path, const PathWithLaneId * base94, DrivableAreaInfo * banks94)
{
  provisional91_.clear();
  if (path.points.size() < 2 || clip_objects_.empty()) return;
  const auto & vehicle = planner_data_->parameters.vehicle_info;
  const auto ego = getEgoPose();
  const auto ns = rclcpp::Time(planner_data_->dynamic_object->header.stamp).nanoseconds();
  const auto now = clock_->now().nanoseconds();
  for (auto it = denial_log_.begin(); it != denial_log_.end();) {
    if (now < it->second.second || now - it->second.second > 5000000000LL)
      it = denial_log_.erase(it);
    else ++it;
  }
  // Stopped first locks are limited to a full path and a verified static site.
  const double vx = planner_data_->self_odometry->twist.twist.linear.x;
  // Allow an already applied, stable constraint to be locked while rolling
  // towards the wall. This extends the geometric check only. It does not
  // change the native stopping distance or the turn/obstacle margins.
  constexpr double approach_m = 8.0 + 3.0;
  const auto ahead = vehicle.max_longitudinal_offset_m + approach_m;
  const auto start = planner_data_->findEgoIndex(path.points);
  autoware_utils_geometry::LineString2d ref;
  auto previous = path.points[start].point.pose.position;
  double arc = 0.0;
  for (auto i = start; i < path.points.size(); ++i) {
    const auto & pos = path.points[i].point.pose.position;
    arc += std::hypot(pos.x - previous.x, pos.y - previous.y);
    ref.emplace_back(pos.x, pos.y);
    if (arc >= ahead) break;
    previous = pos;
  }
  if (ref.size() < 2) return;
  const double half_width = planner_data_->parameters.vehicle_width / 2.0;
  for (const auto & o : clip_objects_) {
    auto rec = clip_history_.find(to_hex_string(o.object.object_id));
    if (rec == clip_history_.end()) continue;
    // An overlapping boundary point belonging to another polygon cannot
    // establish that a deferred clip has ever been applied.
    if (rec->second.pending && (rec->second.applied_ns <= 0 ||
        now < rec->second.applied_ns || now-rec->second.applied_ns > 350000000LL)) continue;
    const auto poly = avoidance::generateObstaclePolygonsForDrivableArea(
      ObjectDataArray{o}, parameters_, 2. * half_width);
    if (poly.size()!=1 || poly.front().poly.outer().size()<4) continue;
    const auto & bound = poly.front().is_left ? path.left_bound : path.right_bound;
    if (std::any_of(bound.begin(), bound.end(), [&](const auto & p) {
      return boost::geometry::distance(autoware_utils::Point2d(p.x,p.y), poly.front().poly) < 1e-3;
    })) {
      rec->second.applied_ns = now;
      // Only a *previously applied* second bank of the same forward track,
      // not another target, not a permission to commit a moving object.
      const auto key=to_hex_string(o.object.object_id);
      if (std::any_of(passages_.begin(),passages_.end(),[&](const Passage & held){
          return held.matches(key) && !coversSite91(held,o);}) &&
          std::none_of(passages_.begin(),passages_.end(),[&](const Passage & held){
          return coversSite91(held,o);}) && boost::geometry::is_valid(poly.front().poly))
        provisional91_.push_back({o,poly.front(),now});
    }
  }
  for (const auto & o : clip_objects_) {
    const auto id = to_hex_string(o.object.object_id);
    if (std::any_of(passages_.begin(), passages_.end(), [&](const Passage & p) {
        return coversSite91(p, o);
      })) continue;
    const bool revisit = std::any_of(passages_.begin(), passages_.end(),
      [&](const Passage & p) {return p.matches(id);});
    const auto pos = o.getPosition();
    const double yaw = tf2::getYaw(ego.orientation);
    const double station = (pos.x - ego.position.x) * std::cos(yaw) +
                           (pos.y - ego.position.y) * std::sin(yaw);
    native_clip::Verdict v{"no_reader", 0, 0, 0, 0, 0};
    const auto deny = [&](const char * reason) {
      auto & prev = denial_log_[id];
      if (!prev.first.empty() && now >= prev.second &&
          now - prev.second < (prev.first == reason ? 1500000000LL : 300000000LL)) return;
      prev = {reason, now};
      RCLCPP_INFO(getLogger(),
        "native passage rejected id=%s reason=%s receipt_reason=%s n=%zu plan_ns=%ld latest_ns=%ld"
        " receipt_age_ms=%.1f latest_age_ms=%.1f plan_age_ms=%.1f station=%.2f speed=%.3f time=%.3f",
        id.c_str(), reason, v.reason ? v.reason : "stable", v.count, static_cast<long>(ns), static_cast<long>(v.latest),
        v.latest ? (v.received - v.latest) * 1e-6 : -1.0,
        v.latest ? (now - v.latest) * 1e-6 : -1.0, (now - ns) * 1e-6, station, vx, now * 1e-9);
    };
    // Evaluate the leading *visible edge*, not just the centre of a wide box.
    // The eight metre stop margin itself stays in the velocity planner.
    if (!validFootprint85(o.object)) { deny("invalid_polygon_footprint"); continue; }
    const auto footprint = autoware_utils::to_polygon2d(o.object);
    if (footprint.outer().size()<4) { deny("invalid_footprint"); continue; }
    double near_station=station;
    for (const auto & vertex : footprint.outer()) {
      const double s=(vertex.x()-ego.position.x)*std::cos(yaw)+
                     (vertex.y()-ego.position.y)*std::sin(yaw);
      if (!std::isfinite(s)) { near_station=std::numeric_limits<double>::infinity(); break; }
      near_station=std::min(near_station,s);
    }
    if (!(station > 0.0 && near_station <= ahead && station <= ahead+3.0)) {
      if (station >= -1.0 && station < ahead + 2.0) deny("outside_approach");
      continue;
    }
    // A replacement can be evaluated at rest. Require a recent verified
    // vacancy, a distinct site on the other side and an active applied clip.
    const auto & refpt=path.points[autoware::motion_utils::findNearestIndex(path.points,pos)].point.pose;
    const auto lateral92=calc_lateral_deviation(refpt,pos);
    const bool replacement92=std::abs(lateral92)>=native_clip::History::side_band_m &&
      oppositeSite92(o,lateral92>0.) && near_station>vehicle.max_longitudinal_offset_m;
    const auto & odom94=*planner_data_->self_odometry;
    const auto odAge94=now-rclcpp::Time(odom94.header.stamp).nanoseconds();
    const bool first94=base94 && banks94 && passages_.empty() && recent92_.empty() &&
      odAge94>=0 && odAge94<=200000000LL &&
      std::hypot(vx,odom94.twist.twist.linear.y)<=.05 &&
      near_station>vehicle.max_longitudinal_offset_m &&
      !replacement92 && !revisit && autoware::motion_utils::isDrivingForward(base94->points).value_or(false);
    if (!std::isfinite(vx) || (vx<=0.05 && !first94 && (!replacement92 || vx< -0.05))) {
      deny("not_advancing"); continue;
    }
    if (!o.avoid_margin || !std::isfinite(*o.avoid_margin) || *o.avoid_margin <= 0.0 ||
        o.object.classification.empty()) { deny("invalid_margin_or_label"); continue; }
    const auto d = native_clip::reviewSize(o.object.shape);
    native_clip::Reading applied{o.object.object_id.uuid, pos.x, pos.y, d.x, d.y,
      static_cast<uint8_t>(utils::getHighestProbLabel(o.object.classification)), o.object.shape.type};
    const auto lock_label = utils::getHighestProbLabel(o.object.classification);
    const auto speed_limit = lock_label == ObjectClassification::UNKNOWN ?
      parameters_->object_parameters.at(lock_label).moving_speed_threshold : -1.0;
    if (receipts_) v = receipts_->check(applied, ns, clock_->now().nanoseconds(), nullptr, speed_limit);
    const auto it = clip_history_.find(id);
    if (it == clip_history_.end()) { deny("no_clip_history"); continue; }
    if (it->second.pending) { deny("changed_clip_pending"); continue; }
    if (!current_native_targets_.count(id)) { deny("not_a_current_filtered_target"); continue; }
    // R96. The applied envelope may be a union. Its stored centroid can
    // belong to an older scan even when all newer contours are contained.
    // Only refresh the measurement used for the lock. No boundary movement.
    if (v.reason && std::string(v.reason) == "applied_shape_changed" &&
        !first94 && !revisit && !replacement92 && receipts_ && !o.is_classification_unstable &&
        lock_label == ObjectClassification::UNKNOWN && o.object.shape.type == Shape::POLYGON &&
        !receipts_->recentlyMoving(o.object.object_id.uuid)) {
      const auto check_contained = [&]() -> const char * {
        namespace bg = boost::geometry;
        const auto & msg = *planner_data_->dynamic_object;
        if (msg.header.frame_id != "map") return "frame";
        const auto same = [&](const auto & x) { return x.object_id == o.object.object_id; };
        if (std::count_if(msg.objects.begin(), msg.objects.end(), same) != 1) return "identity";
        const auto & src = *std::find_if(msg.objects.begin(), msg.objects.end(), same);
        if (!validFootprint85(src) || src.shape.type != Shape::POLYGON) return "shape";
        const auto & k = src.kinematics;
        const auto dim = native_clip::reviewSize(src.shape);
        const auto & p = k.initial_pose_with_covariance.pose;
        const auto & speed = k.initial_twist_with_covariance.twist.linear;
        const native_clip::Reading measured{src.object_id.uuid, p.position.x, p.position.y,
          dim.x, dim.y, ObjectClassification::UNKNOWN, src.shape.type,
          tf2::getYaw(p.orientation), std::hypot(speed.x, speed.y), dim.z};
        const auto tick = clock_->now().nanoseconds();
        const auto live = receipts_->check(measured, ns, tick, nullptr, speed_limit);
        if (live.reason || live.latest < ns || tick < live.latest) return "quality";
        std::vector<native_clip::Reading> samples;
        int64_t revision = 0;
        if (!receipts_->sweepWindow(measured, ns, tick, samples, revision) ||
            revision != live.latest || samples.size() != 5) return "receipts";
        const auto & lim = parameters_->object_parameters.at(lock_label);
        const double hard = std::max(lim.lateral_hard_margin,
          lim.lateral_hard_margin_for_parked_vehicle) * std::max(1., o.distance_factor);
        const auto banks = avoidance::generateObstaclePolygonsForDrivableArea(
          ObjectDataArray{o}, parameters_, 2. * half_width);
        if (!(hard >= .5) || banks.size() != 1 || !bg::is_valid(banks.front().poly))
          return "bank";
        const auto & bank = banks.front();
        const auto & ring = bank.poly.outer();
        if (ring.size()!=5 || !bank.poly.inners().empty()) return "topology";
        const auto & side = path.points[autoware::motion_utils::findNearestIndex(
          path.points, pos)].point.pose;
        const auto measured_base = autoware_utils::to_polygon2d(o.object);
        bool exact = false;
        for (const auto & r : samples) {
          if (!r.observed || r.observed->object_id != src.object_id ||
              r.observed->classification.empty() || r.observed->shape.type != Shape::POLYGON ||
              utils::getHighestProbLabel(r.observed->classification) != lock_label ||
              !validFootprint85(*r.observed) || !(r.speed >= 0. && r.speed <= speed_limit))
            return "track";
          if (r.source_ns == ns && *r.observed == src) exact = true;
          const double lat = calc_lateral_deviation(
            side, r.observed->kinematics.initial_pose_with_covariance.pose.position);
          if (!(std::abs(lat) > native_clip::History::side_band_m) ||
              bank.is_left != (lat > 0.)) return "opposite";
          const auto raw = autoware_utils::to_polygon2d(*r.observed);
          if (!bg::is_valid(raw) || !(bg::distance(raw, measured_base) < 1.e-5))
            return "detached";
          // For the clockwise outer ring, all measured vertices must
          // lie in every inner half-plane, including the hard setback.
          for (const auto & q : raw.outer()) for (size_t j=1; j<ring.size(); ++j) {
            const auto & a = ring[j-1];
            const auto & b = ring[j];
            const double dx=b.x()-a.x(), dy=b.y()-a.y();
            const double inward=dy*(q.x()-a.x())-dx*(q.y()-a.y());
            if (!(inward > hard * std::hypot(dx,dy))) return "extent";
          }
        }
        if (!exact || receipts_->recentlyMoving(src.object_id.uuid)) return "revision";
        // The normal recheck at commitment still requires the same latest
        // receipt, position, speed condition and an already clipped boundary.
        v = live;
        applied = measured;
        return nullptr;
      };
      const auto err = check_contained();
      RCLCPP_INFO(getLogger(), "R96 anchor id=%s result=%s time=%.3f",
        id.c_str(), err ? err : "contained", clock_->now().seconds());
    }
    if (v.reason) { deny(v.reason); continue; }
    // The last received position must still be on the applied side. The
    // latest raw observation never creates, modifies or relaxes a polygon.
    const auto & pts = path.points;
    auto latest = pos;
    latest.x = v.x;
    latest.y = v.y;
    const auto & near = pts[autoware::motion_utils::findNearestIndex(pts, latest)].point.pose;
    const double lat = calc_lateral_deviation(near, latest);
    if (!std::isfinite(lat)) { deny("invalid_lateral"); continue; }
    auto clips = avoidance::generateObstaclePolygonsForDrivableArea(
      ObjectDataArray{o}, parameters_, 2. * half_width);
    if (clips.size() != 1 || clips.front().poly.outer().size() < 4) { deny("invalid_polygon"); continue; }
    auto candidate = clips.front();
    const bool observed_side94=candidate.is_left;
    if (std::abs(lat) > native_clip::History::side_band_m && (lat > 0) != candidate.is_left) {
      deny("changed_side"); continue;
    }
    const double edge_clearance = boost::geometry::distance(ref, candidate.poly);
    if (!(edge_clearance <= half_width)) {
      // Only a full, verified live cut may create a side hold. A hold is
      // never a reason to pass, change direction, relax a stop or hide a target.
      const auto & velocity = o.object.kinematics.initial_twist_with_covariance.twist.linear;
      const auto & edge = candidate.is_left ? path.left_bound : path.right_bound;
      const bool full = base94 && banks94 && base94->points.size() == path.points.size() &&
        autoware::motion_utils::isDrivingForward(base94->points).value_or(false);
      const bool static_class = lock_label == ObjectClassification::UNKNOWN ||
        lock_label == ObjectClassification::CAR || lock_label == ObjectClassification::TRUCK ||
        lock_label == ObjectClassification::BUS || lock_label == ObjectClassification::TRAILER;
      const bool eligible = static_class && !o.is_classification_unstable && !revisit &&
        !replacement92 && !receipts_->recentlyMoving(o.object.object_id.uuid) &&
        boost::geometry::is_valid(candidate.poly) && boost::geometry::is_valid(footprint);
      const bool applied_here = full && eligible &&
        std::any_of(banks94->obstacles.begin(), banks94->obstacles.end(),
          [&](const auto & bank) { return sameConstraint(bank, candidate); }) &&
        std::any_of(edge.begin(), edge.end(), [&](const auto & pt) {
          return boost::geometry::distance(
            autoware_utils::Point2d(pt.x, pt.y), candidate.poly) < 1.e-3;
        });
      if (side_hold::acquire(
          full, applied_here, eligible, v.count, std::hypot(velocity.x, velocity.y),
          edge_clearance, half_width, lat, candidate.is_left,
          native_clip::History::side_band_m, odAge94)) {
        const auto now_check = clock_->now().nanoseconds();
        const auto again = receipts_->check(applied, ns, now_check, nullptr, speed_limit);
        if (!again.reason && again.latest == v.latest && again.x == v.x && again.y == v.y &&
            !receipts_->recentlyMoving(o.object.object_id.uuid)) {
          utils::queueSideHold(planner_data_, clock_, id, candidate,
            ClipConstraint{o.getPose(), footprint, candidate.is_left});
          continue;
        }
      }
      deny("outside_corridor"); continue;
    }
    // The reference is not the optimized turning path. Retain an already
    // applied, stable constraint inside the native planning buffer as well.
    // Never turn a free-standing roadside detection into a new constraint.
    const auto label = utils::getHighestProbLabel(o.object.classification);
    const auto & limits = parameters_->object_parameters.at(label);
    const auto hard = o.is_parked ? limits.lateral_hard_margin_for_parked_vehicle
                                  : limits.lateral_hard_margin;
    const double required = half_width + hard * std::max(1.0, o.distance_factor);
    const double separation=boost::geometry::distance(ref, footprint);
    const bool early=separation>required || station>ahead;
    const double soft=std::clamp(limits.lateral_soft_margin,0.0,0.5);
    // Only a buffered polygon already crossing the reference vehicle
    // corridor may qualify. A far roadside return alone cannot relock.
    const bool relock92=replacement92 && oppositeSite92(o,candidate.is_left) &&
      label==ObjectClassification::UNKNOWN && std::isfinite(separation) &&
      std::abs(lat)>native_clip::History::side_band_m &&
      boost::geometry::distance(ref,candidate.poly)<=half_width;
    if (relock92) {
      const auto active=observed92_.find(id);
      if(active==observed92_.end() || active->second.last!=ns ||
          active->second.last-active->second.first<1200000000LL ||
          std::abs(o.object.shape.dimensions.z-active->second.height)>.30) {
        deny("site_not_settled");continue;
      }
    }
    if(vx<=0.05 && !relock92 && !first94) { deny("not_advancing"); continue; }
    if (!(separation<=required+soft) && !relock92) { deny("outside_planning_margin"); continue; }
    if (early && (std::abs(lat)<=native_clip::History::side_band_m ||
        !(std::hypot(o.object.kinematics.initial_twist_with_covariance.twist.linear.x, o.object.kinematics.initial_twist_with_covariance.twist.linear.y)<=0.28))) {
      deny("ambiguous_or_moving"); continue;
    }
    double fitted_margin94=0.;
    PathWithLaneId trial94;
    std::vector<ClipConstraint> bank94;
    if(first94) {
      const auto & velocity=o.object.kinematics.initial_twist_with_covariance.twist.linear;
      if(!receipts_ || label!=ObjectClassification::UNKNOWN ||
          receipts_->recentlyMoving(o.object.object_id.uuid) ||
          !(std::hypot(velocity.x,velocity.y)<=.28) || !(separation<=half_width)) {
        deny("r94_not_static_intrusion");continue;
      }
      // Private test overlay only. cfg20 and cfg30 are paired with MVP's
      // effective nominal margins; absent or inconsistent settings fail closed.
      const auto * setting94=std::getenv("C94");
      const double margin94=setting94 && std::string(setting94)=="20" ? .20 : .30;
      const auto choices=corridors94(*base94,ego,footprint,*planner_data_->dynamic_object,
        2.*half_width,margin94,vehicle.max_longitudinal_offset_m,vehicle.rear_overhang_m);
      const auto & L=choices.left;
      const auto & R=choices.right;
      RCLCPP_INFO(getLogger(),"R94 choices id=%s margin=%.2f L=%d offset=%.3f gap=%.3f k=%.3f R=%d offset=%.3f gap=%.3f k=%.3f time=%.3f",
        id.c_str(),margin94,int(L.feasible),L.offset,L.gap,L.curvature,int(R.feasible),R.offset,R.gap,R.curvature,clock_->now().seconds());
      const auto test=[&](bool passRight) {
        if(!(passRight?R:L).feasible)return false;
        const double aim=(passRight?R:L).target_gap;
        const auto fitted=fitBank94(o,parameters_,half_width*2.,aim,passRight);
        if(!fitted)return false;
        auto banks=banks94->obstacles;
        size_t matched=0;
        for(auto & item:banks)if(sameConstraint(item,clips.front())) {
          ++matched;
          item=*fitted;
        }
        if(matched!=1)return false;
        auto trial=*base94;
        if(!utils::tryClipDrivableBounds(trial,banks) || trial.points.size()!=base94->points.size())return false;
        const auto & edge=passRight?trial.left_bound:trial.right_bound;
        if(std::none_of(edge.begin(),edge.end(),[&](const auto & pt) {
          return boost::geometry::distance(autoware_utils::Point2d(pt.x,pt.y),fitted->poly)<1.e-3;}))return false;
        candidate=*fitted;fitted_margin94=aim;
        bank94=std::move(banks);
        trial94=std::move(trial);
        return true;
      };
      const auto cost=[](const auto & a){return std::abs(a.offset)+3.*a.curvature-.35*std::min(1.,a.gap);};
      const bool right=R.feasible && (!L.feasible || cost(R)<=cost(L));
      if(!test(right) && !test(!right)){deny("r94_no_complete_channel");continue;}
    }
    const auto & projected94=first94?trial94:path;
    const auto & bound=candidate.is_left?projected94.left_bound:projected94.right_bound;

    // Only constrain a later frame with geometry that was actually cut into
    // this valid corridor. Never adopt an ignored polygon from another branch.
    if (std::none_of(bound.begin(), bound.end(), [&](const auto & p) {
        return boost::geometry::distance(autoware_utils::Point2d(p.x, p.y), candidate.poly) < 1e-3;
      })) { deny("not_applied_to_boundary"); continue; }
    const auto remaining = rearClearanceRemaining(candidate, ego, vehicle.rear_overhang_m);
    if (!std::isfinite(remaining) || remaining <= 0.0) { deny("rear_clear"); continue; }
    // Recheck against the latest complete perception frame after geometric checks.
    const auto checked_stamp = v.latest;
    v = receipts_->check(applied, ns, clock_->now().nanoseconds(), nullptr, speed_limit);
    if (v.reason || checked_stamp != v.latest || latest.x != v.x || latest.y != v.y) {
      deny(v.reason ? v.reason : "updated_during_check"); continue;
    }
    if(first94) {
      banks94->obstacles=std::move(bank94);
      RCLCPP_INFO(getLogger(),"R94 first stationary lock id=%s pass=%s time=%.3f",
        id.c_str(),candidate.is_left?"right":"left",clock_->now().seconds());
    }
    denial_log_.erase(id);
    if (relock92) {
      RCLCPP_INFO(getLogger(),"R92 relock id=%s station=%.3f vx=%.3f sep=%.3f time=%.3f",
        id.c_str(),station,vx,separation,now*1e-9);
      recent92_.erase(std::remove_if(recent92_.begin(),recent92_.end(),[&](const auto & site){
        return site.left!=candidate.is_left && std::hypot(pos.x-site.x,pos.y-site.y)<=8.;
      }),recent92_.end());
    }
    if (revisit) RCLCPP_INFO(getLogger(),
      "R91 relock id=%s x=%.3f y=%.3f station=%.3f n=%zu time=%.3f",
      id.c_str(),pos.x,pos.y,station,v.count,clock_->now().seconds());
    passages_.push_back(Passage{id, candidate,
      ClipConstraint{o.getPose(),footprint,observed_side94},id,
      static_cast<uint8_t>(label),static_cast<uint8_t>(o.object.shape.type),ns});
    if(first94)passages_.back().bank_margin94=fitted_margin94;
    if(std::getenv("CCAR_TRACE_SWEEP")){
      RCLCPP_INFO(getLogger(),"R95 applied id=%s margin=%.3f factor=%.3f time=%.3f",id.c_str(),o.avoid_margin.value_or(0.),o.distance_factor,now*1.e-9);
      for(const auto & pt:candidate.poly.outer())RCLCPP_INFO(getLogger(),"R95 bank id=%s x=%.4f y=%.4f",id.c_str(),pt.x(),pt.y());
    }
    if (early) RCLCPP_INFO(getLogger(),
      "native passage early id=%s station=%.3f edge=%.3f lateral_clearance=%.3f time=%.3f",
      id.c_str(),station,near_station,separation-half_width,clock_->now().seconds());
    RCLCPP_INFO(
      getLogger(), "native passage retained id=%s left=%d rear_remaining=%.3f time=%.3f n=%zu plan_ns=%ld latest_ns=%ld receipt_ms=%.1f latest_ms=%.1f",
      id.c_str(), static_cast<int>(candidate.is_left), remaining, clock_->now().seconds(), v.count,
      static_cast<long>(ns), static_cast<long>(v.latest), (v.received - v.latest) * 1e-6,
      (clock_->now().nanoseconds() - v.latest) * 1e-6);
    if(first94)return; // other objects keep their original current constraints
  }
}

void StaticObstacleAvoidanceModule::bridge91(BehaviorModuleOutput & output)
{
  if (provisional91_.empty() || !planner_data_->dynamic_object || output.path.points.size()<2) return;
  const auto & observations=*planner_data_->dynamic_object;
  const auto now=clock_->now().nanoseconds();
  const auto age=now-rclcpp::Time(observations.header.stamp).nanoseconds();
  const auto & car=planner_data_->parameters.vehicle_info;
  if(age<0 || age>native_clip::ReceiptHistory::max_age_ns) return;
  for (const auto & entry:provisional91_) {
    if (now<entry.seen || now-entry.seen>1000000000LL) continue;
    const auto & prior=entry.sample;
    const auto key=to_hex_string(prior.object.object_id);
    if (!std::any_of(passages_.begin(),passages_.end(),[&](const Passage & p){return p.matches(key);})
        || std::any_of(passages_.begin(),passages_.end(),[&](const Passage & p){return coversSite91(p,prior);})) continue;
    const auto matches=[&](const auto & obj){return obj.object_id==prior.object.object_id;};
    if(std::count_if(observations.objects.begin(),observations.objects.end(),matches)!=1)continue;
    const auto & current=*std::find_if(observations.objects.begin(),observations.objects.end(),matches);
    if(current.classification.empty() || utils::getHighestProbLabel(current.classification)!=ObjectClassification::UNKNOWN ||
       !validFootprint85(current))continue;
    const auto shape=autoware_utils::to_polygon2d(current);
    if (shape.outer().size()<4 || !boost::geometry::is_valid(shape) ||
        !(boost::geometry::distance(entry.bank.poly,shape)<1.e-5))continue;
    const auto & pts=output.path.points;
    const auto & pos=current.kinematics.initial_pose_with_covariance.pose.position;
    const auto i=autoware::motion_utils::findNearestIndex(pts,pos);
    const auto d=calc_lateral_deviation(pts.at(i).point.pose,pos);
    if(!std::isfinite(d) || (std::abs(d)>native_clip::History::side_band_m && (d>0)!=entry.bank.is_left))continue;
    auto projected=prior;
    projected.envelope_poly=shape;
    avoidance::fillLongitudinalAndLengthByClosestEnvelopeFootprint(output.path,getEgoPosition(),projected);
    if (!(projected.longitudinal>car.max_longitudinal_offset_m))continue;
    // Add an exclusion only, never overwrite existing banks or accelerate.
    // Keep the nearer of the original and live stop points while waiting.
    auto old=prior;
    avoidance::fillLongitudinalAndLengthByClosestEnvelopeFootprint(output.path,getEgoPosition(),old);
    const auto limit=std::min(old.longitudinal,projected.longitudinal)-car.max_longitudinal_offset_m-8.0;
    if(!std::isfinite(limit))continue;
    output.drivable_area_info.obstacles.push_back(entry.bank);
    if(limit<=0.)for(auto & point:output.path.points)point.point.longitudinal_velocity_mps=0.F;
    else avoidance::insertDecelPoint(getEgoPosition(),limit,0.,output.path,stop_pose_);
    RCLCPP_INFO(getLogger(),"R91 bridge id=%s age=%.3f stop=%.3f time=%.3f",
       key.c_str(),(now-entry.seen)*1.e-9,limit,now*1.e-9);
  }
}

void StaticObstacleAvoidanceModule::checkNativeBounds(
  BehaviorModuleOutput & output, DrivableAreaInfo & current)
{
  if (output.path.points.empty()) return;
  const auto & di = output.drivable_area_info;
  const auto stop = [&](const char * reason) {
    for (auto & pt : output.path.points) pt.point.longitudinal_velocity_mps = 0.0F;
    RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 1500, "native clip hold: %s", reason);
  };
  // If motion is first confirmed after commitment, keep the old geometric
  // boundary and stop before a current, conflicting target. Never release a
  // stop from stale or absent geometry here. Other native limits still apply.
  if (receipts_ && !passages_.empty()) {
    const auto & car=planner_data_->parameters.vehicle_info;
    double limit=std::numeric_limits<double>::infinity();
    auto reserve=[&](const ObjectData & obj){
      const auto id=to_hex_string(obj.object.object_id);
      if(!receipts_->recentlyMoving(obj.object.object_id.uuid) ||
         !std::any_of(passages_.begin(),passages_.end(),[&](const auto & p){return p.matches(id);}))return;
      if(obj.envelope_poly.outer().size()<4 || output.path.points.size()<2){limit=0.;return;}
      auto projected=obj;
      avoidance::fillLongitudinalAndLengthByClosestEnvelopeFootprint(
        output.path,getEgoPosition(),projected);
      if(projected.longitudinal+projected.length < -car.rear_overhang_m)return;
      autoware_utils_geometry::LineString2d line;
      for(const auto & p:output.path.points)line.emplace_back(p.point.pose.position.x,p.point.pose.position.y);
      const double d=boost::geometry::distance(line,obj.envelope_poly);
      if(d>planner_data_->parameters.vehicle_width*.5+.30)return;
      const auto remaining=projected.longitudinal-car.max_longitudinal_offset_m-8.;
      limit=std::isfinite(remaining)?std::min(limit,remaining):0.;
    };
    for(const auto & obj:avoid_data_.target_objects)reserve(obj);
    for(const auto & obj:avoid_data_.other_objects)reserve(obj);
    if(limit<=0.)stop("r86 committed moving target");
    else if(std::isfinite(limit))avoidance::insertDecelPoint(getEgoPosition(),limit,0.,output.path,stop_pose_);
  }
  // An old pending envelope must still request a stop, but starting a
  // lateral manoeuvre from that unconfirmed shape can cause a path jump.
  std::set<std::string> deferred;
  const auto accepted = [&](const ObjectDataArray & objects) {
    ObjectDataArray out;
    for (const auto & o : objects)
      if (!deferred.count(to_hex_string(o.object.object_id))) out.push_back(o);
    return out;
  };
  if (waiting_for_clip_) {
    // Project both old and latest envelopes onto *this* path. A distant
    // update must not set the ego speed to zero or affect a passed obstacle.
    double nearest = std::numeric_limits<double>::infinity();
    std::string nearest_id;
    const auto & vehicle = planner_data_->parameters.vehicle_info;
    autoware_utils_geometry::LineString2d reference;
    for (const auto & p : output.path.points) {
      reference.emplace_back(p.point.pose.position.x, p.point.pose.position.y);
    }
    // Only scope the additional wait for a changed clip. The native collision
    // and stop modules see all objects, and neither envelope is removed here.
    // Require BOTH envelopes to clear the reference with the native hard
    // margin on the SAME side. A missing observation cannot qualify.
    // Avoidance emits a sparse path (4 m here). Use the exact native
    // resampler used for the final bank construction. Build at most once.
    std::optional<decltype(output.path)> swept_path;
    std::unordered_set<std::string> lateral_only;
    const auto separated = [&](const ObjectData & o) {
      if (reference.size() < 2 || !o.avoid_margin || !std::isfinite(*o.avoid_margin) ||
          *o.avoid_margin <= 0.0 || o.envelope_poly.outer().size() < 4) return false;
      const double d = boost::geometry::distance(reference, o.envelope_poly);
      const auto label = utils::getHighestProbLabel(o.object.classification);
      const auto & param = parameters_->object_parameters.at(label);
      const auto hard = o.is_parked ? param.lateral_hard_margin_for_parked_vehicle
                                    : param.lateral_hard_margin;
      const double limit = 0.5 * planner_data_->parameters.vehicle_width +
                           hard * std::max(1.0, o.distance_factor);
      RCLCPP_DEBUG(getLogger(), "pending clearance id=%s distance=%.3f hard=%.3f",
        to_hex_string(o.object.object_id).c_str(), d, limit);
      return std::isfinite(d) && std::isfinite(limit) && d > limit;
    };
    for (const auto & old : clip_objects_) {
      const auto id = to_hex_string(old.object.object_id);
      const auto h = clip_history_.find(id);
      if (h == clip_history_.end() || !h->second.pending) continue;
      const auto trace=[&](const char * reason) {
        if(std::getenv("CCAR_TRACE_SWEEP"))
          RCLCPP_INFO(getLogger(),"sweep trace id=%s reason=%s time=%.3f",
            id.c_str(), reason,clock_->now().seconds());
      };
      // R95: a changed outline may still be wholly outside the previously
      // committed detour. Only scope this frame's *extra* wait. The pending
      // bit, both banks, current targets, MVP and raw predictions are untouched.
      const auto edge95=[&]() -> const char * {
        namespace sw=native_clip::sweep87;
        namespace bg=boost::geometry;
        if(!receipts_ || !planner_data_->dynamic_object || !old.avoid_margin ||
           old.is_classification_unstable || old.object.classification.empty() ||
           utils::getHighestProbLabel(old.object.classification)!=ObjectClassification::UNKNOWN ||
           old.object.shape.type!=Shape::POLYGON || !validFootprint85(old.object)) return "type";
        const auto & objects=*planner_data_->dynamic_object;
        const auto stamp=rclcpp::Time(objects.header.stamp).nanoseconds();
        const auto now95=clock_->now().nanoseconds();
        if(objects.header.frame_id!="map" || stamp<=0 || stamp<h->second.latest_ns ||
           now95<stamp || now95-stamp>native_clip::ReceiptHistory::max_age_ns)return "source";
        const auto before=receipts_->prior87(now95);
        if(!before)return "trajectory";
        const auto raw=autoware_utils::to_polygon2d(old.object);
        if(!bg::is_valid(raw) || raw.outer().size()<4 || output.path.points.size()<2)return "geometry";
        const auto & pts=output.path.points;
        const auto & ref=pts[autoware::motion_utils::findNearestIndex(pts,old.getPosition())].point.pose;
        const double lat=calc_lateral_deviation(ref,old.getPosition());
        if(!(std::abs(lat)>native_clip::History::side_band_m))return "center";
        const auto & lim=parameters_->object_parameters.at(ObjectClassification::UNKNOWN);
        const double hard=std::max(lim.lateral_hard_margin,lim.lateral_hard_margin_for_parked_vehicle)*
          std::max(1.,old.distance_factor);
        if(!(hard>=.30) || !std::isfinite(hard+old.distance_factor))return "params";
        const auto bank=std::find_if(passages_.begin(),passages_.end(),[&](const auto & p){
          return p.offset92==0. && p.bank_margin94==0. && p.constraint.is_left==(lat>0) &&
            bg::is_valid(p.observed.poly) && bg::is_valid(p.constraint.poly) &&
            bg::distance(p.observed.poly,raw)<1.e-5;});
        if(bank==passages_.end())return "unbound";
        const auto cv=[](const auto & x){return sw::Pose{x.position.x,x.position.y,tf2::getYaw(x.orientation)};};
        sw::Sweep check;
        const sw::Body body{vehicle.max_longitudinal_offset_m,vehicle.rear_overhang_m,
          planner_data_->parameters.vehicle_width*.5};
        const auto ego=cv(getEgoPose());
        std::vector<sw::Pose> route;
        for(const auto & pt:before->points) {
          if(!std::isfinite(pt.longitudinal_velocity_mps)||pt.longitudinal_velocity_mps<-.001)return "reverse";
          route.push_back(cv(pt.pose));
        }
        if(!check.path(body,ego,route))return "sweep";
        const auto inspect=[&](const auto & obj)->const char *{
          if(obj.classification.empty() || utils::getHighestProbLabel(obj.classification)!=ObjectClassification::UNKNOWN ||
             obj.shape.type!=Shape::POLYGON || !validFootprint85(obj))return "invalid";
          const auto & k=obj.kinematics;
          const auto & pose=k.initial_pose_with_covariance.pose;
          const auto & v=k.initial_twist_with_covariance.twist.linear;
          if(!(lat*calc_lateral_deviation(ref,pose.position)>0))return "opposite";
          const auto speed=std::hypot(v.x,v.y);
          if(!(speed<=.28))return "moving";
          auto a=cv(pose);
          sw::Poly poly;
          double radius=0.;
          for(const auto & pt:obj.shape.footprint.points){
            const double u=std::cos(a.yaw),w=std::sin(a.yaw);
            poly.outer().emplace_back(a.x+u*pt.x-w*pt.y,a.y+w*pt.x+u*pt.y);
            radius=std::max(radius,std::hypot(double(pt.x),double(pt.y)));
          }
          bg::correct(poly);
          if(!bg::is_valid(poly))return "invalid_shape";
          const double delay=speed*(now95-stamp)*1.e-9;
          if(!check.test(poly,hard,delay))return "intrusion_now";
          // Take the swept polygon for each predicted segment, not a circle
          // around its starting position with radius equal to the full trip.
          for(const auto & way:k.predicted_paths){
            auto prev=a;
            for(const auto & p:way.path) {
              auto b=cv(p);
              if(!sw::valid(b)||sw::turn(prev,b)>.45||sw::gap(prev,b)>3.5)return "prediction";
              if(sw::turn(prev,b)>1.e-6 || sw::gap(prev,b)>1.e-6) {
                bg::model::multi_point<sw::P> cloud;
                for(const auto & pt:obj.shape.footprint.points)for(const auto & z:{prev,b}){
                  const double u=std::cos(z.yaw),w=std::sin(z.yaw);
                  cloud.emplace_back(z.x+u*pt.x-w*pt.y,z.y+w*pt.x+u*pt.y);
                }
                sw::Poly hull;
                bg::convex_hull(cloud,hull);
                if(!check.test(hull,hard,delay+radius*(1.-std::cos(.5*sw::turn(prev,b)))))return "intrusion_pred";
              }
              prev=b;
            }
          }
          if(!(bg::distance(raw,autoware_utils::to_polygon2d(obj))<1.e-5))return "detached";
          return nullptr;
        };
        // Old geometry is a retained line, never a moving forecast.
        sw::Poly saved;
        for(const auto & pt:raw.outer())saved.outer().emplace_back(pt.x(),pt.y());
        bg::correct(saved);
        if(!check.test(saved,hard,0.))return "old_inside";
        bool present=false;
        for(const auto & obj:objects.objects) {
          if(obj.object_id!=old.object.object_id)continue;
          if(present)return "duplicate";
          if(auto error=inspect(obj))return error;
          present=true;
        }
        if(!present)return "absent";
        for(const auto & o:avoid_data_.target_objects)if(o.object.object_id==old.object.object_id) {
          if(o.is_classification_unstable || o.direction!=old.direction)return "direction";
          if(auto error=inspect(o.object))return error;
        }
        const auto tick=clock_->now().nanoseconds();
        if(receipts_->prior87(tick)!=before || tick<stamp ||
           tick-stamp>native_clip::ReceiptHistory::max_age_ns)return "updated";
        return nullptr;
      };
      if(!separated(old)){
        const auto reason=edge95();
        if(!reason)lateral_only.insert(id);
        trace(reason ? reason : "retained95");
        continue;
      }

      // A roadside detection may alternate between target_objects and
      // other_objects. Consult the real detection rather than its filter
      // membership or a compensated observation. Never commit from this branch.
      const auto & msg = *planner_data_->dynamic_object;
      const auto ns = rclcpp::Time(msg.header.stamp).nanoseconds();
      const auto age = clock_->now().nanoseconds() - ns;
      if (ns <= 0 || ns < h->second.latest_ns || age < -100000000) continue;
      const auto now = std::find_if(msg.objects.begin(), msg.objects.end(), [&](const auto & o) {
        return o.object_id == old.object.object_id;
      });
      if (now == msg.objects.end() || now->classification.empty() ||
          now->shape.type != old.object.shape.type ||
          !validFootprint85(old.object) || !validFootprint85(*now)) continue;
      const auto label = utils::getHighestProbLabel(now->classification);
      if (label != utils::getHighestProbLabel(old.object.classification)) continue;
      auto observed = old;
      observed.object = *now;
      const auto pos = observed.getPosition();
      if (!std::isfinite(pos.x) || !std::isfinite(pos.y)) continue;
      const auto & points = output.path.points;
      const auto & pose = points[autoware::motion_utils::findNearestIndex(points, pos)].point.pose;
      const double a = calc_lateral_deviation(pose, pos);
      const double b = calc_lateral_deviation(
        points[autoware::motion_utils::findNearestIndex(points, old.getPosition())].point.pose,
        old.getPosition());
      if (!(a * b > 0.0)) continue;
      const auto & param = parameters_->object_parameters.at(label);
      observed.envelope_poly = avoidance::createEnvelopePolygon(
        observed, pose, param.envelope_buffer_margin * std::max(1.0, old.distance_factor));
      if (!separated(observed)) {trace("obs_close");continue;}
      // Only decide this on a LIVE frame with both envelopes separated.
      // If each measured footprint is a subregion of a distinct, already
      // excluded static bank, keep the measured constraints unchanged. A lost
      // UUID is never a positive observation or used to approve new geometry.
      const auto nested95=[&]() -> const char *{
        namespace bg=boost::geometry;
        if(!receipts_ || age<0 || age>native_clip::ReceiptHistory::max_age_ns ||
          msg.header.frame_id!="map" || label!=ObjectClassification::UNKNOWN ||
          now->shape.type!=Shape::POLYGON || old.is_classification_unstable ||
          old.direction==Direction::NONE || receipts_->recentlyMoving(now->object_id.uuid) ||
          std::count_if(msg.objects.begin(),msg.objects.end(),[&](const auto & q){
            return q.object_id==now->object_id;})!=1)return "identity";
        const auto & vel=now->kinematics.initial_twist_with_covariance.twist.linear;
        const auto dim=native_clip::reviewSize(now->shape);
        const native_clip::Reading seen{now->object_id.uuid,pos.x,pos.y,dim.x,dim.y,
          ObjectClassification::UNKNOWN, now->shape.type,tf2::getYaw(observed.getPose().orientation),
          std::hypot(vel.x,vel.y),dim.z};
        std::vector<native_clip::Reading> series;
        int64_t tick=clock_->now().nanoseconds(),revision=0,last=0;
        if(!receipts_->sweepWindow(seen,ns,tick,series,revision) || revision!=ns || series.size()<4)
          return "window";
        const auto extra=std::max(param.lateral_hard_margin,param.lateral_hard_margin_for_parked_vehicle)*
          std::max(1.,old.distance_factor);
        if(!(extra>=.5 && std::isfinite(extra)))return "clearance";
        const auto held=std::find_if(passages_.begin(),passages_.end(),[&](const auto & p){
          if(p.bank_margin94!=0. || p.offset92!=0. || p.matches(id) ||
             p.constraint.is_left!=(a>0) || !bg::is_valid(p.constraint.poly) ||
             !p.constraint.poly.inners().empty() || p.constraint.poly.outer().size()!=5 ||
             !([&](){const auto & ring=p.constraint.poly.outer();double dir=0.;for(size_t j=0;j<4;++j){const auto & l=ring[j], & m=ring[(j+1)%4], & r=ring[(j+2)%4];const double z=(m.x()-l.x())*(r.y()-m.y())-(m.y()-l.y())*(r.x()-m.x());if(!j)dir=z;if(!(z*dir>1.e-12))return false;}return true;})())return false;
          const auto & bank=p.constraint.poly;
          const auto & ring=bank.outer();
          const auto contains=[&](const auto & obj) {
            if(!validFootprint85(obj) || obj.shape.type!=Shape::POLYGON ||
               obj.object_id!=now->object_id || obj.classification.empty() ||
               utils::getHighestProbLabel(obj.classification)!=ObjectClassification::UNKNOWN)return false;
            const auto & twist=obj.kinematics.initial_twist_with_covariance.twist.linear;
            if(!(std::hypot(twist.x,twist.y)<=.28))return false;
            const auto raw=autoware_utils::to_polygon2d(obj);
            if(!bg::is_valid(raw))return false;
            for(const auto & q:raw.outer()){
              if(!bg::within(q,bank))return false;
              for(size_t k=1;k<ring.size();++k){
                const double x=ring[k].x()-ring[k-1].x(),y=ring[k].y()-ring[k-1].y();
                const double distance=std::abs(x*(q.y()-ring[k].y())-y*(q.x()-ring[k].x()))/
                  std::hypot(x,y);
                if(!(distance>extra+1.e-5))return false;
              }
            }
            return true;
          };
          if(!contains(old.object) || !contains(*now))return false;
          for(const auto & row:series)if(!row.observed || !contains(*row.observed))return false;
          for(const auto & item:avoid_data_.target_objects)if(item.object.object_id==now->object_id &&
            (item.is_classification_unstable || item.direction!=old.direction || !contains(item.object)))return false;
          return true;
        });
        if(held==passages_.end())return "not_covered";
        tick=clock_->now().nanoseconds();
        if(!receipts_->sweepWindow(seen,ns,tick,series,last)||last!=revision ||
           tick<ns||tick-ns>native_clip::ReceiptHistory::max_age_ns)return "overlap";
        return nullptr;
      };
      const auto residual=nested95();
      if(!residual){
        // Do not replace the clip, register an alias or clear an existing
        // native stop. This duplicate cannot require an extra bank change.
        h->second.pending=false;
        trace("unchanged_exclusion95");
        continue;
      }
      trace(residual);


      // Same one-frame exception as R73. Never use old or missing data to
      // release a pending clip, change the stored geometry, or clear any stop.
      if(age<=native_clip::ReceiptHistory::max_age_ns) lateral_only.insert(id);
      // A queued planner sample never confers freshness. It is an extra veto
      // and must be present in the live receipt window, with identical geometry.
      // The newest real source must remain fresh throughout the sweep.
      int64_t revision=0;
      // Persistent acknowledgement is stricter: require real consecutive
      // receipts AND a disjoint sweep of the measured body on this output.
      const auto confirm_exterior = [&]() -> const char * {
        if (!receipts_ || label!=ObjectClassification::UNKNOWN ||
            (now->shape.type!=Shape::BOUNDING_BOX && now->shape.type!=Shape::POLYGON) ||
            msg.header.frame_id!="map" ||
            old.direction==Direction::NONE || old.is_classification_unstable ||
            std::count_if(msg.objects.begin(),msg.objects.end(),[&](const auto & r) {
              return r.object_id==now->object_id;})!=1) return "identity";
        const auto dims=native_clip::reviewSize(now->shape);
        const auto & vel=now->kinematics.initial_twist_with_covariance.twist.linear;
        const native_clip::Reading applied{now->object_id.uuid,pos.x,pos.y,dims.x,dims.y,
          ObjectClassification::UNKNOWN,now->shape.type,tf2::getYaw(observed.getPose().orientation),
          std::hypot(vel.x,vel.y),dims.z};
        std::vector<native_clip::Reading> series;
        int64_t checked=0;
        if (!receipts_->sweepWindow(applied,ns,clock_->now().nanoseconds(),series,revision))
          return "await_window";
        const int side=a>0.?1:-1;
        if((old.direction==Direction::RIGHT)!=(side<0))return "side_change";
        const double yaw=tf2::getYaw(pose.orientation),c=std::cos(yaw),s=std::sin(yaw);
        native_clip::RoadWindow ext;
        // No averaging. Keep the extremal support of every received box,
        // even if the frame-to-frame dimensions would preclude replacement.
        ext.build(series,pose.position.x,pose.position.y,yaw,side);
        if(!ext.geometry_ready || ext.common1<=ext.common0 || ext.inner1<=ext.inner0)
          return "disconnected";
        const auto & v=planner_data_->parameters.vehicle_info;
        const double factor=std::max(1.,old.distance_factor);
        const double hard=std::max(param.lateral_hard_margin,
                                   param.lateral_hard_margin_for_parked_vehicle)*factor;
        const double buffer=param.envelope_buffer_margin*factor;
        if (!std::isfinite(hard+buffer+old.distance_factor) || hard<0.30 || buffer<0.)
          return "parameters";
        using Sweep=native_clip::Sweep80;
        Sweep sweep{v.max_longitudinal_offset_m,v.rear_overhang_m,
          planner_data_->parameters.vehicle_width*0.5,hard+native_clip::History::displacement_m,{}};
        const auto to_pose=[](const auto & p) {
          const auto & q=p.orientation;
          const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
          return Sweep::Pose{p.position.x,p.position.y,
            std::abs(norm-1.)<1.e-3?tf2::getYaw(q):std::numeric_limits<double>::quiet_NaN()};
        };
        for(double x:{ext.s0-buffer,ext.s1+buffer})for(double y:{ext.d0-buffer,ext.d1+buffer})
          sweep.hull.push_back({pose.position.x+x*c-side*y*s,pose.position.y+x*s+side*y*c});
        const auto add=[&](const ObjectData & item) {
          const auto & o=item.object;
          const auto & twist=o.kinematics.initial_twist_with_covariance.twist.linear;
          if (!validFootprint85(o)) return false;
          const auto size=native_clip::reviewSize(o.shape);
          if (!(std::hypot(twist.x,twist.y)<=0.28) ||
              !(std::min({size.x,size.y,size.z})>0.) ||
              !std::isfinite(size.x+size.y+size.z+to_pose(item.getPose()).yaw) ||
              !(side*calc_lateral_deviation(pose,item.getPosition())>native_clip::History::side_band_m) ||
              item.envelope_poly.outer().size()<4 ||
              !boost::geometry::is_valid(item.envelope_poly))return false;
          for(const auto & q:item.envelope_poly.outer())sweep.hull.push_back({q.x(),q.y()});
          const auto add_pose=[&](const auto & p) {
            const auto b=to_pose(p);
            const double u=std::cos(b.yaw),w=std::sin(b.yaw);
            // Include measured vertices at the current and predicted poses.
            // The full symmetric review box remains an additional veto.
            if (o.shape.type == Shape::POLYGON) {
              for (const auto & q : o.shape.footprint.points)
                sweep.hull.push_back({b.x+q.x*u-q.y*w,b.y+q.x*w+q.y*u});
            }
            for(double x:{-size.x*.5,size.x*.5})for(double y:{-size.y*.5,size.y*.5})
              sweep.hull.push_back({b.x+x*u-y*w,b.y+x*w+y*u});
          };
          add_pose(item.getPose());
          for(const auto & pred:o.kinematics.predicted_paths)for(const auto & p:pred.path) {
            if(!(calc_distance2d(p.position,item.getPosition())<=native_clip::History::displacement_m) ||
               !(std::abs(std::remainder(to_pose(p).yaw-to_pose(item.getPose()).yaw,2.*M_PI))<0.01))
              return false;
            if(calc_distance2d(p.position,item.getPosition())>1.e-6 ||
               std::abs(to_pose(p).yaw-to_pose(item.getPose()).yaw)>1.e-6) add_pose(p);
          }
          return true;
        };
        if(!add(old)||!add(observed))return "motion_or_shape";
        const auto raw=autoware_utils::to_polygon2d(old.object);
        if (!boost::geometry::is_valid(raw) ||
            !(boost::geometry::distance(raw,autoware_utils::to_polygon2d(*now))<1.e-5))return "detached";
        double previous=std::numeric_limits<double>::infinity();
        for(const auto & q:raw.outer())previous=std::min(previous,
          side*(c*(q.y()-pose.position.y)-s*(q.x()-pose.position.x)));
        const bool grew=!(previous-ext.d0<native_clip::History::displacement_m);
        if(grew) lateral_only.erase(id);
        if(grew) {
          // Inward movement of a *review box* does not prove intrusion.
          // Only classify whether this tick still needs an EXTRA planning wait.
          // Never promote the proposal, change the passage, or clear an existing stop.
          namespace sw=native_clip::sweep87;
          const auto prior=receipts_->prior87(clock_->now().nanoseconds());
          const int64_t prior_ns=prior?rclcpp::Time(prior->header.stamp).nanoseconds():0;
          sw::Sweep check;
          const auto decide=[&]()->const char *{
            if(!prior || prior_ns<=0)return "no_previous";
            if(age>native_clip::ReceiptHistory::max_age_ns || ns>clock_->now().nanoseconds()
               || receipts_->recentlyMoving(applied.id))return "motion_or_age";
            if(now->shape.type!=Shape::POLYGON || series.size()!=5 ||
               std::max(now->shape.dimensions.x,now->shape.dimensions.y)<1.6)return "not_large_polygon";
            const auto convert=[&](const auto & p){
              const auto q=to_pose(p);
              return sw::Pose{q.x,q.y,q.yaw};
            };
            if(!swept_path)
              swept_path=utils::resamplePathWithSpline(output.path,planner_data_->parameters.output_path_interval);
            const sw::Body body{v.max_longitudinal_offset_m,v.rear_overhang_m,
                                planner_data_->parameters.vehicle_width*.5};
            const auto ego=convert(getEgoPose());
            std::vector<sw::Pose> route;
            route.reserve(prior->points.size());
            for(const auto & pt:prior->points){
              if(!std::isfinite(pt.longitudinal_velocity_mps)||pt.longitudinal_velocity_mps<-.001)
                return "invalid_speed";
              route.emplace_back(convert(pt.pose));
            }
            if(!check.path(body,ego,route))return "previous_path";
            route.clear();
            for(const auto & pt:swept_path->points)route.emplace_back(convert(pt.point.pose));
            if(!check.path(body,ego,route))return "current_path";
            const auto inspect=[&](const auto & o)->const char*{
              if(o.object_id!=now->object_id || o.shape.type!=Shape::POLYGON ||
                 o.classification.empty() || utils::getHighestProbLabel(o.classification)!=label ||
                 !validFootprint85(o)) return "polygon";
              const auto & k=o.kinematics;
              const auto & p=k.initial_pose_with_covariance.pose;
              const auto q=convert(p);
              const auto & vel=k.initial_twist_with_covariance.twist.linear;
              if(!sw::valid(q) || !(std::hypot(vel.x,vel.y)<=.28) ||
                 !(side*calc_lateral_deviation(pose,p.position)>native_clip::History::side_band_m))
                return "motion_or_side";
              sw::Poly polygon;
              double radius=0.;
              const auto pc=std::cos(q.yaw),ps=std::sin(q.yaw);
              for(const auto & pt:o.shape.footprint.points){
                polygon.outer().emplace_back(q.x+pc*pt.x-ps*pt.y,q.y+ps*pt.x+pc*pt.y);
                radius=std::max(radius,std::hypot(double(pt.x),double(pt.y)));
              }
              boost::geometry::correct(polygon);
              // A disk bound around each original vertex covers all predicted
              // translations and rotations, including intermediate poses.
              double shift=0.,rotation=0.;
              for(const auto & pred:k.predicted_paths)for(const auto & pp:pred.path){
                const auto r=convert(pp);
                if(!sw::valid(r) || sw::gap(q,r)>native_clip::History::displacement_m ||
                   sw::turn(q,r)>=.01)return "prediction";
                shift=std::max(shift,sw::gap(q,r));rotation=std::max(rotation,sw::turn(q,r));
              }
              if(!check.test(polygon,hard,shift+radius*rotation))return "inside_sweep";
              return nullptr;
            };
            bool found=false;
            if(auto e=inspect(old.object))return e;
            for(const auto & sample:series){
              if(!sample.observed || sample.source_ns<=0)return "missing_shape";
              if(sample.source_ns==ns){
                if(*sample.observed!=*now)return "changed_source";
                found=true;
              }
              if(auto e=inspect(*sample.observed))return e;
            }
            if(!found)return "missing_source";
            for(const auto & obj:avoid_data_.target_objects)if(obj.object.object_id==now->object_id){
              if(obj.direction!=old.direction || obj.is_classification_unstable)return "transient_target";
              if(auto e=inspect(obj.object))return e;
            }
            const auto tick=clock_->now().nanoseconds();
            if(tick-ns>native_clip::ReceiptHistory::max_age_ns || tick<ns ||
               receipts_->prior87(tick)!=prior || receipts_->recentlyMoving(applied.id) ||
               !receipts_->sweepWindow(applied,ns,tick,series,checked) || checked!=revision)
              return "updated";
            return nullptr;
          };
          const auto verdict=decide();
          RCLCPP_INFO(getLogger(),"r87 sweep id=%s reason=%s source_ns=%ld prev_ns=%ld min_m=%.5f need_m=%.5f time=%.3f latest_ns=%ld",
             id.c_str(),verdict?verdict:"clear",long(ns),long(prior_ns),
             std::isfinite(check.minimum)?check.minimum:-1.,hard,clock_->now().seconds(),long(revision));
          if(!verdict){
            lateral_only.insert(id);
            return "polygon_exterior_one_tick";
          }
          // Do not turn a rejected polygon test into an acknowledgement.
          return verdict;
        }

        // Retaining an existing clip still requires a disjoint swept body,
        // including the extra 0.50 m reserve and ALL predictions below.
        for(const auto & obj:avoid_data_.target_objects)if(obj.object.object_id==now->object_id) {
          if(obj.direction!=old.direction || obj.is_classification_unstable ||
             obj.object.classification.empty() || utils::getHighestProbLabel(obj.object.classification)!=label ||
             obj.object.shape.type!=now->shape.type || !add(obj))return "transient_target";
        }
        if(!swept_path)
          swept_path=utils::resamplePathWithSpline(output.path,planner_data_->parameters.output_path_interval);
        const auto & dense=swept_path->points;
        if(dense.size()<2)return "empty_sweep";
        const auto ego=getEgoPose();
        const auto i=autoware::motion_utils::findNearestIndex(dense,ego.position);
        if(!sweep.clear(to_pose(ego),to_pose(dense[i].point.pose)))return "ego";
        for(size_t j=1;j<dense.size();++j) {
          const auto p=to_pose(dense[j-1].point.pose),q=to_pose(dense[j].point.pose);
          if(sweep.clear(p,q))continue;
          // Refine a conservative corner bound only on correctly sampled turns.
          // The union of the swept subsegments still covers every point.
          const auto arc=std::remainder(q.yaw-p.yaw,2.*M_PI);
          if(!(std::abs(arc)<=.45 && std::hypot(q.x-p.x,q.y-p.y)<=3.5))return "sampling";
          auto from=p;
          for(int step=1;step<=8;++step) {
            const double f=step/8.;
            Sweep::Pose to{p.x+f*(q.x-p.x),p.y+f*(q.y-p.y),p.yaw+f*arc};
            if(!sweep.clear(from,to))return "sweep";
            from=to;
          }
        }
        if(!receipts_->sweepWindow(applied,ns,clock_->now().nanoseconds(),series,checked) ||
           checked!=revision)return "updated";
        if(grew)RCLCPP_INFO(getLogger(),"r83 verified exterior id=%s ns=%ld",id.c_str(),long(ns));
        return nullptr;
      };
      const auto reason=confirm_exterior();
      if(reason)trace(reason);
      if(!reason) {
        h->second.pending=false; // no replacement; the old clip remains active.
        RCLCPP_INFO(getLogger(),"native sweep retained id=%s plan_ns=%ld latest_ns=%ld age_ms=%.1f time=%.3f",
          id.c_str(),static_cast<long>(ns),static_cast<long>(revision),
          (clock_->now().nanoseconds()-revision)*1.e-6,clock_->now().seconds());
      } else {
        RCLCPP_INFO_THROTTLE(getLogger(),*clock_,500,"native sweep pending id=%s reason=%s time=%.3f",
          id.c_str(),reason,clock_->now().seconds());
      }
    }
    const auto consider = [&](const ObjectData & obj) {
      const auto id = to_hex_string(obj.object.object_id);
      if (lateral_only.count(id)) return;
      const auto it = clip_history_.find(id);
      if (it == clip_history_.end() || !it->second.pending) return;
      if (obj.envelope_poly.outer().empty()) {
        nearest = 0.0;
        nearest_id = id;
        return;
      }
      auto projected = obj;
      avoidance::fillLongitudinalAndLengthByClosestEnvelopeFootprint(
        output.path, getEgoPosition(), projected);
      if (projected.longitudinal + projected.length < -vehicle.rear_overhang_m) return;
      constexpr double stop_margin_m = 8.0;
      const double limit = projected.longitudinal - vehicle.max_longitudinal_offset_m - stop_margin_m;
      if (limit < nearest) {
        nearest = limit;
        nearest_id = id;
        RCLCPP_INFO_THROTTLE(getLogger(), *clock_, 2000,
          "native clip pending id=%s stop_distance=%.2f", id.c_str(), nearest);
      }
    };
    for (const auto & o : clip_objects_) consider(o);
    for (const auto & o : avoid_data_.target_objects) consider(o);
    if(nearest<3. && std::getenv("CCAR_TRACE_SWEEP"))RCLCPP_INFO(getLogger(),"R95 wait id=%s at=%.2f time=%.3f",nearest_id.c_str(),nearest,clock_->now().seconds());
    if (nearest <= 0.0) {
      RCLCPP_WARN_THROTTLE(getLogger(), *clock_, 1000,
        "native clip stop id=%s reason=changed_clip_pending distance=%.2f time=%.3f",
        nearest_id.c_str(), nearest, clock_->now().seconds());
      stop("await stable source observations");
      // Only on the full zero-speed branch. Keep previously applied clips,
      // commitments, upstream constraints and current unaltered perception.
      // The confirmation and stop logic above still sees BOTH envelopes.
      const auto now = clock_->now().nanoseconds();
      for (const auto & o : clip_objects_) {
        const auto id = to_hex_string(o.object.object_id);
        const auto h = clip_history_.find(id);
        if (h == clip_history_.end() || !h->second.pending || lateral_only.count(id) ||
            (h->second.applied_ns > 0 && now - h->second.applied_ns <= 350000000LL) ||
            std::any_of(passages_.begin(), passages_.end(),
              [&](const Passage & p){ return p.matches(id); }) ||
            o.object.classification.empty() ||
            utils::getHighestProbLabel(o.object.classification)!=ObjectClassification::UNKNOWN ||
            separated(o)) continue;
        deferred.insert(id);
        RCLCPP_INFO_THROTTLE(getLogger(), *clock_, 450,
          "r89 stationary hold before first clip id=%s time=%.3f",id.c_str(),clock_->now().seconds());
      }
      if (!deferred.empty()) {
        current.obstacles = avoidance::generateObstaclePolygonsForDrivableArea(
          accepted(clip_objects_),parameters_,planner_data_->parameters.vehicle_width);
        includePassages(current,true);
        output.drivable_area_info = utils::combineDrivableAreaInfo(
          current, getPreviousModuleOutput().drivable_area_info);
      }
    } else if (nearest < autoware::motion_utils::calcSignedArcLength(
                 output.path.points, getEgoPosition(), output.path.points.size() - 1)) {
      avoidance::insertDecelPoint(getEgoPosition(), nearest, 0.0, output.path, stop_pose_);
    }
  }
  if (di.obstacles.empty() || std::abs(di.drivable_margin) > 0.001 || di.is_already_expanded) return;

  // Build the same clean expanded lane as PlannerManager. data.left_bound
  // and right_bound already contain provisional shoulder exclusions.
  auto path = utils::resamplePathWithSpline(output.path, planner_data_->parameters.output_path_interval);
  if (path.points.size() < 2) {
    stop("invalid reference");
    return;
  }
  const auto lanes = utils::cutOverlappedLanes(path, di.drivable_lanes);
  const auto & dp = planner_data_->drivable_area_expansion_parameters;
  const auto expanded = utils::expandLanelets(
    lanes, dp.drivable_area_left_bound_offset, dp.drivable_area_right_bound_offset,
    dp.drivable_area_types_to_skip);
  const bool forward = autoware::motion_utils::isDrivingForward(path.points).value_or(true);
  utils::generateDrivableArea(
    path, expanded, di.enable_expanding_hatched_road_markings, di.enable_expanding_intersection_areas,
    di.enable_expanding_freespace_areas, planner_data_, forward);
  const auto full_size = path.points.size();
  const auto uncut = path;
  // Preview clipped off the far, blocked tail. Propagate its terminal stop
  // without removing a nearer stop. The final common stage must reconstruct
  // and verify its own current-frame banks, even if its sampling differs.
  const auto terminal_prefix = [&]() {
    if (path.points.size() == full_size) return false;
    const auto k = autoware::motion_utils::findNearestIndex(path.points,getEgoPosition());
    size_t j = k;
    while (j<path.points.size() && path.points[j].point.longitudinal_velocity_mps>0.F) ++j;
    if (j==k || j==path.points.size()) {
      stop("terminal prefix has no forward interval");
      return true;
    }
    const double d = autoware::motion_utils::calcSignedArcLength(
      path.points,getEgoPosition(),j);
    if (!(d>0. && d<autoware::motion_utils::calcSignedArcLength(
      output.path.points,getEgoPosition(),output.path.points.size()-1))) {
      stop("terminal prefix stop projection failed");
    } else {
      auto & pts=output.path.points;
      const auto first_zero=[&]() {
        size_t at=autoware::motion_utils::findNearestIndex(pts,getEgoPosition());
        while (at<pts.size() && pts[at].point.longitudinal_velocity_mps>0.F) ++at;
        return at;
      };
      const auto old=first_zero();
      const double prior=old<pts.size() ?
        autoware::motion_utils::calcSignedArcLength(pts,getEgoPosition(),old) : d;
      const double requested=std::min(d,prior);
      if (!(std::isfinite(prior) && requested>0.)) {
        stop("earlier stop at ego");
        return true;
      }
      // insertDecelPoint may silently return without changing the path.
      // Never infer success from a stop pose left over from a previous call.
      decltype(stop_pose_) inserted{};
      avoidance::insertDecelPoint(getEgoPosition(),requested,0.0,output.path,inserted);
      const auto actual=first_zero();
      const auto first=actual<pts.size() ?
        autoware::motion_utils::calcSignedArcLength(pts,getEgoPosition(),actual) : -1.;
      if (!inserted || !(first>=0. && first<=requested+1.e-4) ||
          !std::all_of(pts.begin()+actual,pts.end(),[](const auto & v){
            return v.point.longitudinal_velocity_mps==0.F;
          })) {
        stop("terminal stop not confirmed");
        return true;
      }
      stop_pose_=inserted;
      // This holds individual, actually applied near constraints only. The
      // common stop-only cache must not retain a truncated through-passage.
      auto approach=path;
      approach.points.resize(j+1);
      retainAppliedClips(approach,nullptr,nullptr);
    }
    return true;
  };
  // Publish no ROS messages. Bind fresh, same-route, static measurements to
  // their planning envelopes only during this planner invocation.
  auto & proof=r97::frame();
  proof={};
  if(receipts_ && planner_data_->self_odometry && planner_data_->dynamic_object &&
     planner_data_->route_handler && !passages_.empty()){
    const auto & od=planner_data_->self_odometry;
    const auto & set=planner_data_->dynamic_object;
    const auto t=clock_->now().nanoseconds();
    const auto ns97=rclcpp::Time(od->header.stamp).nanoseconds();
    const auto obs=rclcpp::Time(set->header.stamp).nanoseconds();
    const auto last=receipts_->prior87(t);
    if(last && ns97>0 && t>=ns97 && t-ns97<=200000000 && obs>0 && t>=obs &&
       t-obs<=native_clip::ReceiptHistory::max_age_ns && set->header.frame_id=="map" &&
       !set->objects.empty() && od->twist.twist.linear.x>=-.05){
      for(const auto & a:passages_){
        if(a.shape!=Shape::POLYGON || a.label!=ObjectClassification::UNKNOWN || a.offset92>0. ||
           !boost::geometry::is_valid(a.observed.poly)|| !boost::geometry::is_valid(a.constraint.poly) ||
           !boost::geometry::covered_by(a.observed.poly,a.constraint.poly))continue;
        const auto & param=parameters_->object_parameters.at(a.label);
        const double hard=std::max({.5,double(param.lateral_hard_margin),double(param.lateral_hard_margin_for_parked_vehicle)});
        const auto & car97=planner_data_->parameters.vehicle_info;
        auto current97=trailingConstraint(a.constraint,getEgoPose(),car97.rear_overhang_m,planner_data_->parameters.vehicle_width);
        proof.fixed.push_back({current97,a.observed,hard});
      }
      if(!proof.fixed.empty()){
        proof.prior=last;
        proof.ns=ns97; proof.now=t;
        proof.state=od.get(); proof.objects=set.get(); proof.handler=planner_data_->route_handler.get();
        for(const auto & o:set->objects){
          auto poly=autoware_utils::to_polygon2d(o);
          if(!validFootprint85(o)|| !boost::geometry::is_valid(poly) || !(boost::geometry::area(poly)>0.)){
            proof={};break;
          }
          proof.live.push_back(std::move(poly));
        }
      }
    }
  }


  const bool initial=utils::tryClipDrivableBounds(path, di.obstacles);
  if (initial && path.points.size()==full_size) {
    retainAppliedClips(path,&uncut,&output.drivable_area_info);
    return;
  }
  // R100: Separate occupancy lifetime from pass direction. Old protected
  // areas never become free simply because a track was reassigned. A new
  // corridor must include all live cuts plus the original buffered footprint.
  const auto retry100=[&]() -> bool {
    namespace bg=boost::geometry;
    if (!receipts_ || passages_.empty() || !forward || !planner_data_->self_odometry ||
        !planner_data_->dynamic_object || !planner_data_->route_handler || !deferred.empty())
      return false;
    const auto now=clock_->now().nanoseconds();
    const auto od=receipts_->odom100(now);
    const auto latest=receipts_->scene100(now);
    const auto & planned=*planner_data_->self_odometry;
    const auto & car=planner_data_->parameters.vehicle_info;
    const auto ref_ns=rclcpp::Time(planner_data_->dynamic_object->header.stamp).nanoseconds();
    if (!latest || !od || latest->header.frame_id!="map" || planned.header.frame_id!="map" ||
        ref_ns<=0 || now<ref_ns || now-ref_ns>native_clip::ReceiptHistory::max_age_ns){
      RCLCPP_INFO_THROTTLE(getLogger(),*clock_,500,
        "R100 unavailable odom=%d scene=%d source_age=%.3f",int(bool(od)),int(bool(latest)),(now-ref_ns)*1.e-9);
      return false;
    }
    const auto & scene=*latest;
    const auto ns=rclcpp::Time(scene.header.stamp).nanoseconds();
    const auto & pose=od->pose.pose;
    const double yaw=tf2::getYaw(pose.orientation), c=std::cos(yaw),s=std::sin(yaw);
    const auto steady=[&](const auto & a,const auto & b){
      const auto & point=a.pose.pose.position;
      const auto & q=b.pose.pose.position;
      const double dh=tf2::getYaw(a.pose.pose.orientation)-tf2::getYaw(b.pose.pose.orientation);
      return a.header.frame_id=="map" && b.header.frame_id=="map" &&
        std::hypot(point.x-q.x,point.y-q.y)<=.10 &&
        std::abs(std::atan2(std::sin(dh),std::cos(dh)))<=.04 &&
        std::hypot(a.twist.twist.linear.x,a.twist.twist.linear.y)<=.05 &&
        std::abs(a.twist.twist.angular.z)<=.05;
    };
    if (ns<ref_ns || !steady(*od,planned) || !steady(planned,*od))return false;
    const double width=planner_data_->parameters.vehicle_width;
    const auto & lim=parameters_->object_parameters.at(ObjectClassification::UNKNOWN);
    const auto along=[&](double x,double y){
      return (x-pose.position.x)*c+(y-pose.position.y)*s-car.max_longitudinal_offset_m;
    };
    const auto trace=[&](const auto & a,const char * why){
      if(std::getenv("CCAR_TRACE_SWEEP"))RCLCPP_INFO_THROTTLE(getLogger(),*clock_,450,
        "R100 recheck site=%s reason=%s own=%zu clips=%zu source=%ld time=%.3f",
        a.id.c_str(),why,current.obstacles.size(),clip_objects_.size(),long(ns),now*1.e-9);
    };
    for (auto & held:passages_) {
      if (held.shape!=Shape::POLYGON || held.label!=ObjectClassification::UNKNOWN ||
          held.offset92!=0. || !bg::is_valid(held.observed.poly) ||
          !bg::is_valid(held.constraint.poly) || !bg::covered_by(held.observed.poly,held.constraint.poly))continue;
      const auto & anchor=held.observed.pose.position;
      if (!(along(anchor.x,anchor.y)>2. && along(anchor.x,anchor.y)<14.))continue;
      if(!std::all_of(held.constraint.poly.outer().begin(),held.constraint.poly.outer().end(),
           [&](const auto & a){return along(a.x(),a.y())>1.;}))continue;
      bool original=false;
      for(const auto & obj:scene.objects) {
        if(!held.matches(to_hex_string(obj.object_id)))continue;
        if(!validFootprint85(obj) || !(bg::distance(autoware_utils::to_polygon2d(obj),held.observed.poly)>.25))original=true;
      }
      if(original){if(!held.site99.committed)held.site99.reset();trace(held,"owner_near");continue;}
      // Use the physical footprint, never a track label as evidence of free
      // space. Independent receipts must identify one current stationary
      // obstruction near the old footprint and inside the opposite cut.
      for (const auto & obs:scene.objects){
        const auto & k=obs.kinematics;
        const auto & p=k.initial_pose_with_covariance.pose;
        const auto & x=p.position;
        if(!(std::hypot(x.x-anchor.x,x.y-anchor.y)<width+1.) ||
           obs.shape.type!=Shape::POLYGON || obs.classification.empty() ||
           utils::getHighestProbLabel(obs.classification)!=ObjectClassification::UNKNOWN ||
           !validFootprint85(obs))continue;
        const auto poly=autoware_utils::to_polygon2d(obs);
        if(!(bg::distance(poly,held.observed.poly)<=width &&
             std::all_of(poly.outer().begin(),poly.outer().end(),[&](const auto & a){
               return along(a.x(),a.y())>2.;
             }))) continue;
        const auto dim=native_clip::reviewSize(obs.shape);
        const auto & v=k.initial_twist_with_covariance.twist.linear;
        const auto id=to_hex_string(obs.object_id);
        const double speed=std::min(.28,double(lim.moving_speed_threshold));
        const native_clip::Reading measured{obs.object_id.uuid,x.x,x.y,dim.x,dim.y,
          ObjectClassification::UNKNOWN,obs.shape.type,tf2::getYaw(p.orientation),std::hypot(v.x,v.y),dim.z};
        const auto stable=receipts_->check(measured,ns,now,nullptr,speed);
        if(stable.reason){trace(held,stable.reason);continue;}
        std::vector<native_clip::Reading> history;int64_t revision=0;
        if(!receipts_->snapshot(measured,ns,now,history,revision) || revision!=stable.latest ||
           history.size()<5 || revision>now){trace(held,"observation_window");continue;}
        // Never redirect an upstream cut or assume a deferred target has been applied.
        auto proposal=current;
        auto & banks=proposal.obstacles;
        const auto previous=std::find_if(banks.begin(),banks.end(),[&](const auto & a){
          return sameConstraint(a,held.constraint);
        });
        if(previous==banks.end()){trace(held,"missing_owner");continue;}
        const bool side=!held.constraint.is_left;
        const auto opposite=std::find_if(banks.begin(),banks.end(),[&](const auto & b){
          return b.is_left==side && bg::is_valid(b.poly) && bg::covered_by(poly,b.poly) &&
                 bg::distance(b.poly,held.constraint.poly)<width;
        });
        if(opposite==banks.end()){trace(held,"no_opposing_constraint");continue;}
        // Never infer an empty site from a missed detection. Here even the
        // older bank remains in the cut. Require independent stationary
        // observations of the new footprint within the opposing constraint.
        if(!std::all_of(history.begin(),history.end(),[&](const auto & h){
          return h.observed && h.source_ns>0 && h.speed>=0. && h.speed<=speed &&
            h.id==measured.id && h.shape==Shape::POLYGON && h.label==measured.label &&
            validFootprint85(*h.observed) && bg::covered_by(
              autoware_utils::to_polygon2d(*h.observed),opposite->poly);
        })){trace(held,"unstable_coverage");continue;}
        // A UUID change at the same physical site is not a second move.
        // Use consecutive input stamps even when the slow planner skipped callbacks.
        if (held.site99.committed) {
          // Require every observation in the stable window to be clear of
          // the committed site before re-arming. Never use UUID churn alone.
          if (!(ns-held.site99.last>800000000LL && std::all_of(history.begin(),history.end(),
              [&](const auto & h) {return std::hypot(held.site99.x-h.x,held.site99.y-h.y)>.50;}))){trace(held,"same_site");continue;}
        }
        auto pending=held.site99;
        if(pending.committed)pending={};
        bool ready=false;
        for (const auto & h:history)
          if (h.source_ns>=pending.last)ready=pending.ready(id,h.source_ns,h.x,h.y);
        if(!ready){
          // Persist the new evidence across short receipt windows. This
          // does not change the direction or retire any occupancy.
          held.site99=pending;
          trace(held,"new_site_confirming");continue;
        }
        if(revision!=ns){trace(held,"await_current_scene");continue;}
        // The original side failed a full cut with these exact banks.
        // Test the alternate side against the complete scene and body sweep.
        const auto sides=corridors94(uncut,pose,poly,scene,width,.30,
          car.max_longitudinal_offset_m,car.rear_overhang_m);
        const auto & chosen=side?sides.right:sides.left;
        if(!chosen.feasible){
          trace(held,"blocked_alternative");
          RCLCPP_INFO_THROTTLE(getLogger(),*clock_,600,
            "R100 choices left=%d gap=%.3f right=%d gap=%.3f time=%.3f",
            int(sides.left.feasible),sides.left.gap,int(sides.right.feasible),sides.right.gap,now*1.e-9);
          continue;
        }
        previous->is_left=side;
        auto updated=utils::combineDrivableAreaInfo(proposal,getPreviousModuleOutput().drivable_area_info);
        auto test=uncut;
        if (!utils::tryClipDrivableBounds(test,updated.obstacles) || test.points.size()!=full_size){
          trace(held,"alternative_cut_failed");return false;
        }
        const auto & edge=side?test.left_bound:test.right_bound;
        if(!std::any_of(edge.begin(),edge.end(),[&](const auto & q){
          const autoware_utils::Point2d a(q.x,q.y);
          return bg::distance(a,previous->poly)<1.e-3 || bg::distance(a,opposite->poly)<1.e-3;
        })){trace(held,"not_applied");return false;}
        const auto t=clock_->now().nanoseconds();
        const auto verify=receipts_->check(measured,ns,t,nullptr,speed);
        const auto endpose=receipts_->odom100(t);
        if(!endpose || !steady(*endpose,*od) || !steady(*endpose,planned) ||
           t<ns || t-ns>native_clip::ReceiptHistory::max_age_ns ||
           verify.reason || verify.latest!=revision || receipts_->scene100(t)!=latest){
           trace(held,"new_frame");return false;
        }
        // Commit once per distinct stable site. Physical anchor and retirement rules
        // remain unchanged. No positive speed is written in this branch.
        held.constraint.is_left=side;held.site99=pending;held.site99.committed=true;
        output.drivable_area_info=std::move(updated);
        current=std::move(proposal);
        stop("R100 stationary side transition");
        RCLCPP_INFO(getLogger(),
          "R100 rebind site=%s occupant=%s pass=%s min_gap=%.3f n=%zu source=%ld time=%.3f",
          held.id.c_str(),id.c_str(),side?"right":"left",chosen.gap,history.size(),long(ns),t*1.e-9);
        return true;
      }
      trace(held,"no_stable_replacement");
    }
    return false;
  };
  if(!initial && retry100())return;
  // Preserve the normal complete-boundary retry. A truncated old bank
  // must not pre-empt a valid full cut on confirmed current observations.
  PathWithLaneId prefix;
  if (initial) {
    prefix=path;
    path=uncut;
  }

  // Retry once against the restored, uncut lane. Preserve constraints from
  // other modules and every unconfirmed / temporarily lost obstacle.
  current.obstacles = avoidance::generateObstaclePolygonsForDrivableArea(
    accepted(confirmed_clips_), parameters_, planner_data_->parameters.vehicle_width);
  includePassages(current,true);
  auto next = utils::combineDrivableAreaInfo(current, getPreviousModuleOutput().drivable_area_info);
  // R97. The first call has already validated this exact path and these
  // ordered obstacles. Do not duplicate its failed or truncated cut when
  // none of the inputs changed. No cross-frame memoization, no additional
  // route to success. PlannerManager still runs the full final check.
  const bool identical97=next.obstacles.size()==di.obstacles.size() &&
    std::equal(di.obstacles.begin(),di.obstacles.end(),next.obstacles.begin(),
      [](const auto & a,const auto & b){
        return a.pose==b.pose && a.poly.inners().empty() && b.poly.inners().empty() &&
               sameConstraint(a,b);
      });
  if(identical97)RCLCPP_INFO_THROTTLE(getLogger(),*clock_,500,
    "R97 identical retry omitted initial_prefix=%d constraints=%zu",int(initial),di.obstacles.size());
  if (next.obstacles.size() < di.obstacles.size() || identical97 ||
      !utils::tryClipDrivableBounds(path, next.obstacles)) {
    if (initial) {
      path=std::move(prefix);
      terminal_prefix();
      return;
    }
    stop("crossing persists after rebuild");
    return;
  }
  if (initial && path.points.size()!=full_size) {
    // Neither set provides a through path. Keep the applied constraints.
    path=std::move(prefix);
    terminal_prefix();
    return;
  }
  if (terminal_prefix()) {
    output.drivable_area_info = std::move(next);
    return;
  }
  if (deferred.empty()) clip_objects_ = confirmed_clips_;
  retainAppliedClips(path,&uncut,&next);
  output.drivable_area_info = std::move(next);
  RCLCPP_INFO_THROTTLE(getLogger(), *clock_, 2000, "native clip rebuilt on clean lane");
}
}  // namespace autoware::behavior_path_planner
