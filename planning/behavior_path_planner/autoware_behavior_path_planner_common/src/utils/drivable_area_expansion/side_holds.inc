// Supplement a completed native corridor, never the avoidance state machine.
// The proposal is thread local for one planner call. Each retained site is
// keyed to the route handler, map instance, route UUID and route timestamp.
namespace
{
using Bank = DrivableAreaInfo::Obstacle;
struct LateralSite
{
  std::weak_ptr<RouteHandler> handler;
  std::weak_ptr<lanelet::LaneletMap> map;
  std::weak_ptr<rclcpp::Clock> clock;
  std::array<uint8_t, 16> route;
  builtin_interfaces::msg::Time route_stamp;
  std::string id;
  Bank bank, observed;
  int64_t odom_ns{}, grid_ns{}, objects_ns{}, clear_since{}, retreat_ns{};
  unsigned clear_count{};
  double offset{}, heading{};
};
thread_local std::vector<LateralSite> side_proposals;
namespace bg_side = boost::geometry;

bool sameSiteRoute(const LateralSite & h, const std::shared_ptr<const PlannerData> & data)
{
  const auto & handler = data->route_handler;
  return h.handler.lock() == handler && h.map.lock() == handler->getLaneletMapPtr() &&
         h.route == handler->getRouteUuid().uuid &&
         h.route_stamp == handler->getRouteHeader().stamp;
}

// Missing data never prove vacancy. Check every grid cell touching the
// buffered physical footprint and every live object, including untracked IDs.
void sideVacancy(LateralSite & h, const PlannerData & data, int64_t now, bool live)
{
  const auto pause = [&]() {h.clear_count = 0; h.clear_since = h.retreat_ns = 0;};
  const auto occupied = [&]() {pause(); h.offset = 0.;};
  if (live) return occupied();
  const auto & objects = data.dynamic_object;
  const auto & grid = data.occupancy_grid;
  const auto & od = *data.self_odometry;
  if (!objects || !grid || objects->header.frame_id != "map" ||
      grid->header.frame_id != "map" || od.header.frame_id != "map") return pause();
  const auto t = rclcpp::Time(objects->header.stamp).nanoseconds();
  const auto g = rclcpp::Time(grid->header.stamp).nanoseconds();
  if (std::min(t,g) <= 0 || std::max(t,g) > now || now-std::min(t,g) > 500000000LL ||
      std::abs(t-g)>250000000LL || t < h.objects_ns || g < h.grid_ns) return pause();
  const auto & pose = od.pose.pose;
  const auto yaw = tf2::getYaw(pose.orientation);
  const auto & v = od.twist.twist;
  const auto & raw = h.observed.poly;
  const auto & info = grid->info;
  const auto & origin = info.origin.position;
  const auto & q = info.origin.orientation;
  const double cell = info.resolution;
  if (!(cell > .01 && cell <= .51) || !info.width || !info.height ||
      grid->data.size() != size_t(info.width)*info.height ||
      !std::isfinite(origin.x+origin.y+yaw) ||
      !(std::abs(q.x)+std::abs(q.y)+std::abs(q.z)<1.e-6 && std::abs(std::abs(q.w)-1.)<1.e-6))
    return pause();
  double x0=1.e20, x1=-1.e20, y0=1.e20, y1=-1.e20;
  for (const auto & pt : raw.outer()) {
    x0=std::min(x0,pt.x()); x1=std::max(x1,pt.x());
    y0=std::min(y0,pt.y()); y1=std::max(y1,pt.y());
  }
  constexpr double margin = .50;
  const auto pad = margin + .707107*cell;
  if (!(x0-pad>=origin.x && y0-pad>=origin.y && x1+pad<origin.x+cell*info.width &&
        y1+pad<origin.y+cell*info.height)) return pause();
  for (const auto & obj : objects->objects) {
    const auto shape = autoware_utils::to_polygon2d(obj);
    if (shape.outer().size()<4 || !bg_side::is_valid(shape) ||
        !(bg_side::distance(raw,shape)>margin)) return occupied();
  }
  const size_t a=(x0-pad-origin.x)/cell,b=(y0-pad-origin.y)/cell;
  const size_t c=(x1+pad-origin.x)/cell,d=(y1+pad-origin.y)/cell;
  if (a>c || b>d || c>=info.width || d>=info.height || (c-a+1)*(d-b+1)>1024) return pause();
  unsigned seen=0;
  for (size_t y=b;y<=d;++y) for (size_t x=a;x<=c;++x) {
    const autoware_utils::Point2d pt(origin.x+(x+.5)*cell,origin.y+(y+.5)*cell);
    if (bg_side::distance(pt,raw)>pad) continue;
    const auto value = grid->data[y*info.width+x];
    if (value<0) return pause();
    if (value>20) return occupied();
    ++seen;
  }
  // Do not relax a bank alongside the vehicle or while advancing.
  if (!seen || !(std::hypot(v.linear.x,v.linear.y)<=.05 && std::abs(v.angular.z)<=.05))
    return pause();
  for (const auto & pt : raw.outer()) {
    const double front = (pt.x()-pose.position.x)*std::cos(yaw) +
      (pt.y()-pose.position.y)*std::sin(yaw) - data.parameters.vehicle_info.max_longitudinal_offset_m;
    if (!(front >= 2.+margin)) return pause();
  }
  if (g==h.grid_ns || t==h.objects_ns) return;
  if (g-h.grid_ns>450000000LL || t-h.objects_ns>450000000LL) pause();
  h.grid_ns=g; h.objects_ns=t;
  if (!h.clear_count) h.clear_since=std::max(t,g);
  ++h.clear_count;
  if (h.clear_count<5 || std::min(t,g)-h.clear_since<800000000LL) return;
  if (!h.retreat_ns && h.offset==0.) h.heading=yaw;
  if (std::cos(yaw-h.heading)<.999) return pause();
  h.offset+=h.retreat_ns ? std::clamp((now-h.retreat_ns)*1.e-9,0.,.16) : .1;
  h.retreat_ns=now;
}

void applySideHolds(PathWithLaneId & path, const std::vector<Bank> & obstacles)
{
  auto pending=std::move(side_proposals);
  side_proposals.clear();
  const auto data=clip_frame.planner.lock();
  if (!data || !data->route_handler || !data->self_odometry ||
      clip_frame.owner!=&path || clip_frame.samples!=path.points.data() ||
      data->self_odometry.get()!=clip_frame.odom || data->self_odometry->header.stamp!=clip_frame.stamp ||
      path.points.size()<2 || path.left_bound.size()<2 || path.right_bound.size()<2) return;
  const auto stamp=rclcpp::Time(clip_frame.stamp).nanoseconds();
  const auto & pose=data->self_odometry->pose.pose;
  const auto yaw=tf2::getYaw(pose.orientation);
  const double width=data->parameters.vehicle_width;
  if (stamp<=0 || !(width>0.) || !std::isfinite(yaw+pose.position.x+pose.position.y)) return;
  static std::mutex mutex;
  static std::vector<LateralSite> sites;
  const std::lock_guard<std::mutex> lock(mutex);
  const auto stale=[&](const LateralSite & h) {
    return h.handler.expired() || h.map.expired() || h.clock.expired() ||
      (h.handler.lock()==data->route_handler && (!sameSiteRoute(h,data) || stamp<h.odom_ns));
  };
  sites.erase(std::remove_if(sites.begin(),sites.end(),stale),sites.end());
  if (sites.empty() && pending.empty()) return;
  boost::geometry::model::linestring<autoware_utils::Point2d> ref;
  for (const auto & pt:path.points) {
    const auto & p=pt.point.pose.position;
    if (!std::isfinite(p.x+p.y)) return;
    ref.emplace_back(p.x,p.y);
  }
  const auto present=[&](const Bank & bank) {
    const auto & edge=bank.is_left ? path.left_bound : path.right_bound;
    return std::any_of(edge.begin(),edge.end(),[&](const auto & q) {
      return bg_side::distance(autoware_utils::Point2d(q.x,q.y),bank.poly)<1.e-3;
    });
  };
  for (auto & h:pending) {
    if (!sameSiteRoute(h,data) || stamp!=h.odom_ns || !present(h.bank) ||
        !(bg_side::distance(ref,h.bank.poly)>.5*width)) continue;
    if (std::none_of(obstacles.begin(),obstacles.end(),[&](const Bank & b) {
      return h.bank.is_left==b.is_left && h.bank.poly.outer().size()==b.poly.outer().size() &&
        std::equal(h.bank.poly.outer().begin(),h.bank.poly.outer().end(),b.poly.outer().begin(),
          [](const auto & a,const auto & z){return a.x()==z.x() && a.y()==z.y();});
    })) continue;
    const auto existing=std::find_if(sites.begin(),sites.end(),[&](const LateralSite & s) {
      return sameSiteRoute(s,data) && bg_side::distance(s.observed.poly,h.observed.poly)<1.e-3;
    });
    if (existing==sites.end()) {
      RCLCPP_INFO(rclcpp::get_logger("c_car.native_bounds"),"side hold acquired id=%s",h.id.c_str());
      sites.push_back(std::move(h));
    } else if (existing->bank.is_left==h.bank.is_left &&
               bg_side::distance(ref,existing->bank.poly)>bg_side::distance(ref,h.bank.poly)) {
      existing->bank=h.bank;
    }
  }
  std::vector<Bank> extras;
  for (auto it=sites.begin();it!=sites.end();) {
    auto & h=*it;
    if (!sameSiteRoute(h,data)) {++it; continue;}
    const auto clock=h.clock.lock();
    if (!clock) {it=sites.erase(it); continue;}
    const auto now=clock->now().nanoseconds();
    // A timestamp mismatch must never grant vacancy or advance a rear release.
    // Geometry is map-fixed and can still only reduce the native forward bounds.
    const bool current=stamp<=now && now-stamp<=200000000LL;
    h.odom_ns=stamp;
    bool live=false;
    for (const auto & o:obstacles) {
      if (o.poly.outer().size()<4 || !bg_side::is_valid(o.poly) ||
          bg_side::distance(o.poly,h.observed.poly)<1.e-3) {live=true;break;}
    }
    if (current || live) {
      sideVacancy(h,*data,now,live);
    } else {
      h.clear_count=0;
      h.clear_since=h.retreat_ns=0;
    }
    const auto & dp=data->drivable_area_expansion_parameters;
    const double expand=std::max(0.,h.bank.is_left ? dp.drivable_area_left_bound_offset :
      dp.drivable_area_right_bound_offset);
    double far=-1.e20;
    for (const auto & pt:h.bank.poly.outer()) {
      far=std::max(far,(pt.x()-pose.position.x)*std::cos(yaw)+(pt.y()-pose.position.y)*std::sin(yaw)+
        data->parameters.vehicle_info.rear_overhang_m);
    }
    if (current && (far < -width || h.offset>=width+expand+1.)) {
      RCLCPP_INFO(rclcpp::get_logger("c_car.native_bounds"),"side hold released id=%s",h.id.c_str());
      it=sites.erase(it);
      continue;
    }
    ++it;
    const auto skip=[&](const char * reason) {
      RCLCPP_DEBUG(rclcpp::get_logger("c_car.native_bounds"),
        "side hold defer id=%s reason=%s stamp=%ld",h.id.c_str(),reason,static_cast<long>(stamp));
    };
    if (live) {skip("live"); continue;}
    auto bank=h.bank;
    const double retreat=std::max(h.offset,current ? std::clamp(-far,0.,width) : 0.);
    const auto angle=h.offset>0. ? h.heading : yaw;
    const auto shift=bank.is_left ? retreat : -retreat;
    const auto dx=-std::sin(angle)*shift,dy=std::cos(angle)*shift;
    for (auto & q:bank.poly.outer()){q.x()+=dx;q.y()+=dy;}
    bank.pose.position.x+=dx; bank.pose.position.y+=dy;
    if (!(bg_side::distance(ref,bank.poly)>.5*width)) {skip("reference"); continue;}
    const auto & near=path.points[autoware::motion_utils::findNearestIndex(
      path.points,bank.pose.position)].point.pose;
    const auto tangent=tf2::getYaw(near.orientation);
    const auto lat=(bank.pose.position.y-near.position.y)*std::cos(tangent)-
      (bank.pose.position.x-near.position.x)*std::sin(tangent);
    if (!std::isfinite(lat) || std::abs(lat)<.3 || (lat>0.)!=bank.is_left) {skip("side"); continue;}
    // Only supplement a free segment. Never replace, cross or merge a live cut.
    if (std::any_of(obstacles.begin(),obstacles.end(),[&](const Bank & o) {
      return !(bg_side::distance(o.poly,bank.poly)>(o.is_left==bank.is_left ? 1.e-3 : width));
    })) {skip("overlap"); continue;}
    extras.push_back(std::move(bank));
  }
  if (extras.empty()) return;
  // Clip related exclusions in one operation, as in the original live cut.
  // Sequential clipping can incorrectly bridge the gap between obstacles.
  auto trial=path;
  if (!tryClipDrivableBounds(trial,extras) || trial.points.size()!=path.points.size() ||
      !validCut(trial)) return;
  autoware_utils::Polygon2d area;
  for (const auto & q:path.left_bound) area.outer().emplace_back(q.x,q.y);
  for (auto k=path.right_bound.rbegin();k!=path.right_bound.rend();++k)
    area.outer().emplace_back(k->x,k->y);
  bg_side::correct(area);
  if (!bg_side::is_valid(area)) return;
  // Check the entire polygon against the live result from *this call*.
  // Vertex or midpoint tests alone can miss a cut across a concave corner.
  autoware_utils::Polygon2d reduced;
  for (const auto & q:trial.left_bound) reduced.outer().emplace_back(q.x,q.y);
  for (auto k=trial.right_bound.rbegin();k!=trial.right_bound.rend();++k)
    reduced.outer().emplace_back(k->x,k->y);
  bg_side::correct(reduced);
  // The valid original ring has no holes. Check every proposed edge,
  // including the two closing edges, split at all intersections with the
  // native ring. Intervals between crossings have constant inside/outside
  // status. Coincident edges are allowed, to sub-micron numeric precision.
  const auto & outer=area.outer();
  const auto & inner=reduced.outer();
  const auto inside=[&](const auto & q){return bg_side::distance(q,area)<1.e-7;};
  const auto covered=[&]() {
    if (!(std::abs(bg_side::area(reduced))<=std::abs(bg_side::area(area))+1.e-9)) return false;
    std::vector<double> ticks;
    ticks.reserve(12);
    for (size_t i=1;i<inner.size();++i) {
      const auto & a=inner[i-1];
      const auto & b=inner[i];
      if (!inside(a)) return false;
      const double x=b.x()-a.x(),y=b.y()-a.y();
      ticks={0.,1.};
      for (size_t j=1;j<outer.size();++j) {
        const auto & c=outer[j-1];
        const auto & z=outer[j];
        const double vx=z.x()-c.x(),vy=z.y()-c.y();
        const double det=x*vy-y*vx;
        if (det==0.) continue;
        const double dx=c.x()-a.x(),dy=c.y()-a.y();
        const double s=(dx*y-dy*x)/det;
        if (s< -1.e-10 || s>1.+1.e-10) continue;
        const double t=(dx*vy-dy*vx)/det;
        if (t>0. && t<1.) ticks.push_back(t);
      }
      std::sort(ticks.begin(),ticks.end());
      for (size_t j=1;j<ticks.size();++j) {
        const double t=.5*(ticks[j-1]+ticks[j]);
        if (!inside(autoware_utils::Point2d(a.x()+t*x,a.y()+t*y))) return false;
      }
    }
    return true;
  };
  if (!covered()) {
    RCLCPP_DEBUG(rclcpp::get_logger("c_car.native_bounds"),
      "side hold defer reason=outside_live stamp=%ld",static_cast<long>(stamp));
    return;
  }
  RCLCPP_DEBUG(rclcpp::get_logger("c_car.native_bounds"),
    "side hold supplement n=%zu stamp=%ld",extras.size(),static_cast<long>(stamp));
  path.left_bound.swap(trial.left_bound);
  path.right_bound.swap(trial.right_bound);
}
}  // namespace

void queueSideHold(
  const std::shared_ptr<const PlannerData> & data, const rclcpp::Clock::SharedPtr & clock,
  const std::string & id, const DrivableAreaInfo::Obstacle & bank,
  const DrivableAreaInfo::Obstacle & observed)
{
  if (!clock || !data || !data->route_handler || !data->self_odometry) return;
  const auto & r=data->route_handler;
  const auto stamp=rclcpp::Time(data->self_odometry->header.stamp).nanoseconds();
  if (!side_proposals.empty() && side_proposals.front().odom_ns!=stamp) side_proposals.clear();
  if (std::any_of(side_proposals.begin(),side_proposals.end(),
      [&](const auto & s){return s.id==id;})) return;
  side_proposals.push_back({r,r->getLaneletMapPtr(),clock,r->getRouteUuid().uuid,
    r->getRouteHeader().stamp,id,bank,observed,stamp});
}
