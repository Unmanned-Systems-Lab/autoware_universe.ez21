// Copyright 2026 C-Car contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "clip_history.hpp"
#include "motion86.hpp"
#include <array>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/time.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <memory>
#include <string>
#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <map>
#include <mutex>
#include <vector>

namespace autoware::behavior_path_planner::native_clip
{
// No lane, geometry or planning state in the ingress callback. Its only
// authority is to certify consecutive observations, never to change a path.
using TrackId = std::array<uint8_t, 16>;
struct Reading
{
  TrackId id;
  double x, y, dx, dy;
  uint8_t label, shape;
  double yaw=0., speed=-1., dz=0.;
  // Immutable view tied to the exact source message, not a reconstruction from dx and dy.
  autoware_perception_msgs::msg::PredictedObject::ConstSharedPtr observed{};
  int64_t source_ns=0;
};
struct Verdict
{
  const char * reason;
  size_t count;
  int64_t latest;
  int64_t received;
  double x, y;
};
class ReceiptHistory
{
  struct Track {
    History recent;
    std::deque<Reading> boxes;
    Reading last{};
    bool stable{false};
    int64_t duplicate_ns{0};
  };
  std::map<TrackId, Track> tracks_;
  std::map<TrackId, Motion86> motion_;
  int64_t stamp_{0}, received_{0};
  const char * invalid_{"no_input"};
  mutable std::mutex mutex_;
  using Final87 = autoware_planning_msgs::msg::Trajectory;
  Final87::ConstSharedPtr final87_;
  int64_t final_rx87_=0, floor87_=0;
  std::weak_ptr<const void> map87_;
  std::string task87_;
  static bool valid(const Reading & r)
  {
    return std::any_of(r.id.begin(), r.id.end(), [](uint8_t v) {return v != 0;}) &&
      std::isfinite(r.x) && std::isfinite(r.y) && std::isfinite(r.dx) && std::isfinite(r.dy) &&
      r.dx > 0.0 && r.dy > 0.0;
  }
public:
  using Odo100 = nav_msgs::msg::Odometry;
  using Set100 = autoware_perception_msgs::msg::PredictedObjects;
private:
  Odo100::ConstSharedPtr pose100_;
  Set100::ConstSharedPtr scene100_;
  int64_t pose_rx100_{};
public:
  void observe100(Odo100::ConstSharedPtr od, int64_t now) {
    std::lock_guard<std::mutex> hold(mutex_);
    if (!od || now < pose_rx100_ || od->header.frame_id!="map" || od->child_frame_id!="base_link") {
      pose100_.reset(); pose_rx100_=now; return;
    }
    const auto ns=rclcpp::Time(od->header.stamp).nanoseconds();
    if (ns<=0 || ns>now || now-ns>200000000LL) {pose100_.reset();return;}
    if (pose100_ && ns<=rclcpp::Time(pose100_->header.stamp).nanoseconds())return;
    pose_rx100_=now; pose100_=std::move(od);
  }
  // Snapshot by immutable source identity. Do not refresh old timestamps.
  Odo100::ConstSharedPtr odom100(int64_t now) const {
    std::lock_guard<std::mutex> hold(mutex_);
    if (!pose100_ || now<pose_rx100_ || now-pose_rx100_>200000000LL) return {};
    auto age=now-rclcpp::Time(pose100_->header.stamp).nanoseconds();
    return age>=0 && age<=200000000LL ? pose100_ : nullptr;
  }
  Set100::ConstSharedPtr scene100(int64_t now) const {
    std::lock_guard<std::mutex> hold(mutex_);
    if (invalid_ || !scene100_ || now<received_ || now<stamp_ || now-stamp_>max_age_ns ||
        stamp_!=rclcpp::Time(scene100_->header.stamp).nanoseconds())return {};
    return scene100_;
  }
  static constexpr int64_t max_age_ns = 750000000;
  void clear()
  {
    std::lock_guard<std::mutex> hold(mutex_);
    tracks_.clear();
    motion_.clear();
    final87_.reset();
    invalid_ = "reset"; pose100_.reset(); scene100_.reset();
  }
  // The scene can be destroyed while the reader survives. Bind on every tick.
  // Reject pre-change trajectories that arrive late, including same-UUID reloads.
  bool bind87(const std::string& key,const std::shared_ptr<const void>& map,int64_t now) {
    std::lock_guard<std::mutex> hold(mutex_);
    if (map && key==task87_ && map87_.lock()==map && now>=floor87_) return false;
    const bool changed=!task87_.empty();
    if(changed){pose100_.reset();scene100_.reset();}
    final87_.reset();
    final_rx87_=0;
    floor87_=now;
    map87_=map;
    task87_=key;
    if(changed){
      tracks_.clear(); motion_.clear(); invalid_="route_or_map_changed";
    }
    return changed;
  }
  // Read-only. No CAN or command publishers, no authority to change speeds.
  void final87(Final87::ConstSharedPtr msg, int64_t rx) {
    std::lock_guard<std::mutex> hold(mutex_);
    if (!msg || task87_.empty() || map87_.expired()) return;
    const auto stamp=[](const auto & m)->int64_t{
      const auto & t=m->header.stamp;
      return int64_t(t.sec)*1000000000LL+t.nanosec;
    };
    const int64_t ns=stamp(msg);
    if(ns<=floor87_ || (final87_ && stamp(final87_)>ns))return;
    if(msg->header.frame_id!="map" || msg->points.size()<2 || ns>rx || rx-ns>200000000LL) {
      final87_.reset();
      return;
    }
    final87_=std::move(msg);
    final_rx87_=rx;
  }
  Final87::ConstSharedPtr prior87(int64_t now) const {
    std::lock_guard<std::mutex> hold(mutex_);
    if (!final87_ || map87_.expired() || now<final_rx87_ || now-final_rx87_>200000000LL ||
        final87_->header.frame_id!="map" || final87_->points.size()<2) return {};
    const auto & t=final87_->header.stamp;
    const int64_t age=now-(int64_t(t.sec)*1000000000LL+t.nanosec);
    if (age<0 || age>200000000LL) return {};
    return final87_;
  }
  bool recentlyMoving(const TrackId & id) const {
    std::lock_guard<std::mutex> hold(mutex_);
    const auto q=motion_.find(id);
    return q!=motion_.end() && q->second.moving();
  }
  void receive(int64_t stamp, int64_t now, const std::vector<Reading> & readings, bool map_frame, Set100::ConstSharedPtr scene={})
  {
    std::lock_guard<std::mutex> hold(mutex_);
    if (now < received_) {
      tracks_.clear();
      motion_.clear();
      stamp_ = 0;
    }
    if (stamp <= 0 || now <= 0 || now - stamp < -100000000 || !map_frame) {
      tracks_.clear();
      invalid_ = !map_frame ? "frame_mismatch" : "invalid_time";
      return;
    }
    if (stamp <= stamp_) return; // duplicates and late arrivals cannot refresh a track
    received_ = now;
    stamp_ = stamp;
    scene100_=std::move(scene);
    if (now - stamp > max_age_ns) {
      tracks_.clear();
      invalid_ = "late_at_receipt";
      return;
    }
    invalid_ = nullptr;
    for(auto it=motion_.begin();it!=motion_.end();){
      if(stamp-it->second.latest>12000000000LL)it=motion_.erase(it);
      else ++it;
    }
    for (const auto & o : readings) {
      if (!valid(o)) continue;
      auto & t = tracks_[o.id];
      if (t.duplicate_ns == stamp || t.recent.latest_ns == stamp) {
        t.recent = History{};
        t.stable = false;
        t.boxes.clear();
        t.duplicate_ns = stamp;
        motion_[o.id].breakSeries();
        continue;
      }
      if (t.last.label != o.label || t.last.shape != o.shape) t.recent = History{};
      motion_[o.id].observe(stamp,o.x,o.y);
      t.last = o;
      t.recent.observe({stamp, o.x, o.y, 0.0});
      if (t.recent.window.size()==1) t.boxes.clear();
      t.boxes.push_back(o);
      while (t.boxes.size()>t.recent.window.size()) t.boxes.pop_front();
      t.stable = t.recent.settled(false);
    }
    for (auto it = tracks_.begin(); it != tracks_.end();) {
      if (it->second.recent.latest_ns != stamp) it = tracks_.erase(it);
      else ++it;
    }
  }
  // Bind the planning snapshot to a consecutive window of real receipts. If
  // a newer frame arrived during planning it must be INCLUDED, never ignored.
  bool snapshot(const Reading & r, int64_t source, int64_t now,
                std::vector<Reading>& out, int64_t & revision) const {
    out.clear();
    std::lock_guard<std::mutex> hold(mutex_);
    if(invalid_ || source<=0 || stamp_<source || now<received_ ||
       now-source>max_age_ns || now-stamp_< -100000000 || !valid(r))return false;
    const auto it=tracks_.find(r.id);
    if(it==tracks_.end())return false;
    const auto & t=it->second;
    const auto & h=t.recent.window;
    if(t.duplicate_ns==stamp_ || h.size()<4 || h.size()!=t.boxes.size() ||
       h.back().ns!=stamp_ || h.back().ns-h.front().ns<History::span_ns)return false;
    const auto i=std::find_if(h.begin(),h.end(),[&](const auto & a){return a.ns==source;});
    if(i==h.end())return false;
    const auto & b=t.boxes[std::distance(h.begin(),i)];
    if (b.label!=r.label || b.shape!=r.shape || b.x!=r.x || b.y!=r.y ||
        b.dx!=r.dx || b.dy!=r.dy || b.dz!=r.dz || b.yaw!=r.yaw || b.speed!=r.speed)
      return false;
    revision=stamp_;
    out.assign(t.boxes.begin(),t.boxes.end());
    return true;
  }


  // Read-only sweep evidence. Unlike a replacement snapshot, this
  // authorizes no geometry change. Require the planner measurement in the
  // contiguous window and all newer boxes through the latest live receipt.
  bool sweepWindow(const Reading & r, int64_t source, int64_t now,
                std::vector<Reading>& out, int64_t & revision) const {
    out.clear();
    std::lock_guard<std::mutex> hold(mutex_);
    if(invalid_ || source<=0 || stamp_<source || now<received_ ||
       now-stamp_>max_age_ns || now-stamp_< -100000000 || !valid(r))return false;
    const auto it=tracks_.find(r.id);
    if(it==tracks_.end())return false;
    const auto & t=it->second;
    const auto & h=t.recent.window;
    if(t.duplicate_ns==stamp_ || h.size()<4 || h.size()!=t.boxes.size() ||
       h.back().ns!=stamp_ || h.back().ns-h.front().ns<History::span_ns)return false;
    const auto i=std::find_if(h.begin(),h.end(),[&](const auto & a){return a.ns==source;});
    if(i==h.end())return false;
    const auto & b=t.boxes[std::distance(h.begin(),i)];
    if (b.label!=r.label || b.shape!=r.shape || b.x!=r.x || b.y!=r.y ||
        b.dx!=r.dx || b.dy!=r.dy || b.dz!=r.dz || b.yaw!=r.yaw || b.speed!=r.speed)
      return false;
    revision=stamp_;
    out.assign(t.boxes.begin(),t.boxes.end());
    return true;
  }


  Verdict check(const Reading & applied, int64_t source, int64_t now, History * window = nullptr,
    double lock_max_speed = -1.0) const
  {
    std::lock_guard<std::mutex> hold(mutex_);
    Verdict v{invalid_, 0, stamp_, received_, 0, 0};
    if (invalid_) return v;
    if (now - stamp_ > max_age_ns || now < stamp_ - 100000000 || now < received_) {
      v.reason = "latest_stale"; return v;
    }
    auto it = tracks_.find(applied.id);
    if (it == tracks_.end()) { v.reason = "target_missing"; return v; }
    const auto & t = it->second;
    const auto & h = t.recent.window;
    v.count = h.size();
    v.x = t.last.x;
    v.y = t.last.y;
    if (source <= 0 || now - source > max_age_ns || now < source - 100000000)
      v.reason = "planner_source_stale";
    else if (source > stamp_ || std::none_of(h.begin(), h.end(),
        [&](const auto & a) {return a.ns == source;})) v.reason = "source_not_in_window";
    else if (!valid(applied) || applied.label != t.last.label || applied.shape != t.last.shape)
      v.reason = "identity_changed";
    else if (h.size() < 4) v.reason = "need_four_frames";
    else if (h.back().ns - h.front().ns < History::span_ns) v.reason = "short_span";
    else if (motion_.count(applied.id) && motion_.at(applied.id).moving())
      v.reason = "recent_motion";
    else if (!t.stable) v.reason = "unstable_position";
    // Only for commitment. A single slow estimate does not make a moving
    // target a stable site. Check the very same observations under this lock.
    else if (lock_max_speed >= 0.0 && (t.boxes.size() != h.size() ||
      std::any_of(t.boxes.begin(), t.boxes.end(), [&](const auto & b) {
        return !std::isfinite(b.speed) || b.speed < 0.0 || b.speed > lock_max_speed;
      }))) v.reason = "speed_window";
    else if (std::hypot(v.x - applied.x, v.y - applied.y) > 0.32 ||
             t.last.dx - applied.dx >= History::displacement_m ||
             t.last.dy - applied.dy >= History::displacement_m)
      v.reason = "applied_shape_changed";
    if (!v.reason && window) *window = t.recent;
    return v;
  }
};
}  // namespace autoware::behavior_path_planner::native_clip
