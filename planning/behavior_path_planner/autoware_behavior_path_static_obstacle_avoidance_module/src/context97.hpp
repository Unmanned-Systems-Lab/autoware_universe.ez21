// R97, private offline pair. Frame-local geometry only. No stored speeds/permission.
#pragma once
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_utils_geometry/boost_geometry.hpp>
#include <memory>
#include <vector>
namespace autoware::behavior_path_planner::r97 {
using Bank = DrivableAreaInfo::Obstacle;
struct Fixed { Bank bank,physical; double hard; };
struct Evidence {
  const void * state{};
  const void * objects{};
  const void * handler{};
  int64_t ns{},now{};
  autoware_planning_msgs::msg::Trajectory::ConstSharedPtr prior{};
  std::vector<Fixed> fixed;
  std::vector<autoware_utils::Polygon2d> live;
};
__attribute__((visibility("default"))) Evidence & frame();
}
