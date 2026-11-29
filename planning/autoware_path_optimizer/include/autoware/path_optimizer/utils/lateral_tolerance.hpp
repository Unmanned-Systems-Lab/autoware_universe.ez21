// SPDX-License-Identifier: Apache-2.0
#ifndef AUTOWARE__PATH_OPTIMIZER__UTILS__LATERAL_TOLERANCE_HPP_
#define AUTOWARE__PATH_OPTIMIZER__UTILS__LATERAL_TOLERANCE_HPP_

#include <autoware/vehicle_info_utils/vehicle_info.hpp>
#include <autoware_utils/geometry/boost_geometry.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <array>
#include <optional>
#include <vector>

namespace autoware::path_optimizer::geometry_utils
{
struct LateralToleranceArea
{
  autoware_utils::Polygon2d corridor;
  std::array<autoware_utils::Polygon2d, 2> end_caps;
  bool covers(
    const geometry_msgs::msg::Pose & pose,
    const autoware::vehicle_info_utils::VehicleInfo & vehicle) const;
};

std::optional<LateralToleranceArea> makeLateralToleranceArea(
  const std::vector<geometry_msgs::msg::Point> & left,
  const std::vector<geometry_msgs::msg::Point> & right, double tolerance_m);
}  // namespace autoware::path_optimizer::geometry_utils
#endif
