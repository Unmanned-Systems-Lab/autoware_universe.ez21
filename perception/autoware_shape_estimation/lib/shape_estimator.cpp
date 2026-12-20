// Copyright 2018 Autoware Foundation. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/shape_estimation/shape_estimator.hpp"

#include "autoware/shape_estimation/corrector/corrector.hpp"
#include "autoware/shape_estimation/filter/filter.hpp"
#include "autoware/shape_estimation/model/model.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>

namespace autoware::shape_estimation
{

using Label = autoware_perception_msgs::msg::ObjectClassification;

namespace
{
// The L-shape score can put empty corners of a long roadside return across the road.
// Only change the heading of the fit and its XY extents. Never trim a cluster.
void refineLongUnknownBox(
  const pcl::PointCloud<pcl::PointXYZ> & cluster,
  autoware_perception_msgs::msg::Shape & shape, geometry_msgs::msg::Pose & pose)
{
  constexpr size_t min_points = 128;
  constexpr double min_length = 12.0;
  constexpr double max_width = 2.5;
  constexpr double min_aspect = 7.0;
  constexpr double margin_per_side = 0.12;  // One field voxel, in addition to planner margins.
  constexpr double min_area_ratio = 1.20;
  const auto & d = shape.dimensions;
  if (
    shape.type != autoware_perception_msgs::msg::Shape::BOUNDING_BOX ||
    cluster.size() < min_points || !std::isfinite(d.x * d.y) || d.x <= 0.0 || d.y <= 0.0 ||
    std::hypot(d.x, d.y) < min_length) {
    return;
  }

  std::vector<cv::Point2f> xy;
  xy.reserve(cluster.size());
  for (const auto & p : cluster) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      return;
    }
    xy.emplace_back(p.x, p.y);
  }
  cv::RotatedRect rect;
  try {
    rect = cv::minAreaRect(xy);
  } catch (const cv::Exception &) {
    return;  // Retain the original estimate on a failed fit.
  }
  if (!(rect.size.width > 0.0F && rect.size.height > 0.0F) || !std::isfinite(rect.angle)) {
    return;
  }
  // Fit along the long axis. Recompute BOTH intervals in double precision from EVERY
  // point instead of using the float-valued corners or discarding possible outliers.
  const double degrees = rect.angle + (rect.size.width < rect.size.height ? 90.0 : 0.0);
  const double yaw = std::remainder(degrees, 180.0) * (M_PI / 180.0);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  double lo_x = std::numeric_limits<double>::infinity();
  double lo_y = lo_x;
  double hi_x = -lo_x;
  double hi_y = -lo_y;
  for (const auto & p : xy) {
    const double x = p.x * c + p.y * s;
    const double y = -p.x * s + p.y * c;
    lo_x = std::min(lo_x, x);
    hi_x = std::max(hi_x, x);
    lo_y = std::min(lo_y, y);
    hi_y = std::max(hi_y, y);
  }
  const double length = hi_x - lo_x;
  const double width = hi_y - lo_y;
  const double padded_length = length + 2.0 * margin_per_side;
  const double padded_width = width + 2.0 * margin_per_side;
  if (
    length < min_length || width <= 0.0 || width > max_width || length < min_aspect * width ||
    d.x * d.y < min_area_ratio * padded_length * padded_width) {
    return;
  }
  const double mx = (lo_x + hi_x) * 0.5;
  const double my = (lo_y + hi_y) * 0.5;
  shape.dimensions.x = padded_length;
  shape.dimensions.y = padded_width;
  pose.position.x = mx * c - my * s;
  pose.position.y = mx * s + my * c;
  pose.orientation.x = 0.0;
  pose.orientation.y = 0.0;
  pose.orientation.z = std::sin(yaw * 0.5);
  pose.orientation.w = std::cos(yaw * 0.5);
}
}  // namespace

ShapeEstimator::ShapeEstimator(bool use_corrector, bool use_filter, bool use_boost_bbox_optimizer)
: use_corrector_(use_corrector),
  use_filter_(use_filter),
  use_boost_bbox_optimizer_(use_boost_bbox_optimizer)
{
}

bool ShapeEstimator::estimateShapeAndPose(
  const uint8_t label, const pcl::PointCloud<pcl::PointXYZ> & cluster,
  const boost::optional<ReferenceYawInfo> & ref_yaw_info,
  const boost::optional<ReferenceShapeSizeInfo> & ref_shape_size_info,
  const boost::optional<geometry_msgs::msg::Pose> & ref_pose,
  autoware_perception_msgs::msg::Shape & shape_output, geometry_msgs::msg::Pose & pose_output)
{
  autoware_perception_msgs::msg::Shape shape;
  geometry_msgs::msg::Pose pose;
  // estimate shape
  bool reverse_to_unknown = false;
  if (!estimateOriginalShapeAndPose(label, cluster, ref_yaw_info, shape, pose)) {
    reverse_to_unknown = true;
  }

  // rule based filter
  if (use_filter_) {
    if (!applyFilter(label, shape, pose)) {
      reverse_to_unknown = true;
    }
  }

  // rule based corrector
  if (use_corrector_) {
    bool use_reference_yaw = ref_yaw_info ? true : false;
    if (!applyCorrector(label, use_reference_yaw, ref_shape_size_info, ref_pose, shape, pose)) {
      reverse_to_unknown = true;
    }
  }
  if (reverse_to_unknown) {
    estimateOriginalShapeAndPose(Label::UNKNOWN, cluster, ref_yaw_info, shape, pose);
    shape_output = shape;
    pose_output = pose;
    return false;
  }
  if (label == Label::UNKNOWN && !ref_yaw_info && !ref_shape_size_info && !ref_pose) {
    refineLongUnknownBox(cluster, shape, pose);
  }
  shape_output = shape;
  pose_output = pose;
  return true;
}

bool ShapeEstimator::estimateOriginalShapeAndPose(
  const uint8_t label, const pcl::PointCloud<pcl::PointXYZ> & cluster,
  const boost::optional<ReferenceYawInfo> & ref_yaw_info,
  autoware_perception_msgs::msg::Shape & shape_output, geometry_msgs::msg::Pose & pose_output)
{
  // estimate shape
  std::unique_ptr<model::ShapeEstimationModelInterface> model_ptr;
  if (
    label == Label::CAR || label == Label::TRUCK || label == Label::BUS ||
    label == Label::TRAILER || label == Label::MOTORCYCLE || label == Label::BICYCLE) {
    model_ptr.reset(new model::BoundingBoxShapeModel(ref_yaw_info, use_boost_bbox_optimizer_));
  } else if (label == Label::PEDESTRIAN) {
    model_ptr.reset(new model::CylinderShapeModel());
  } else {
    // For clustered unknown obstacles, a bounding box keeps non-zero BEV size for downstream
    // tracker/planner modules without requiring a semantic label.
    model_ptr.reset(new model::BoundingBoxShapeModel(ref_yaw_info, use_boost_bbox_optimizer_));
  }

  return model_ptr->estimate(cluster, shape_output, pose_output);
}

bool ShapeEstimator::applyFilter(
  const uint8_t label, const autoware_perception_msgs::msg::Shape & shape,
  const geometry_msgs::msg::Pose & pose)
{
  std::unique_ptr<filter::ShapeEstimationFilterInterface> filter_ptr;
  if (label == Label::CAR) {
    filter_ptr.reset(new filter::CarFilter);
  } else if (label == Label::BUS) {
    filter_ptr.reset(new filter::BusFilter);
  } else if (label == Label::TRUCK) {
    filter_ptr.reset(new filter::TruckFilter);
  } else if (label == Label::TRAILER) {
    filter_ptr.reset(new filter::TrailerFilter);
  } else {
    filter_ptr.reset(new filter::NoFilter);
  }

  return filter_ptr->filter(shape, pose);
}

bool ShapeEstimator::applyCorrector(
  const uint8_t label, const bool use_reference_yaw,
  const boost::optional<ReferenceShapeSizeInfo> & ref_shape_size_info,
  const boost::optional<geometry_msgs::msg::Pose> & ref_pose,
  autoware_perception_msgs::msg::Shape & shape, geometry_msgs::msg::Pose & pose)
{
  std::unique_ptr<corrector::ShapeEstimationCorrectorInterface> corrector_ptr;

  if (ref_shape_size_info && use_reference_yaw) {
    if (ref_pose) {
      corrector_ptr.reset(new corrector::ReferenceObjectBasedVehicleCorrector(
        ref_shape_size_info.get(), ref_pose.get()));
    } else {
      corrector_ptr.reset(
        new corrector::ReferenceShapeBasedVehicleCorrector(ref_shape_size_info.get()));
    }
  } else if (label == Label::CAR) {
    corrector_ptr.reset(new corrector::CarCorrector(use_reference_yaw));
  } else if (label == Label::BUS) {
    corrector_ptr.reset(new corrector::BusCorrector(use_reference_yaw));
  } else if (label == Label::TRUCK) {
    corrector_ptr.reset(new corrector::TruckCorrector(use_reference_yaw));
  } else if (label == Label::TRAILER) {
    corrector_ptr.reset(new corrector::TrailerCorrector(use_reference_yaw));
  } else if (label == Label::MOTORCYCLE || label == Label::BICYCLE) {
    corrector_ptr.reset(new corrector::BicycleCorrector(use_reference_yaw));
  } else {
    corrector_ptr.reset(new corrector::NoCorrector);
  }

  return corrector_ptr->correct(shape, pose);
}

}  // namespace autoware::shape_estimation
