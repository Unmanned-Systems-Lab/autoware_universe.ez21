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

#include "shape_estimation_node.hpp"
#include "../lib/r82_shape.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <limits>
#include <vector>

#include "autoware/shape_estimation/shape_estimator.hpp"
#include "autoware_utils/math/unit_conversion.hpp"

#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>

#include "autoware_perception_msgs/msg/object_classification.hpp"
#include <geometry_msgs/msg/point32.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <memory>
#include <string>

namespace autoware::shape_estimation
{

using Label = autoware_perception_msgs::msg::ObjectClassification;

namespace
{
// R85: change only the published footprint, after the native estimator and filters.
struct XY85 { double x, y; };
struct Counts85
{
  std::size_t hull{}, box{}, repaired{}, skipped_xy{}, vertices{}, samples{};
};

double cross85(const XY85 & a, const XY85 & b, const XY85 & c)
{
  return (b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x);
}

// Counterclockwise, no duplicate closing vertex, matching the native polygon model.
std::vector<XY85> hull85(std::vector<XY85> & p)
{
  std::sort(p.begin(), p.end(), [](const XY85 & a, const XY85 & b) {
    return a.x < b.x || (a.x == b.x && a.y < b.y);
  });
  p.erase(std::unique(p.begin(), p.end(), [](const XY85 & a, const XY85 & b) {
    return a.x == b.x && a.y == b.y;
  }), p.end());
  if (p.size() < 3) return {};
  std::vector<XY85> out;
  const auto append = [&](const XY85 & q, const std::size_t begin) {
    while (out.size() >= begin + 2 && cross85(out[out.size()-2], out.back(), q) <= 0.) {
      out.pop_back();
    }
    out.push_back(q);
  };
  for (const auto & q : p) append(q, 0);
  const auto begin = out.size()-1;
  for (auto i = p.rbegin()+1; i != p.rend(); ++i) append(*i, begin);
  out.pop_back();
  return out;
}

void polygon85(
  const pcl::PointCloud<pcl::PointXYZ> & cloud,
  autoware_perception_msgs::msg::DetectedObject & obj, Counts85 & stats)
{
  using Shape = autoware_perception_msgs::msg::Shape;
  auto & pose = obj.kinematics.pose_with_covariance.pose;
  auto & q = pose.orientation;
  auto & d = obj.shape.dimensions;
  const auto valid = [](double v) { return std::isfinite(v) && v > 0.; };
  const double inf = std::numeric_limits<double>::infinity();
  double x0=inf, y0=inf, z0=inf, x1=-inf, y1=-inf, z1=-inf;
  for (const auto & p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) { ++stats.skipped_xy; continue; }
    x0=std::min<double>(x0,p.x); x1=std::max<double>(x1,p.x);
    y0=std::min<double>(y0,p.y); y1=std::max<double>(y1,p.y);
    if (std::isfinite(p.z)) { z0=std::min<double>(z0,p.z); z1=std::max<double>(z1,p.z); }
  }
  const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  bool repaired = false;
  if (!valid(norm) || std::abs(norm-1.) > .001) {
    q.x = q.y = q.z = 0.; q.w = 1.; repaired = true;
  }
  if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y)) {
    pose.position.x = x1>=x0 ? .5*(x1+x0) : 0.;
    pose.position.y = y1>=y0 ? .5*(y1+y0) : 0.;
    repaired = true;
  }
  if (!std::isfinite(pose.position.z)) {
    pose.position.z = z1>=z0 ? .5*(z1+z0) : 0.; repaired = true;
  }
  const double yaw = tf2::getYaw(q), c = std::cos(yaw), s = std::sin(yaw);
  std::vector<XY85> local;
  local.reserve(cloud.size());
  double ax=0., ay=0.;
  for (const auto & p : cloud) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) continue;
    const double x=p.x-pose.position.x, y=p.y-pose.position.y;
    local.push_back({c*x+s*y, c*y-s*x});
    ax=std::max(ax,std::abs(local.back().x)); ay=std::max(ay,std::abs(local.back().y));
  }
  stats.samples += local.size();
  if (!valid(d.x)) d.x = std::max(.001,2.*ax);
  if (!valid(d.y)) d.y = std::max(.001,2.*ay);
  if (!valid(d.z)) d.z = z1>=z0 ? std::max(.001,z1-z0) : .1;
  if (repaired) ++stats.repaired;
  // Quantize BEFORE checking containment. A tiny outward square around each
  // hull vertex prevents a float32 cast from shaving off boundary samples.
  const double pad = std::max(.0001, 8.*std::numeric_limits<float>::epsilon()*std::max(ax,ay));
  std::vector<XY85> poly;
  if (!repaired) {
    const auto hull = hull85(local);
    double twice_area = 0.;
    for (std::size_t i=2; i<hull.size(); ++i) twice_area += cross85(hull[0],hull[i-1],hull[i]);
    if (twice_area > 2.e-6) {
      std::vector<XY85> rounded;
      rounded.reserve(4*hull.size());
      for (const auto & v : hull) {
        for (double dx : {-pad,pad}) for (double dy : {-pad,pad}) {
          rounded.push_back({static_cast<float>(v.x+dx), static_cast<float>(v.y+dy)});
        }
      }
      poly = hull85(rounded);
      bool covers = poly.size() >= 3;
      for (std::size_t i=0; covers && i<poly.size(); ++i) {
        const auto & a=poly[i];
        const auto & b=poly[(i+1)%poly.size()];
        for (const auto & p : local) {
          if (!(cross85(a,b,p)>=0.)) { covers=false; break; }
        }
      }
      if (!covers) poly.clear();
    }
  }
  if (poly.empty()) {
    // Never drop a native output on a degenerate or failed fit. Enclose the
    // upstream dimensions AND every finite XY, including those with invalid Z.
    const double x = std::max({ax, .5*d.x, .05}) + pad;
    const double y = std::max({ay, .5*d.y, .05}) + pad;
    poly = {{-x,-y},{x,-y},{x,y},{-x,y}};
    ++stats.box;
  } else {
    ++stats.hull;
  }
  auto & footprint = obj.shape.footprint.points;
  footprint.clear();
  footprint.reserve(poly.size());
  for (const auto & v : poly) {
    geometry_msgs::msg::Point32 pt;
    pt.x=static_cast<float>(v.x); pt.y=static_cast<float>(v.y); pt.z=0.f;
    footprint.push_back(pt);
  }
  stats.vertices += footprint.size();
  obj.shape.type = Shape::POLYGON;
}
}  // namespace

ShapeEstimationNode::ShapeEstimationNode(const rclcpp::NodeOptions & node_options)
: Node("shape_estimation", node_options)
{
  using std::placeholders::_1;
  sub_ = create_subscription<DetectedObjectsWithFeature>(
    "input", rclcpp::QoS{1}, std::bind(&ShapeEstimationNode::callback, this, _1));

  pub_ = create_publisher<DetectedObjectsWithFeature>("objects", rclcpp::QoS{1});
  bool use_corrector = declare_parameter<bool>("use_corrector");
  bool use_filter = declare_parameter<bool>("use_filter");
  use_vehicle_reference_yaw_ = declare_parameter<bool>("use_vehicle_reference_yaw");
  use_vehicle_reference_shape_size_ = declare_parameter<bool>("use_vehicle_reference_shape_size");
  bool use_boost_bbox_optimizer = declare_parameter<bool>("use_boost_bbox_optimizer");
  fix_filtered_objects_label_to_unknown_ =
    declare_parameter<bool>("fix_filtered_objects_label_to_unknown");
  RCLCPP_INFO(this->get_logger(), "using boost shape estimation : %d", use_boost_bbox_optimizer);
  estimator_ =
    std::make_unique<ShapeEstimator>(use_corrector, use_filter, use_boost_bbox_optimizer);

#ifdef USE_CUDA
  use_ml_shape_estimation_ = declare_parameter<bool>("model_params.use_ml_shape_estimator");
  if (use_ml_shape_estimation_) {
    std::string model_path = declare_parameter<std::string>("model_path");
    min_points_ = declare_parameter<int>("model_params.minimum_points");
    std::string precision = declare_parameter<std::string>("model_params.precision");
    int batch_size = declare_parameter<int>("model_params.batch_size");
    tensorrt_shape_estimator_ =
      std::make_unique<TrtShapeEstimator>(model_path, precision, batch_size);
    if (this->declare_parameter("model_params.build_only", false)) {
      RCLCPP_INFO(this->get_logger(), "TensorRT engine is built and shutdown node.");
      rclcpp::shutdown();
    }
  }
#endif

  processing_time_publisher_ =
    std::make_unique<autoware_utils::DebugPublisher>(this, "shape_estimation");
  stop_watch_ptr_ = std::make_unique<autoware_utils::StopWatch<std::chrono::milliseconds>>();
  stop_watch_ptr_->tic("cyclic_time");
  stop_watch_ptr_->tic("processing_time");
  published_time_publisher_ = std::make_unique<autoware_utils::PublishedTimePublisher>(this);
}

static autoware_perception_msgs::msg::ObjectClassification::_label_type get_label(
  const autoware_perception_msgs::msg::DetectedObject::_classification_type & classification)
{
  if (classification.empty()) {
    return Label::UNKNOWN;
  }
  return classification.front().label;
}

static bool label_is_vehicle(
  const autoware_perception_msgs::msg::ObjectClassification::_label_type & label)
{
  return Label::CAR == label || Label::TRUCK == label || Label::BUS == label ||
         Label::TRAILER == label;
}

void ShapeEstimationNode::callback(const DetectedObjectsWithFeature::ConstSharedPtr input_msg)
{
  stop_watch_ptr_->toc("processing_time", true);
  // Guard
  if (pub_->get_subscription_count() < 1) {
    return;
  }

  // Create output msg
  DetectedObjectsWithFeature output_msg;
  output_msg.header = input_msg->header;
  Counts85 counts85;

  // Create ml model input batch
  DetectedObjectsWithFeature input_trt_batch;

  // R82 batches only unlabelled clouds. All native postprocessing is retained.
  using Cloud82 = pcl::PointCloud<pcl::PointXYZ>;
  std::vector<Cloud82::Ptr> clouds82;
  std::vector<r82_shape::Point> xy82;
  std::vector<int> starts82{0};
  std::vector<float> theta82;
  std::vector<r82_shape::Axis> axes82;
  clouds82.reserve(input_msg->feature_objects.size());
  constexpr float step82 = M_PI / 180.0;
  constexpr float max82 = M_PI * 0.5;
  for (float t = 0; t <= max82 + 0.001f; t += step82) {
    axes82.push_back({t, std::cos(t), std::sin(t)});
  }
  const bool enable82 = std::getenv("R82_SHAPE_CPU") == nullptr;
  for (const auto & item82 : input_msg->feature_objects) {
    Cloud82::Ptr cloud82(new Cloud82);
    pcl::fromROSMsg(item82.feature.cluster, *cloud82);
    clouds82.push_back(cloud82);
    if (enable82 && get_label(item82.object.classification) == Label::UNKNOWN) {
      for (const auto & pt82 : *cloud82) {
        if (!std::isfinite(pt82.x) || !std::isfinite(pt82.y) || !std::isfinite(pt82.z)) {
          xy82.resize(static_cast<std::size_t>(starts82.back()));
          break;
        }
        xy82.push_back({pt82.x, pt82.y});
      }
    }
    starts82.push_back(static_cast<int>(xy82.size()));
  }
  const auto error82 = r82_shape::batch(xy82, starts82, axes82, theta82);
  if (error82 != nullptr) {
    theta82.assign(clouds82.size(), -1.0f);
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000, "R82 shape fallback to CPU: %s", error82);
  }
  if (std::getenv("R82_SHAPE_AUDIT")) {
    std::size_t fitted82 = 0;
    for (const float t : theta82) {
      if (t >= 0.0f) { ++fitted82; }
    }
    std::fprintf(stderr, "R82_SHAPE %d.%09u clouds=%zu gpu=%zu xy=%zu fallback=%d\n",
      input_msg->header.stamp.sec, input_msg->header.stamp.nanosec,
      clouds82.size(), fitted82, xy82.size(), int(error82 != nullptr));
  }
  for (std::size_t i82 = 0; i82 < clouds82.size(); ++i82) {
    const auto & feature_object = input_msg->feature_objects[i82];
    const auto & object = feature_object.object;
    const auto label = get_label(object.classification);
    const auto is_vehicle = label_is_vehicle(label);
    const auto & cluster = clouds82[i82];
    const r82_shape::Scope shape82(cluster.get(), theta82[i82]);

    // check cluster data
    if (cluster->empty()) {
      continue;
    }

#ifdef USE_CUDA
    // If ml based shape estimation is enabled, add object to input batch and continue
    if (is_vehicle && use_ml_shape_estimation_ && cluster->size() > min_points_) {
      input_trt_batch.feature_objects.push_back(feature_object);
      continue;
    }
#endif

    // estimate shape and pose
    autoware_perception_msgs::msg::Shape shape;
    geometry_msgs::msg::Pose pose;
    boost::optional<ReferenceYawInfo> ref_yaw_info = boost::none;
    boost::optional<ReferenceShapeSizeInfo> ref_shape_size_info = boost::none;
    boost::optional<geometry_msgs::msg::Pose> ref_pose = boost::none;
    if (use_vehicle_reference_yaw_ && is_vehicle) {
      ref_yaw_info = ReferenceYawInfo{
        static_cast<float>(tf2::getYaw(object.kinematics.pose_with_covariance.pose.orientation)),
        autoware_utils::deg2rad(10)};
    }
    if (use_vehicle_reference_shape_size_ && is_vehicle) {
      ref_shape_size_info = ReferenceShapeSizeInfo{object.shape, ReferenceShapeSizeInfo::Mode::Min};
    }
    const bool estimated_success = estimator_->estimateShapeAndPose(
      label, *cluster, ref_yaw_info, ref_shape_size_info, ref_pose, shape, pose);

    // If the shape estimation fails, change to Unknown object.
    if (!fix_filtered_objects_label_to_unknown_ && !estimated_success) {
      continue;
    }
    output_msg.feature_objects.push_back(feature_object);
    if (!estimated_success) {
      auto & classes = output_msg.feature_objects.back().object.classification;
      if (classes.empty()) classes.emplace_back();
      classes.front().label = Label::UNKNOWN;
    }

    output_msg.feature_objects.back().object.shape = shape;
    output_msg.feature_objects.back().object.kinematics.pose_with_covariance.pose = pose;
    polygon85(*cluster, output_msg.feature_objects.back().object, counts85);
  }

#ifdef USE_CUDA
  DetectedObjectsWithFeature output_model;
  if (use_ml_shape_estimation_ && !input_trt_batch.feature_objects.empty()) {
    tensorrt_shape_estimator_->inference(input_trt_batch, output_model);
  }
  for (auto & feature_object : output_model.feature_objects) {
    output_msg.feature_objects.push_back(feature_object);
    Cloud82 trt_cloud;
    pcl::fromROSMsg(feature_object.feature.cluster, trt_cloud);
    polygon85(trt_cloud, output_msg.feature_objects.back().object, counts85);
  }
#endif

  if (std::getenv("R85_SHAPE_AUDIT") || std::getenv("R82_SHAPE_AUDIT")) {
    std::fprintf(stderr,
      "R85_SHAPE %d.%09u input=%zu output=%zu hull=%zu fallback=%zu pose_repaired=%zu "
      "samples=%zu skipped_xy=%zu vertices=%zu\n",
      input_msg->header.stamp.sec, input_msg->header.stamp.nanosec,
      input_msg->feature_objects.size(), output_msg.feature_objects.size(),
      counts85.hull, counts85.box, counts85.repaired, counts85.samples,
      counts85.skipped_xy, counts85.vertices);
  }
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
    "R85 shape output=%zu hull=%zu fallback=%zu pose_repaired=%zu",
    output_msg.feature_objects.size(), counts85.hull, counts85.box, counts85.repaired);

  // Publish
  pub_->publish(output_msg);
  published_time_publisher_->publish_if_subscribed(pub_, output_msg.header.stamp);
  processing_time_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/cyclic_time_ms", stop_watch_ptr_->toc("cyclic_time", true));
  processing_time_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/processing_time_ms", stop_watch_ptr_->toc("processing_time", true));
}
}  // namespace autoware::shape_estimation

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::shape_estimation::ShapeEstimationNode)
