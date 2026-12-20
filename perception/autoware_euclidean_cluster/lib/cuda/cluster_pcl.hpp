#pragma once

#include "cluster.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <algorithm>
#include <climits>
#include <stdexcept>
#include <vector>

// Drop-in replacement for the KdTree + EuclideanClusterExtraction stage.
// Pass the existing PCL cloud AFTER the use_height projection. The order of
// the points, saved leaf layout, max-voxel checks and random sampling stay intact.
inline bool cluster_gpu_pcl(const pcl::PointCloud<pcl::PointXYZ> &cloud, float tolerance,
                            int max_cluster_size, std::vector<pcl::PointIndices> &result) {
  result.clear();
  if (cloud.size() > INT_MAX || max_cluster_size <= 0) return false;
  thread_local std::vector<float> xyz;
  thread_local std::vector<int> labels, slot;
  xyz.resize(3 * cloud.size());
  for (size_t i = 0; i < cloud.size(); ++i) {
    xyz[3*i] = cloud[i].x;
    xyz[3*i+1] = cloud[i].y;
    xyz[3*i+2] = cloud[i].z;
  }
  if (!cluster_gpu(xyz.data(), static_cast<int>(cloud.size()), 0.f, tolerance, labels))
    return false;
  slot.assign(cloud.size(), -1);
  for (size_t i = 0; i < labels.size(); ++i) {
    int k = labels[i];
    if (k < 0) continue;
    if (static_cast<size_t>(k) > i) { result.clear(); return false; }
    if (slot[k] < 0) {
      slot[k] = static_cast<int>(result.size());
      result.emplace_back();
      result.back().header = cloud.header;
    }
    result[slot[k]].indices.push_back(static_cast<int>(i));
  }
  result.erase(std::remove_if(result.begin(), result.end(), [max_cluster_size](const auto &cluster) {
    return cluster.indices.size() > static_cast<size_t>(max_cluster_size);
  }), result.end());
  // Same ordering and tie handling as PCL's EuclideanClusterExtraction::extract.
  std::sort(result.rbegin(), result.rend(), [](const auto &a, const auto &b) {
    return a.indices.size() < b.indices.size();
  });
  return true;
}
