// Keyframes, chain snapshots and loop constraints for the DPC backend.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <sophus/se3.hpp>
#include "lio_base.h"

namespace lio_dpc {

using PointType = pcl::PointXYZINormal;
using PointCloudType = pcl::PointCloud<PointType>;
using CloudPtr = PointCloudType::Ptr;
using CloudConstPtr = PointCloudType::ConstPtr;
using Pose = Sophus::SE3d;

using LIOOutput = simple_lio::LIOOutput;

struct KeyFrameInfo {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  size_t id = 0;
  size_t scan_id = 0;
  double timestamp = 0.0;
  Pose ori_pose;
  Pose opti_pose;
  // T_(i-1,i): right-multiply the preceding optimized pose to obtain this pose.
  Pose relative_pose;
  // Immutable, undistorted cloud in this keyframe's IMU/body coordinates.
  CloudConstPtr scan_imu;
};
using KeyFrameVector = std::vector<KeyFrameInfo, Eigen::aligned_allocator<KeyFrameInfo>>;
using PoseVector = std::vector<Pose, Eigen::aligned_allocator<Pose>>;

struct ChainSnapshot {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  uint64_t generation = 0;
  uint64_t revision = 0;
  size_t first_id = 0;
  KeyFrameVector frames;
};

struct LoopCandidate {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  uint64_t generation = 0;
  size_t pre_id = 0;
  size_t cur_id = 0;
  double pre_timestamp = 0.0;
  double cur_timestamp = 0.0;
  double distance = 0.0;
  double ndt_score = 0.0;
  double fitness_score = 0.0;
  // Current body frame to the historical body frame: T_pre^-1 * T_cur.
  Pose relative_pose;
};
using LoopVector = std::vector<LoopCandidate, Eigen::aligned_allocator<LoopCandidate>>;

}  // namespace lio_dpc
