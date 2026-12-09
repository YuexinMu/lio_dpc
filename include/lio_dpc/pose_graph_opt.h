// A temporary graph over one loop interval; no persistent global graph is retained.
#pragma once
#include <ros/ros.h>
#include "lio_dpc/common_lib.h"

namespace lio_dpc {
class PoseGraphOpt {
 public:
  void Init(ros::NodeHandle& nh);
  bool Optimize(const ChainSnapshot& snapshot, const LoopCandidate& loop,
                PoseVector& optimized_poses) const;
 private:
  int iterations_ = 50;
  double lidar_position_noise_ = 0.1;
  double lidar_angle_noise_ = 0.0174532925199433;
  double loop_position_noise_ = 0.1;
  double loop_angle_noise_ = 0.0174532925199433;
  double robust_delta_ = 5.0;
};
}  // namespace lio_dpc
