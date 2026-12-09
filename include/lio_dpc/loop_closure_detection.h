// Geometric candidate search and coarse-to-fine NDT verification.
#pragma once
#include <rclcpp/rclcpp.hpp>
#include "lio_dpc/common_lib.h"

namespace lio_dpc {
class LoopClosureDetection {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  void Init(const rclcpp::Node::SharedPtr& node);
  void Reset();
  bool Detect(const ChainSnapshot& snapshot, size_t current_id, LoopCandidate& loop);
  // Paper Eqs. (20)-(21): normalized elapsed time and NDT matching quality.
  static size_t Select(const LoopVector& loops, double time_weight);
 private:
  CloudPtr BuildSubmap(const ChainSnapshot& snapshot, size_t center_id) const;
  bool ComputeLoop(const ChainSnapshot& snapshot, LoopCandidate& loop) const;
  size_t min_id_ = 50;
  size_t skip_id_ = 5;
  size_t submap_frames_ = 10;
  double history_time_ = 30.0;
  double search_radius_ = 10.0;
  double delta_translation_ = 5.0;
  double delta_rotation_ = 0.5235987755982988;
  double ndt_score_threshold_ = 5.0;
  double fitness_threshold_ = 1.0;
  double maximum_height_difference_ = 3.0;
  std::vector<double> resolutions_{10.0, 5.0, 4.0, 3.0};
  bool have_last_loop_pose_ = false;
  Pose last_loop_pose_;
  uint64_t generation_ = 0;
};
}  // namespace lio_dpc
