#include "lio_dpc/loop_closure_detection.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/ndt.h>

namespace lio_dpc {
namespace {
CloudPtr VoxelCloud(const CloudConstPtr& cloud, double leaf) {
  CloudPtr output(new PointCloudType);
  pcl::VoxelGrid<PointType> filter;
  filter.setLeafSize(leaf, leaf, leaf);
  filter.setInputCloud(cloud);
  filter.filter(*output);
  return output;
}
}  // namespace

void LoopClosureDetection::Init(const rclcpp::Node::SharedPtr& node) {
  int min_id = 50, skip_id = 5, submap_frames = 10;
  min_id = simple_lio::Parameter(node, "loop_closure.min_id", min_id);
  skip_id = simple_lio::Parameter(node, "loop_closure.skip_id", skip_id);
  submap_frames = simple_lio::Parameter(node, "loop_closure.kf_num_submap", submap_frames);
  // These parameter names retain kfg_lio configuration compatibility.
  min_id = simple_lio::Parameter(node, "loop_closure.min_id_threshold", min_id);
  submap_frames = simple_lio::Parameter(node, "loop_closure.kf_num_sub_map", submap_frames);
  min_id_ = std::max(1, min_id);
  skip_id_ = std::max(1, skip_id);
  submap_frames_ = std::max(1, submap_frames);
  history_time_ = simple_lio::Parameter(node, "loop_closure.history_time_threshold", history_time_);
  search_radius_ = simple_lio::Parameter(node, "loop_closure.loop_closure_distance_threshold", search_radius_);
  search_radius_ = simple_lio::Parameter(node, "loop_closure.lp_dis_threshold", search_radius_);
  search_radius_ = simple_lio::Parameter(node, "loop_closure.lp_distance_threshold", search_radius_);
  delta_translation_ = simple_lio::Parameter(node, "loop_closure.lp_delta_trans", delta_translation_);
  double degree = 30.0;
  degree = simple_lio::Parameter(node, "loop_closure.lp_delta_degree", degree);
  delta_rotation_ = degree * M_PI / 180.0;
  ndt_score_threshold_ = simple_lio::Parameter(node, "loop_closure.lp_ndt_trans_score_threshold", ndt_score_threshold_);
  fitness_threshold_ = simple_lio::Parameter(node, "loop_closure.lp_ndt_fitness_score_threshold", fitness_threshold_);
  maximum_height_difference_ = simple_lio::Parameter(node, "loop_closure.max_height_difference", maximum_height_difference_);
  resolutions_ = simple_lio::Parameter(node, "loop_closure.ndt_resolutions", resolutions_);
  resolutions_.erase(std::remove_if(resolutions_.begin(), resolutions_.end(), [](double v) {
    return !std::isfinite(v) || v <= 0.0;
  }), resolutions_.end());
  if (resolutions_.empty()) resolutions_ = {10.0, 5.0, 4.0, 3.0};
}

void LoopClosureDetection::Reset() {
  have_last_loop_pose_ = false;
  last_loop_pose_ = Pose();
}

bool LoopClosureDetection::Detect(const ChainSnapshot& snapshot, size_t current_id, LoopCandidate& loop) {
  if (snapshot.generation != generation_) {
    Reset();
    generation_ = snapshot.generation;
  }
  if (snapshot.first_id != 0 || current_id >= snapshot.frames.size() || current_id < min_id_) return false;
  const auto& current = snapshot.frames[current_id];
  if (!current.scan_imu || current.scan_imu->empty()) return false;
  if (have_last_loop_pose_) {
    const Pose delta = last_loop_pose_.inverse() * current.ori_pose;
    if (delta.translation().norm() < delta_translation_ && delta.so3().log().norm() < delta_rotation_) return false;
  }
  double nearest = std::numeric_limits<double>::infinity();
  bool found = false;
  // Include frame zero; unsigned decrement must not underflow.
  for (size_t id = 0; id + min_id_ <= current_id; id += skip_id_) {
    const auto& previous = snapshot.frames[id];
    const double elapsed = current.timestamp - previous.timestamp;
    if (elapsed < history_time_ || !previous.scan_imu || previous.scan_imu->empty()) continue;
    const Eigen::Vector3d delta = current.opti_pose.translation() - previous.opti_pose.translation();
    const double distance = delta.head<2>().norm();
    if (distance > search_radius_ || std::abs(delta.z()) > maximum_height_difference_ || distance >= nearest) continue;
    nearest = distance;
    loop.generation = snapshot.generation;
    loop.pre_id = id;
    loop.cur_id = current_id;
    loop.pre_timestamp = previous.timestamp;
    loop.cur_timestamp = current.timestamp;
    loop.distance = distance;
    found = true;
  }
  if (!found || !ComputeLoop(snapshot, loop)) return false;
  last_loop_pose_ = current.ori_pose;
  have_last_loop_pose_ = true;
  return true;
}

CloudPtr LoopClosureDetection::BuildSubmap(const ChainSnapshot& snapshot, size_t center_id) const {
  CloudPtr submap(new PointCloudType);
  const auto& center = snapshot.frames.at(center_id);
  const size_t begin = center_id > submap_frames_ ? center_id - submap_frames_ : 0;
  const size_t end = std::min(snapshot.frames.size(), center_id + submap_frames_ + 1);
  const Pose world_to_center = center.opti_pose.inverse();
  for (size_t i = begin; i < end; ++i) {
    const auto& frame = snapshot.frames[i];
    if (!frame.scan_imu) continue;
    PointCloudType cloud;
    // Every stored scan is body-local, so old optimization corrections cannot
    // leave a mixture of filter-world and corrected-world points in the target.
    pcl::transformPointCloud(*frame.scan_imu, cloud,
                            (world_to_center * frame.opti_pose).matrix().cast<float>());
    *submap += cloud;
  }
  return submap;
}

bool LoopClosureDetection::ComputeLoop(const ChainSnapshot& snapshot, LoopCandidate& loop) const {
  const auto& current = snapshot.frames[loop.cur_id];
  const auto& previous = snapshot.frames[loop.pre_id];
  const CloudPtr target = BuildSubmap(snapshot, loop.pre_id);
  if (target->size() < 20 || current.scan_imu->size() < 20) return false;
  Eigen::Matrix4f transform = (previous.opti_pose.inverse() * current.opti_pose).matrix().cast<float>();
  pcl::NormalDistributionsTransform<PointType, PointType> ndt;
  ndt.setTransformationEpsilon(0.05);
  ndt.setMaximumIterations(40);
  PointCloudType aligned;
  for (const double resolution : resolutions_) {
    CloudPtr coarse_target = VoxelCloud(target, resolution * 0.1);
    CloudPtr coarse_source = VoxelCloud(current.scan_imu, resolution * 0.1);
    if (coarse_target->size() < 20 || coarse_source->size() < 20) return false;
    ndt.setResolution(resolution);
    ndt.setStepSize(resolution * 0.1);
    ndt.setInputTarget(coarse_target);
    ndt.setInputSource(coarse_source);
    ndt.align(aligned, transform);
    transform = ndt.getFinalTransformation();
    if (!transform.allFinite()) return false;
  }
  loop.ndt_score = ndt.getTransformationProbability();
  loop.fitness_score = ndt.getFitnessScore();
  if (!ndt.hasConverged() || !std::isfinite(loop.ndt_score) || !std::isfinite(loop.fitness_score) ||
      loop.ndt_score < ndt_score_threshold_ || loop.fitness_score > fitness_threshold_) return false;
  Eigen::Quaterniond q(transform.block<3, 3>(0, 0).cast<double>());
  q.normalize();
  loop.relative_pose = Pose(q, transform.block<3, 1>(0, 3).cast<double>());
  return true;
}

size_t LoopClosureDetection::Select(const LoopVector& loops, double time_weight) {
  if (loops.empty()) return 0;
  const double k = std::isfinite(time_weight) ? std::max(0.0, std::min(1.0, time_weight)) : 0.5;
  double total_time = 0.0, total_score = 0.0;
  const auto elapsed = [](const LoopCandidate& loop) {
    const double dt = loop.cur_timestamp - loop.pre_timestamp;
    return std::isfinite(dt) ? std::max(0.0, dt) : 0.0;
  };
  for (const auto& loop : loops) {
    total_time += elapsed(loop);
    if (std::isfinite(loop.ndt_score)) total_score += std::max(0.0, loop.ndt_score);
  }
  size_t best_index = 0;
  double best_weight = -1.0;
  for (size_t i = 0; i < loops.size(); ++i) {
    const double dt = elapsed(loops[i]);
    const double score = std::isfinite(loops[i].ndt_score) ? std::max(0.0, loops[i].ndt_score) : 0.0;
    const double weight = k * (total_time > 0.0 ? dt / total_time : 0.0) +
                          (1.0 - k) * (total_score > 0.0 ? score / total_score : 0.0);
    if (weight > best_weight) {
      best_weight = weight;
      best_index = i;
    }
  }
  return best_index;
}

}  // namespace lio_dpc
