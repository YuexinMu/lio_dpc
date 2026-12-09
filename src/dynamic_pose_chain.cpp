#include "lio_dpc/dynamic_pose_chain.h"
#include <stdexcept>
#include <cmath>

namespace lio_dpc {

size_t DynamicPoseChain::Append(const LIOOutput& output) {
  if (!std::isfinite(output.timestamp) || !output.pose.matrix().allFinite()) {
    throw std::invalid_argument("Non-finite LIO output");
  }
  KeyFrameInfo frame;
  frame.scan_id = output.id;
  frame.timestamp = output.timestamp;
  frame.ori_pose = output.pose;
  // Detach from the frontend's mutable scratch cloud before sharing with workers.
  if (output.scan_imu) frame.scan_imu.reset(new PointCloudType(*output.scan_imu));
  std::lock_guard<std::mutex> lock(mutex_);
  frame.id = frames_.size();
  if (frames_.empty()) {
    frame.opti_pose = output.pose;
    frame.relative_pose = Pose();
  } else {
    if (output.timestamp <= frames_.back().timestamp) {
      throw std::invalid_argument("Keyframe timestamps must increase");
    }
    frame.relative_pose = frames_.back().ori_pose.inverse() * output.pose;
    frame.opti_pose = frames_.back().opti_pose * frame.relative_pose;
  }
  frames_.push_back(frame);
  return frame.id;
}

void DynamicPoseChain::Reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  frames_.clear();
  ++generation_;
  ++revision_;
}

size_t DynamicPoseChain::Size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return frames_.size();
}

uint64_t DynamicPoseChain::Generation() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return generation_;
}

ChainSnapshot DynamicPoseChain::Snapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  ChainSnapshot snapshot;
  snapshot.generation = generation_;
  snapshot.revision = revision_;
  snapshot.frames = frames_;
  return snapshot;
}

bool DynamicPoseChain::SnapshotRange(size_t first, size_t last, ChainSnapshot& snapshot) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (first > last || last >= frames_.size()) return false;
  snapshot.generation = generation_;
  snapshot.revision = revision_;
  snapshot.first_id = first;
  snapshot.frames.assign(frames_.begin() + first, frames_.begin() + last + 1);
  return true;
}

bool DynamicPoseChain::ApplyOptimization(const ChainSnapshot& snapshot, const PoseVector& poses) {
  if (poses.size() != snapshot.frames.size() || poses.size() < 2) return false;
  for (const auto& pose : poses) if (!pose.matrix().allFinite()) return false;
  const size_t first = snapshot.first_id;
  const size_t last = first + poses.size() - 1;
  // The first graph vertex is the fixed anchor. Reject a result that moves it.
  if ((snapshot.frames.front().opti_pose.inverse() * poses.front()).log().norm() > 1e-6) return false;
  PoseVector relative_poses;
  relative_poses.reserve(poses.size() - 1);
  for (size_t i = 1; i < poses.size(); ++i) relative_poses.push_back(poses[i - 1].inverse() * poses[i]);

  std::lock_guard<std::mutex> lock(mutex_);
  if (snapshot.generation != generation_ || snapshot.revision != revision_ || last >= frames_.size()) return false;
  for (size_t i = first + 1; i <= last; ++i) {
    frames_[i].relative_pose = relative_poses[i - first - 1];
    frames_[i].opti_pose = poses[i - first];
  }
  // Preserve all edges outside the optimized interval, including last -> last+1.
  for (size_t i = last + 1; i < frames_.size(); ++i) {
    frames_[i].opti_pose = frames_[i - 1].opti_pose * frames_[i].relative_pose;
  }
  ++revision_;
  return true;
}

Pose DynamicPoseChain::CorrectPose(const Pose& filter_pose) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (frames_.empty()) return filter_pose;
  return frames_.back().opti_pose * frames_.back().ori_pose.inverse() * filter_pose;
}

}  // namespace lio_dpc
