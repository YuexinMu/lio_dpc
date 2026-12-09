// Relative-pose chain shared by filtering, loop detection and graph optimization.
#pragma once
#include <mutex>
#include "lio_dpc/common_lib.h"

namespace lio_dpc {
class DynamicPoseChain {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  // Append always creates one keyframe; keyframe selection belongs to the controller.
  size_t Append(const LIOOutput& output);
  void Reset();
  size_t Size() const;
  uint64_t Generation() const;
  ChainSnapshot Snapshot() const;
  bool SnapshotRange(size_t first, size_t last, ChainSnapshot& snapshot) const;
  // Result poses use the same world coordinates as the supplied snapshot.
  // Appends after the snapshot are allowed; stale generation/revision is rejected.
  bool ApplyOptimization(const ChainSnapshot& snapshot, const PoseVector& poses);
  Pose CorrectPose(const Pose& filter_pose) const;
 private:
  mutable std::mutex mutex_;
  KeyFrameVector frames_;
  uint64_t generation_ = 0;
  uint64_t revision_ = 0;
};
}  // namespace lio_dpc
