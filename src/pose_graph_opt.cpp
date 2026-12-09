// The two graph factors below follow kfg_lio's VertexPose / EdgeRelativeMotion.
#include "lio_dpc/pose_graph_opt.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <g2o/core/base_binary_edge.h>
#include <g2o/core/base_vertex.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/cholmod/linear_solver_cholmod.h>
#include <g2o/stuff/misc.h>

namespace lio_dpc {
namespace {
class VertexPose : public g2o::BaseVertex<6, Pose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
  void setToOriginImpl() override { _estimate = Pose(); }
  void oplusImpl(const double* update) override {
    // Vertex increments retain kfg_lio's [rotation, translation] convention.
    _estimate.so3() = _estimate.so3() * Sophus::SO3d::exp(Eigen::Map<const Eigen::Vector3d>(update));
    _estimate.translation() += Eigen::Map<const Eigen::Vector3d>(update + 3);
    updateCache();
  }
};

class EdgeRelativeMotion : public g2o::BaseBinaryEdge<6, Pose, VertexPose, VertexPose> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }
  void computeError() override {
    const auto* previous = static_cast<const VertexPose*>(_vertices[0]);
    const auto* current = static_cast<const VertexPose*>(_vertices[1]);
    // Sophus::SE3::log is [translation, rotation], independent of vertex update order.
    _error = (_measurement.inverse() * previous->estimate().inverse() * current->estimate()).log();
  }
};

Eigen::Matrix<double, 6, 6> Information(double position_noise, double angle_noise) {
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
  information.topLeftCorner<3, 3>().setIdentity();
  information.topLeftCorner<3, 3>() /= position_noise * position_noise;
  information.bottomRightCorner<3, 3>().setIdentity();
  information.bottomRightCorner<3, 3>() /= angle_noise * angle_noise;
  return information;
}
}  // namespace

void PoseGraphOpt::Init(const rclcpp::Node::SharedPtr& node) {
  iterations_ = simple_lio::Parameter(node, "loop_closure.graph_iter_num", iterations_);
  lidar_position_noise_ = simple_lio::Parameter(node, "loop_closure.lidar_pose_noise", 0.01);
  loop_position_noise_ = simple_lio::Parameter(node, "loop_closure.lp_pose_noise", 0.01);
  double lidar_degree = 0.1, loop_degree = 0.05;
  lidar_degree = simple_lio::Parameter(node, "loop_closure.lidar_angle_noise", lidar_degree);
  loop_degree = simple_lio::Parameter(node, "loop_closure.lp_angle_noise", loop_degree);
  lidar_angle_noise_ = lidar_degree * M_PI / 180.0;
  loop_angle_noise_ = loop_degree * M_PI / 180.0;
  robust_delta_ = simple_lio::Parameter(node, "loop_closure.lp_robust_kernel_threshold", 4.4);
  iterations_ = std::max(1, iterations_);
  lidar_position_noise_ = std::max(1e-6, lidar_position_noise_);
  loop_position_noise_ = std::max(1e-6, loop_position_noise_);
  lidar_angle_noise_ = std::max(1e-6, lidar_angle_noise_);
  loop_angle_noise_ = std::max(1e-6, loop_angle_noise_);
  robust_delta_ = std::max(1e-6, robust_delta_);
}

bool PoseGraphOpt::Optimize(const ChainSnapshot& snapshot, const LoopCandidate& loop,
                            PoseVector& optimized_poses) const {
  optimized_poses.clear();
  const size_t count = snapshot.frames.size();
  if (count < 2 || count > static_cast<size_t>(std::numeric_limits<int>::max()) ||
      snapshot.generation != loop.generation || loop.pre_id != snapshot.first_id ||
      loop.cur_id != snapshot.first_id + count - 1 || !loop.relative_pose.matrix().allFinite()) return false;
  g2o::SparseOptimizer optimizer;
  using BlockSolverType = g2o::BlockSolverX;
  using LinearSolverType = g2o::LinearSolverCholmod<BlockSolverType::PoseMatrixType>;
  optimizer.setAlgorithm(new g2o::OptimizationAlgorithmLevenberg(
      g2o::make_unique<BlockSolverType>(g2o::make_unique<LinearSolverType>())));
  optimizer.setVerbose(false);
  std::vector<VertexPose*> vertices;
  vertices.reserve(count);
  const Pose anchor = snapshot.frames.front().opti_pose;
  const Pose anchor_inverse = anchor.inverse();
  for (size_t i = 0; i < count; ++i) {
    if (!snapshot.frames[i].opti_pose.matrix().allFinite()) return false;
    auto* vertex = new VertexPose;
    vertex->setId(static_cast<int>(i));
    vertex->setEstimate(anchor_inverse * snapshot.frames[i].opti_pose);
    vertex->setFixed(i == 0);
    optimizer.addVertex(vertex);
    vertices.push_back(vertex);
  }
  for (size_t i = 1; i < count; ++i) {
    auto* edge = new EdgeRelativeMotion;
    edge->setVertex(0, vertices[i - 1]);
    edge->setVertex(1, vertices[i]);
    edge->setMeasurement(snapshot.frames[i].relative_pose);
    edge->setInformation(Information(lidar_position_noise_, lidar_angle_noise_));
    optimizer.addEdge(edge);
  }
  auto* loop_edge = new EdgeRelativeMotion;
  loop_edge->setVertex(0, vertices.front());
  loop_edge->setVertex(1, vertices.back());
  loop_edge->setMeasurement(loop.relative_pose);
  loop_edge->setInformation(Information(loop_position_noise_, loop_angle_noise_));
  auto* kernel = new g2o::RobustKernelCauchy;
  kernel->setDelta(robust_delta_);
  loop_edge->setRobustKernel(kernel);
  optimizer.addEdge(loop_edge);
  if (!optimizer.initializeOptimization() || optimizer.optimize(iterations_) <= 0) return false;
  optimized_poses.reserve(count);
  for (const auto* vertex : vertices) {
    Pose optimized = anchor * vertex->estimate();
    if (!optimized.matrix().allFinite()) { optimized_poses.clear(); return false; }
    optimized_poses.push_back(optimized);
  }
  return true;
}
}  // namespace lio_dpc
