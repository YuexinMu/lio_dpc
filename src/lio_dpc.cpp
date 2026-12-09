#include "lio_dpc/lio_dpc.h"
#include "lio_dpc/vis_utils.h"
#include <algorithm>
#include <chrono>
#include <cmath>

namespace lio_dpc {
namespace {
using Clock = std::chrono::steady_clock;
double Milliseconds(const Clock::time_point& start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}
}  // namespace

DPC::~DPC() { Finish(); }

bool DPC::Init(const rclcpp::Node::SharedPtr& node, std::shared_ptr<simple_lio::LioBase> frontend) {
  if (initialized_ || !frontend || !node) return false;
  node_ = node;
  world_frame_id_ = simple_lio::Parameter(node, "common.world_frame", world_frame_id_);
  imu_frame_id_ = simple_lio::Parameter(node, "common.imu_frame", imu_frame_id_);
  world_frame_id_ = simple_lio::Parameter(node, "publish.tf_world_frame", world_frame_id_);
  imu_frame_id_ = simple_lio::Parameter(node, "publish.tf_imu_frame", imu_frame_id_);
  dataset_ = simple_lio::Parameter(node, "common.dataset", dataset_);
  log_dir_ = simple_lio::Parameter(node, "common.log_dir", std::string("log"));
  save_trajectory_ = simple_lio::Parameter(node, "common.save_trajectory", save_trajectory_);
  save_trajectory_ = simple_lio::Parameter(node, "path_save_en", save_trajectory_);
  loop_enabled_ = simple_lio::Parameter(node, "loop_closure.loop_closure_enable", loop_enabled_);
  sparse_enabled_ = simple_lio::Parameter(node, "loop_closure.loop_sparse_enable", sparse_enabled_);
  sparse_time_weight_ = simple_lio::Parameter(node, "loop_closure.sparse_time_weight", sparse_time_weight_);
  keyframe_translation_ = simple_lio::Parameter(node, "keyframe.delta_translation", keyframe_translation_);
  double keyframe_degree = 10.0;
  keyframe_degree = simple_lio::Parameter(node, "keyframe.delta_degree", keyframe_degree);
  keyframe_rotation_ = std::max(0.0, keyframe_degree) * M_PI / 180.0;
  keyframe_translation_ = std::max(0.0, keyframe_translation_);
  sparse_time_weight_ = std::isfinite(sparse_time_weight_) ? std::max(0.0, std::min(1.0, sparse_time_weight_)) : 0.5;
  path_publish_period_ = simple_lio::Parameter(node, "publish.opt_path_period", path_publish_period_);
  path_publish_period_ = std::max(0.0, path_publish_period_);
  if (dataset_.empty()) dataset_ = "default";
  // A dataset is a name below log_dir, never an absolute path or parent traversal.
  if (dataset_ == "." || dataset_ == ".." || dataset_.find('/') != std::string::npos ||
      dataset_.find('\\') != std::string::npos) {
    RCLCPP_ERROR(node_->get_logger(), "common/dataset must be a directory name");
    return false;
  }
  loop_detector_.Init(node);
  graph_optimizer_.Init(node);
  path_publisher_ = node->create_publisher<nav_msgs::msg::Path>("opt_path", rclcpp::QoS(1).transient_local());
  odometry_publisher_ = node->create_publisher<nav_msgs::msg::Odometry>("opt_odometry", 20);
  loops_publisher_ = node->create_publisher<visualization_msgs::msg::MarkerArray>("loop_closure", rclcpp::QoS(1).transient_local());
  original_path_.header.frame_id = world_frame_id_;
  frontend_ = std::move(frontend);
  frontend_->SetLIOProcessFunc([this](const LIOOutput& output) { ProcessLIO(output); });
  if (!frontend_->Init(node)) {
    frontend_->SetLIOProcessFunc({});
    frontend_.reset();
    return false;
  }
  finished_ = false;
  initialized_ = true;
  if (loop_enabled_) {
    loop_thread_ = std::thread(&DPC::LoopWorker, this);
    graph_thread_ = std::thread(&DPC::GraphWorker, this);
  }
  RCLCPP_INFO_STREAM(node_->get_logger(), "LIO-DPC: keyframes " << keyframe_translation_ << " m / " << keyframe_degree
                  << " deg; loop closure " << (loop_enabled_ ? "on" : "off")
                  << "; sparse selection " << (sparse_enabled_ ? "on" : "off"));
  return true;
}

void DPC::Run() {
  if (!initialized_ || finished_) return;
  const double previous_timestamp = last_timestamp_;
  const auto start = Clock::now();
  frontend_->Run();
  if (have_output_ && last_timestamp_ != previous_timestamp) {
    RecordRuntime(last_timestamp_, "lio", Milliseconds(start));
  }
}

void DPC::ProcessLIO(const LIOOutput& output) {
  if (finished_ || !std::isfinite(output.timestamp) || !output.pose.matrix().allFinite()) return;
  std::lock_guard<std::mutex> lock(output_mutex_);
  if (have_output_ && (output.timestamp < last_timestamp_ || output.id < last_scan_id_)) {
    chain_.Reset();
    {
      std::lock_guard<std::mutex> queue_lock(loop_mutex_);
      loop_requests_.clear();
    }
    {
      std::lock_guard<std::mutex> queue_lock(graph_mutex_);
      pending_loops_.clear();
      accepted_loops_.clear();
    }
    {
      std::lock_guard<std::mutex> runtime_lock(runtime_mutex_);
      runtime_entries_.clear();
    }
    original_path_.poses.clear();
    have_keyframe_ = false;
    have_output_ = false;
    last_path_publish_ = -1.0;
    RCLCPP_WARN(node_->get_logger(), "LIO timestamp/frame ID reset: cleared the chain and invalidated previous graph jobs");
  }
  if (have_output_ && output.timestamp <= last_timestamp_) return;
  last_timestamp_ = output.timestamp;
  last_scan_id_ = output.id;
  have_output_ = true;
  original_path_.poses.push_back(PoseToMessage(output.pose, output.timestamp, world_frame_id_));
  original_path_.header.stamp = original_path_.poses.back().header.stamp;

  const Pose delta = last_keyframe_pose_.inverse() * output.pose;
  const bool is_keyframe = !have_keyframe_ || delta.translation().norm() >= keyframe_translation_ ||
                           delta.so3().log().norm() >= keyframe_rotation_;
  if (is_keyframe) {
    const size_t id = chain_.Append(output);
    last_keyframe_pose_ = output.pose;
    have_keyframe_ = true;
    if (loop_enabled_) {
      std::lock_guard<std::mutex> queue_lock(loop_mutex_);
      loop_requests_.push_back({chain_.Generation(), id});
      loop_cv_.notify_one();
    }
  }
  // Filtering continues in its original map. DPC corrects its output using the
  // latest optimized keyframe; it never writes into the live ESKF or local map.
  const Pose corrected = chain_.CorrectPose(output.pose);
  const auto message = PoseToMessage(corrected, output.timestamp, world_frame_id_);
  nav_msgs::msg::Odometry odometry;
  odometry.header = message.header;
  odometry.child_frame_id = imu_frame_id_;
  odometry.pose.pose = message.pose;
  odometry_publisher_->publish(odometry);
  if (last_path_publish_ < 0.0 || output.timestamp - last_path_publish_ >= path_publish_period_) {
    PublishPath();
    last_path_publish_ = output.timestamp;
  }
}

void DPC::LoopWorker() {
  while (true) {
    LoopRequest request;
    {
      std::unique_lock<std::mutex> lock(loop_mutex_);
      loop_cv_.wait(lock, [this] { return stopping_ || !loop_requests_.empty(); });
      if (loop_requests_.empty() && stopping_) break;
      request = loop_requests_.front();
      loop_requests_.pop_front();
    }
    const ChainSnapshot snapshot = chain_.Snapshot();
    if (request.generation != snapshot.generation || request.id >= snapshot.frames.size()) continue;
    // The requested scan was the newest scan at enqueue time. Avoid using future
    // scans from the processing backlog to build its historical target submap.
    ChainSnapshot detection_snapshot = snapshot;
    detection_snapshot.frames.resize(request.id + 1);
    LoopCandidate loop;
    const auto start = Clock::now();
    try {
      if (loop_detector_.Detect(detection_snapshot, request.id, loop) &&
          loop.generation == chain_.Generation()) {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        pending_loops_.push_back(loop);
        graph_cv_.notify_one();
        RCLCPP_INFO_STREAM(node_->get_logger(), "LIO-DPC loop " << loop.pre_id << " -> " << loop.cur_id
                        << ", NDT score " << loop.ndt_score << ", fitness " << loop.fitness_score);
      }
      if (snapshot.generation == chain_.Generation()) {
        RecordRuntime(snapshot.frames[request.id].timestamp, "loop_detection", Milliseconds(start));
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR_STREAM(node_->get_logger(), "Loop detection failed: " << error.what());
    }
  }
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    detector_finished_ = true;
  }
  graph_cv_.notify_all();
}

void DPC::GraphWorker() {
  while (true) {
    LoopCandidate loop;
    {
      std::unique_lock<std::mutex> lock(graph_mutex_);
      graph_cv_.wait(lock, [this] { return detector_finished_ || !pending_loops_.empty(); });
      if (pending_loops_.empty() && detector_finished_) break;
      if (sparse_enabled_) {
        const size_t selected = LoopClosureDetection::Select(pending_loops_, sparse_time_weight_);
        loop = pending_loops_[selected];
        pending_loops_.clear();
      } else {
        loop = pending_loops_.front();
        pending_loops_.erase(pending_loops_.begin());
      }
    }
    ChainSnapshot snapshot;
    if (!chain_.SnapshotRange(loop.pre_id, loop.cur_id, snapshot) ||
        loop.generation != snapshot.generation) continue;
    PoseVector optimized;
    const auto start = Clock::now();
    try {
      // NDT and g2o execute without the chain/output mutex. Appends proceed while
      // this local graph solves; commit also propagates newly appended frames.
      if (graph_optimizer_.Optimize(snapshot, loop, optimized) && chain_.ApplyOptimization(snapshot, optimized)) {
        {
          std::lock_guard<std::mutex> lock(graph_mutex_);
          accepted_loops_.push_back(loop);
        }
        RecordRuntime(loop.cur_timestamp, "graph_optimization", Milliseconds(start));
        PublishPath();
        PublishLoops();
        RCLCPP_INFO_STREAM(node_->get_logger(), "LIO-DPC optimized keyframes [" << loop.pre_id << ", " << loop.cur_id << "]");
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR_STREAM(node_->get_logger(), "Local graph optimization failed: " << error.what());
    }
  }
}

void DPC::PublishPath() {
  if (!rclcpp::ok(node_->get_node_base_interface()->get_context())) return;
  std::lock_guard<std::mutex> lock(publish_mutex_);
  path_publisher_->publish(ChainToPath(chain_.Snapshot(), world_frame_id_));
}

void DPC::PublishLoops() {
  if (!rclcpp::ok(node_->get_node_base_interface()->get_context())) return;
  LoopVector loops;
  {
    std::lock_guard<std::mutex> lock(graph_mutex_);
    loops = accepted_loops_;
  }
  const ChainSnapshot snapshot = chain_.Snapshot();
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = world_frame_id_;
  if (!snapshot.frames.empty()) marker.header.stamp = simple_lio::TimeFromSeconds(snapshot.frames.back().timestamp);
  marker.ns = "lio_dpc_loops";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.15;
  marker.color.r = 1.0;
  marker.color.g = 0.35;
  marker.color.a = 1.0;
  for (const auto& loop : loops) {
    if (loop.generation != snapshot.generation || loop.cur_id >= snapshot.frames.size()) continue;
    for (const size_t id : {loop.pre_id, loop.cur_id}) {
      const auto& position = snapshot.frames[id].opti_pose.translation();
      geometry_msgs::msg::Point point;
      point.x = position.x(); point.y = position.y(); point.z = position.z();
      marker.points.push_back(point);
    }
  }
  markers.markers.push_back(marker);
  loops_publisher_->publish(markers);
}

void DPC::RecordRuntime(double timestamp, const std::string& stage, double milliseconds) {
  if (!save_trajectory_) return;
  std::lock_guard<std::mutex> lock(runtime_mutex_);
  runtime_entries_.push_back({timestamp, stage, milliseconds});
}

void DPC::Finish() {
  if (!initialized_ || finished_.exchange(true)) return;
  frontend_->SetLIOProcessFunc({});
  frontend_->Finish();
  {
    std::lock_guard<std::mutex> lock(loop_mutex_);
    stopping_ = true;
  }
  loop_cv_.notify_all();
  // The detector drains its queue first; the optimizer then drains the final
  // verified loops. Save only after both workers have committed their results.
  if (loop_thread_.joinable()) loop_thread_.join();
  if (graph_thread_.joinable()) graph_thread_.join();
  PublishPath();
  PublishLoops();
  SaveTrajectory();
}

}  // namespace lio_dpc
