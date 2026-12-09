// LIO-DPC: filtering frontend, dynamic pose chain and asynchronous local graphs.
#pragma once
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <atomic>
#include <string>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "lio_base.h"
#include "lio_dpc/dynamic_pose_chain.h"
#include "lio_dpc/loop_closure_detection.h"
#include "lio_dpc/pose_graph_opt.h"

namespace lio_dpc {
class DPC {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  ~DPC();
  bool Init(const rclcpp::Node::SharedPtr& node, std::shared_ptr<simple_lio::LioBase> frontend);
  void Run();
  void Finish();
 private:
  struct LoopRequest { uint64_t generation; size_t id; };
  struct RuntimeEntry { double timestamp; std::string stage; double milliseconds; };
  void ProcessLIO(const LIOOutput& output);
  void LoopWorker();
  void GraphWorker();
  void PublishPath();
  void PublishLoops();
  void SaveTrajectory();
  void RecordRuntime(double timestamp, const std::string& stage, double milliseconds);
  std::shared_ptr<simple_lio::LioBase> frontend_;
  DynamicPoseChain chain_;
  LoopClosureDetection loop_detector_;
  PoseGraphOpt graph_optimizer_;
  std::thread loop_thread_, graph_thread_;
  std::mutex loop_mutex_, graph_mutex_, output_mutex_, runtime_mutex_, publish_mutex_;
  std::condition_variable loop_cv_, graph_cv_;
  std::deque<LoopRequest> loop_requests_;
  LoopVector pending_loops_, accepted_loops_;
  bool stopping_ = false;
  bool detector_finished_ = false;
  std::atomic<bool> initialized_{false};
  std::atomic<bool> finished_{false};
  bool loop_enabled_ = true;
  bool sparse_enabled_ = true;
  bool save_trajectory_ = true;
  double sparse_time_weight_ = 0.5;
  double keyframe_translation_ = 1.0;
  double keyframe_rotation_ = 0.17453292519943295;
  double path_publish_period_ = 1.0;
  std::string world_frame_id_ = "camera_init";
  std::string imu_frame_id_ = "body";
  std::string log_dir_;
  std::string dataset_ = "default";
  bool have_output_ = false;
  bool have_keyframe_ = false;
  size_t last_scan_id_ = 0;
  double last_timestamp_ = 0.0;
  double last_path_publish_ = -1.0;
  Pose last_keyframe_pose_;
  nav_msgs::msg::Path original_path_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr loops_publisher_;
  std::vector<RuntimeEntry> runtime_entries_;
};
}  // namespace lio_dpc
