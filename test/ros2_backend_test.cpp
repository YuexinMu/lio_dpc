#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include "lio_dpc/lio_dpc.h"
#include "lio_dpc/vis_utils.h"

namespace {
class FakeFrontend : public simple_lio::LioBase {
 public:
  bool Init(const rclcpp::Node::SharedPtr&) override { return true; }
  void Run() override {
    simple_lio::LIOOutput output;
    output.id = id_;
    output.timestamp = 1000.25 + id_;
    output.pose = Sophus::SE3d(Sophus::SO3d(), Eigen::Vector3d(id_, 0.0, 0.0));
    ++id_;
    if (lio_process_func_) lio_process_func_(output);
  }
  void Finish() override {}
 private:
  size_t id_ = 0;
};

class Ros2Backend : public ::testing::Test {
 protected:
  static void SetUpTestCase() { rclcpp::init(0, nullptr); }
  static void TearDownTestCase() { rclcpp::shutdown(); }
};

TEST_F(Ros2Backend, LateSubscriberReceivesPathWithConsistentFramesAndTimes) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("loop_closure.loop_closure_enable", false),
      rclcpp::Parameter("path_save_en", false), rclcpp::Parameter("publish.opt_path_period", 0.0),
      rclcpp::Parameter("common.world_frame", "test_world")});
  auto node = std::make_shared<rclcpp::Node>("backend_test", "/test_robot", options);
  lio_dpc::DPC mapping;
  ASSERT_TRUE(mapping.Init(node, std::make_shared<FakeFrontend>()));
  for (int i = 0; i < 3; ++i) mapping.Run();

  auto listener = std::make_shared<rclcpp::Node>("listener", "/test_robot");
  nav_msgs::msg::Path::ConstSharedPtr received;
  auto subscription = listener->create_subscription<nav_msgs::msg::Path>(
      "opt_path", rclcpp::QoS(1).transient_local(),
      [&](nav_msgs::msg::Path::ConstSharedPtr message) { received = message; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(listener);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!received && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(received);
  ASSERT_EQ(received->poses.size(), 3u);
  EXPECT_EQ(received->header.frame_id, "test_world");
  for (size_t i = 0; i < received->poses.size(); ++i) {
    const auto& pose = received->poses[i];
    EXPECT_EQ(pose.header.frame_id, received->header.frame_id);
    EXPECT_DOUBLE_EQ(rclcpp::Time(pose.header.stamp).seconds(), 1000.25 + i);
    EXPECT_DOUBLE_EQ(pose.pose.position.x, static_cast<double>(i));
    EXPECT_DOUBLE_EQ(pose.pose.orientation.w, 1.0);
  }
  mapping.Finish();
}

TEST_F(Ros2Backend, OptimizerCorrectsDriftAndKeepsAnchorFixed) {
  auto node = std::make_shared<rclcpp::Node>("optimizer_test");
  lio_dpc::PoseGraphOpt optimizer;
  optimizer.Init(node);
  lio_dpc::ChainSnapshot snapshot;
  for (size_t i = 0; i < 4; ++i) {
    lio_dpc::KeyFrameInfo frame;
    frame.id = i;
    frame.opti_pose = lio_dpc::Pose(Sophus::SO3d(), Eigen::Vector3d(1.1 * i, 0.0, 0.0));
    frame.relative_pose = lio_dpc::Pose(Sophus::SO3d(), Eigen::Vector3d(1.1, 0.0, 0.0));
    snapshot.frames.push_back(frame);
  }
  lio_dpc::LoopCandidate loop;
  loop.pre_id = 0;
  loop.cur_id = 3;
  loop.relative_pose = lio_dpc::Pose(Sophus::SO3d(), Eigen::Vector3d(3.0, 0.0, 0.0));
  lio_dpc::PoseVector corrected;
  ASSERT_TRUE(optimizer.Optimize(snapshot, loop, corrected));
  ASSERT_EQ(corrected.size(), 4u);
  EXPECT_NEAR(corrected.front().translation().norm(), 0.0, 1e-10);
  EXPECT_LT(std::abs(corrected.back().translation().x() - 3.0), 0.3);
  for (const auto& pose : corrected) EXPECT_TRUE(pose.matrix().allFinite());
}
}  // namespace
