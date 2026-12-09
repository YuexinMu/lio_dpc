#include <chrono>
#include <exception>
#include <glog/logging.h>
#include <rclcpp/rclcpp.hpp>
#include "lio_base.h"
#include "lio_dpc/lio_dpc.h"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  auto node = std::make_shared<rclcpp::Node>("lio_dpc");
  int result = 0;
  try {
    lio_dpc::DPC mapping;
    if (!mapping.Init(node, simple_lio::CreateLio())) {
      throw std::runtime_error("Failed to initialize lio_dpc");
    }
    auto processing_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto timer = node->create_wall_timer(std::chrono::microseconds(200),
        [&mapping]() { mapping.Run(); }, processing_group);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
    timer->cancel();
    mapping.Finish();
  } catch (const std::exception& error) {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  google::ShutdownGoogleLogging();
  return result;
}
