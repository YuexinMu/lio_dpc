// LIO-DPC: filtering frontend and asynchronous dynamic pose chain backend.
#include <glog/logging.h>
#include <ros/ros.h>
#include <memory>
#include "lio_base.h"
#include "lio_dpc/lio_dpc.h"

int main(int argc, char** argv) {
  ros::init(argc, argv, "lio_dpc");
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  ros::NodeHandle nh;
  lio_dpc::DPC mapping;
  auto frontend = simple_lio::CreateLio();
  if (!mapping.Init(nh, frontend)) {
    ROS_ERROR("Failed to initialize LIO-DPC");
    return 1;
  }
  ros::AsyncSpinner spinner(4);
  spinner.start();
  ros::WallRate rate(5000);
  while (ros::ok()) {
    mapping.Run();
    rate.sleep();
  }
  spinner.stop();
  mapping.Finish();
  google::ShutdownGoogleLogging();
  return 0;
}
