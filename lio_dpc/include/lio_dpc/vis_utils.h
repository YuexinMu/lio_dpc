#pragma once
#include <string>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include "lio_dpc/common_lib.h"

namespace lio_dpc {
inline geometry_msgs::PoseStamped PoseToMessage(const Pose& pose, double timestamp,
                                       const std::string& frame_id) {
  geometry_msgs::PoseStamped message;
  message.header.stamp.fromSec(timestamp);
  message.header.frame_id = frame_id;
  message.pose.position.x = pose.translation().x();
  message.pose.position.y = pose.translation().y();
  message.pose.position.z = pose.translation().z();
  const auto quaternion = pose.unit_quaternion();
  message.pose.orientation.x = quaternion.x();
  message.pose.orientation.y = quaternion.y();
  message.pose.orientation.z = quaternion.z();
  message.pose.orientation.w = quaternion.w();
  return message;
}

inline nav_msgs::Path ChainToPath(const ChainSnapshot& snapshot, const std::string& frame_id) {
  nav_msgs::Path path;
  path.header.frame_id = frame_id;
  path.poses.reserve(snapshot.frames.size());
  for (const auto& frame : snapshot.frames) {
    path.poses.push_back(PoseToMessage(frame.opti_pose, frame.timestamp, frame_id));
  }
  if (!path.poses.empty()) path.header.stamp = path.poses.back().header.stamp;
  return path;
}
}  // namespace lio_dpc
