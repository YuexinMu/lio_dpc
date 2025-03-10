//
// Created by myx on 2025/3/9.
//

#include "lio_base.h"
#include "faster_lio.h"
#include "common/common_lib.h"

#include <nav_msgs/Path.h>
#include <tf/transform_broadcaster.h>


void SetPosestamp(geometry_msgs::PoseStamped &msg, const faster_lio::SopSE3& pose) {
  msg.pose.position.x = pose.translation().x();
  msg.pose.position.y = pose.translation().y();
  msg.pose.position.z = pose.translation().z();
  msg.pose.orientation.x =pose.so3().unit_quaternion().x();
  msg.pose.orientation.y = pose.so3().unit_quaternion().y();
  msg.pose.orientation.z = pose.so3().unit_quaternion().z();
  msg.pose.orientation.w = pose.so3().unit_quaternion().w();
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "lio_bp_iekf");
    ros::NodeHandle nh;

    nav_msgs::Path path_;
    path_.header.stamp = ros::Time::now();
    path_.header.frame_id = "camera_init";

    ros::Publisher pub_path_;
    ros::Publisher pub_point_cloud_body_;
    pub_path_ = nh.advertise<nav_msgs::Path>("/path", 100000);
    pub_point_cloud_body_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_body", 100000);

    geometry_msgs::PoseStamped msg_body_pose_;


    auto lio_mapping = std::make_shared<faster_lio::FasterLio2>();
    lio_mapping->InitROS(nh);
//    lio_mapping->SetLIOProcessFunc([&](const faster_lio::LIOOutput & lio_output){
//      msg_body_pose_.header.frame_id = "camera_init";
//      msg_body_pose_.header.stamp = ros::Time().fromSec(lio_output.timestamp);
//      SetPosestamp(msg_body_pose_, lio_output.pose);
//
////      path_.poses.push_back(msg_body_pose_);
////      pub_path_.publish(path_);
//
////      sensor_msgs::PointCloud2 laserCloudmsg;
////      pcl::toROSMsg(*lio_output.scan_body, laserCloudmsg);
////      laserCloudmsg.header.stamp = ros::Time().fromSec(lio_output.timestamp);
////      laserCloudmsg.header.frame_id = "body";
////      pub_point_cloud_body_.publish(laserCloudmsg);
//
//
//      static tf::TransformBroadcaster br;
//      tf::Transform transform;
//      tf::Quaternion q;
//      transform.setOrigin(tf::Vector3(msg_body_pose_.pose.position.x,
//                                      msg_body_pose_.pose.position.y,
//                                      msg_body_pose_.pose.position.z));
//      q.setW(msg_body_pose_.pose.orientation.w);
//      q.setX(msg_body_pose_.pose.orientation.x);
//      q.setY(msg_body_pose_.pose.orientation.y);
//      q.setZ(msg_body_pose_.pose.orientation.z);
//      transform.setRotation(q);
//      br.sendTransform(tf::StampedTransform(transform, msg_body_pose_.header.stamp,
//                                            "camera_init", "body"));
//    });

    ros::AsyncSpinner spinner(32);
    spinner.start();

    ros::Rate rate(5000);
    while (ros::ok()) {

      lio_mapping->Run();
      rate.sleep();
    }

    spinner.stop();

  return 0;
}