//
// Created by myx on 2025/3/9.
//

#include "lio_base.h"
#include "faster_lio3.h"
#include "common/common_lib.h"

#include <nav_msgs/Path.h>
#include <tf/transform_broadcaster.h>


int main(int argc, char **argv) {
    ros::init(argc, argv, "lio_bp_iekf");
    ros::NodeHandle nh;

    std::string imu_frame, init_frame;
    imu_frame = "body";
    init_frame = "camera_init";


    nav_msgs::Path path_;
    nav_msgs::Odometry odometry_;

    path_.header.stamp = ros::Time::now();
    path_.header.frame_id = init_frame;
    odometry_.header.frame_id = init_frame;
    odometry_.child_frame_id = imu_frame;

    ros::Publisher pub_laser_cloud_world_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100000);
    ros::Publisher pub_laser_cloud_body_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_body", 100000);
    ros::Publisher pub_odom_ = nh.advertise<nav_msgs::Odometry>("/Odometry", 100);
    ros::Publisher pub_path_ = nh.advertise<nav_msgs::Path>("/path", 100);

    geometry_msgs::PoseStamped msg_body_pose_;

    auto lio_mapping = std::make_shared<faster_lio::FasterLio3>();
    lio_mapping->Init(nh);
    lio_mapping->SetLIOProcessFunc([&](const faster_lio::LIOOutput & lio_output){
      ROS_INFO_STREAM("Into lio process function");
//      msg_body_pose_.header.frame_id = "camera_init";
//      msg_body_pose_.header.stamp = ros::Time().fromSec(lio_output.timestamp);
//      SetPosestamp(msg_body_pose_, lio_output.pose);

//      path_.poses.push_back(msg_body_pose_);
//      pub_path_.publish(path_);

//      sensor_msgs::PointCloud2 laserCloudmsg;
//      pcl::toROSMsg(*lio_output.scan_body, laserCloudmsg);
//      laserCloudmsg.header.stamp = ros::Time().fromSec(lio_output.timestamp);
//      laserCloudmsg.header.frame_id = "body";
//      pub_point_cloud_body_.publish(laserCloudmsg);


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
    });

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