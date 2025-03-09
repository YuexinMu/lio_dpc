#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

int main(int argc, char** argv) {
  // 初始化 ROS 节点
  ros::init(argc, argv, "pcd_publisher");
  ros::NodeHandle nh;

  // 创建 ROS 发布器
  ros::Publisher pub = nh.advertise<sensor_msgs::PointCloud2>("pcd_points", 1);

  // 检查输入参数
//  if (argc < 2) {
//    ROS_ERROR("Please specify the path to the .pcd file");
//    return -1;
//  }

//  std::string pcd_file = argv[1];
  std::string pcd_file = "/home/myx/develop/kfg_lio_ws/src/kfg_lio/PCD/scans.pcd";

  // 读取 .pcd 文件
  pcl::PointCloud<pcl::PointXYZINormal>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZINormal>());
  if (pcl::io::loadPCDFile<pcl::PointXYZINormal>(pcd_file, *cloud) == -1) {
    ROS_ERROR("Couldn't read the .pcd file: %s", pcd_file.c_str());
    return -1;
  }

  ROS_INFO("Loaded .pcd file with %lu points", cloud->points.size());

  // 转换为 ROS 消息
  sensor_msgs::PointCloud2 output;
  pcl::toROSMsg(*cloud, output);
  output.header.frame_id = "map";  // 设置坐标系框架

  ros::Rate loop_rate(0.02);  // 发布频率为 1 Hz
  while (ros::ok()) {
    ROS_INFO("Publishing.");
    output.header.stamp = ros::Time::now();  // 更新时间戳
    pub.publish(output);  // 发布消息
    ros::spinOnce();
    loop_rate.sleep();
  }

  return 0;
}
