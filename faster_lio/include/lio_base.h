//
// Created by myx on 2025/3/6.
//

#pragma once
#include <string>

#include <livox_ros_driver/CustomMsg.h>
#include <pcl/filters/voxel_grid.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <condition_variable>
#include <thread>
#include <utility>

#include "common/imu_processing.h"
#include "common/options.h"
#include "common/pointcloud_preprocess.h"
#include "common/common_lib.h"



namespace faster_lio{

struct LIOOutput {
  LIOOutput() = default;
  LIOOutput(size_t i, double t, const SopSE3& p, CloudPtr sc_body, CloudPtr sc_w)
      :id(i), timestamp(t), pose(p), scan_body(std::move(sc_body)),
        scan_world(std::move(sc_w)){};

  size_t id = 0;
  double timestamp = 0.0;
  SopSE3 pose;
  CloudPtr scan_body = nullptr;
  CloudPtr scan_world = nullptr;
};


struct LIOBaseConfig{
  // common params
  std::string lid_topic;
  std::string imu_topic;
  bool time_sync_en;

  // lidar params
  int lidar_type;
  int scan_line;
  double blind;
  float time_scale;
  bool feature_extract_enable;

  // imu params
  double acc_cov;
  double gyr_cov;
  double b_acc_cov;
  double b_gyr_cov;

  // lidar-imu params
  std::vector<double> extrinsic_T;
  std::vector<double> extrinsic_R;

  // preprocess params
  int point_filter_num;
  float filter_size_surf;

  // frame info params
  std::string body_frame;
  std::string init_frame;
};


class LioBase{
public:
EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  LioBase();
  ~LioBase();

  /// init
  virtual bool Init(ros::NodeHandle &nh);

  void LiarInertialOdometryThread();

  virtual void Run()  = 0;

  // define the LIO callback function
  using LIOProcessFuncType = std::function<void(const LIOOutput &)>;

  LioBase &SetLIOProcessFunc(LIOProcessFuncType lio_proc){
    lio_process_func_ = std::move(lio_proc);
    return *this;
  }

private:
  void LoadParams(ros::NodeHandle &nh);

  void StandardPCLCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg);
  void LivoxPCLCallBack(const livox_ros_driver::CustomMsg::ConstPtr &msg);
  void IMUCallBack(const sensor_msgs::Imu::ConstPtr &msg_in);

  // base params
  LIOBaseConfig lio_cfg_;
  ros::Subscriber sub_pcl_;
  ros::Subscriber sub_imu_;


  std::mutex mtx_buffer_;
  std::deque<double> time_buffer_;
  std::deque<CloudPtr> lidar_buffer_;
  std::deque<sensor_msgs::Imu::ConstPtr> imu_buffer_;

  // options
  double last_timestamp_lidar_ = 0;
  double lidar_end_time_ = 0;
  double last_timestamp_imu_ = -1.0;
  double timediff_lidar_wrt_imu_ = 0.0;
  bool lidar_pushed_ = false;

  // statistics and flags
  bool timediff_set_flg_ = false;
  int scan_num_ = 0;
  double scan_mean_time_ = 0.0;

protected:
  // sync lidar with imu
  bool SyncPackages();
  LIOProcessFuncType lio_process_func_;

  std::shared_ptr<PointCloudPreprocess> preprocess_ = nullptr;  // point cloud preprocess
  std::shared_ptr<ImuProcess> p_imu_ = nullptr;                 // imu process

  MeasureGroup measures_; // sync IMU and lidar scan
  size_t frame_id_ = 0;

  CloudPtr scan_undistort_{new PointCloudType()};   // scan after undistortion
  CloudPtr scan_down_body_{new PointCloudType()};   // downsampled scan in body
  CloudPtr scan_down_world_{new PointCloudType()};  // downsampled scan in world
  pcl::VoxelGrid<PointType> voxel_scan_;            // voxel filter for current scan
};


}  // namespace faster_lio
