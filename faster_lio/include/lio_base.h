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

#include "ivox3d/ivox3d.h"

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

using IVoxType = IVox<3, IVoxNodeType::DEFAULT, PointType>;

  LioBase() = default;

  /// init
  virtual bool Init(ros::NodeHandle &nh);

  virtual void Run()  = 0;

  void LiarInertialOdometryThread();
  // define the LIO callback function
  using LIOProcessFuncType = std::function<void(const LIOOutput &)>;

  LioBase &SetLIOProcessFunc(LIOProcessFuncType lio_proc){
    lio_process_func_ = std::move(lio_proc);
    return *this;
  }

private:
  bool LoadParams(ros::NodeHandle &nh);

protected:
  LIOProcessFuncType lio_process_func_;

  void StandardPCLCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg);
  void LivoxPCLCallBack(const livox_ros_driver::CustomMsg::ConstPtr &msg);
  void IMUCallBack(const sensor_msgs::Imu::ConstPtr &msg_in);
  // sync lidar with imu
  bool SyncPackages();

  std::shared_ptr<PointCloudPreprocess> preprocess_ = nullptr;
  std::shared_ptr<ImuProcess> p_imu_ = nullptr;

  // EKF inputs and output
  MeasureGroup measures_;                           // sync IMU and lidar scan

    /// nearest neighbor type select
  IVoxType::Options ivox_options_;
  std::shared_ptr<IVoxType> ivox_ = nullptr;

  std::mutex mtx_buffer_;
  std::deque<double> time_buffer_;
  std::deque<sensor_msgs::Imu::ConstPtr> imu_buffer_;
  std::deque<PointCloudType::Ptr> lidar_buffer_;


  bool time_sync_en_ = false;
  double lidar_end_time_ = 0;
  double lidar_mean_scantime_ = 0.0;
  int scan_num_ = 0;

  double last_timestamp_imu_ = -1.0;
  double last_timestamp_lidar_ = 0;
  bool timediff_set_flg_ = false;
  double timediff_lidar_wrt_imu_ = 0.0;
  int publish_count_ = 0;
  bool lidar_pushed_ = false;

  std::string imu_frame_id_;
  std::string world_frame_id_;

  float filter_size_surf_min_ = 0.0;
  float filter_size_map_min_ = 0.0;

  pcl::VoxelGrid<PointType> voxel_scan_;    // voxel filter for current scan


  bool extrinsic_est_en_ = true;
  std::vector<double> extrinT_{3, 0.0}; // lidar-imu translation
  std::vector<double> extrinR_{9, 0.0}; // lidar-imu rotation
};


}  // namespace faster_lio
