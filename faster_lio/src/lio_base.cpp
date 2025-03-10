//
// Created by myx on 2025/3/6.
//

#include <lio_base.h>

namespace faster_lio{

LioBase::LioBase() {
  preprocess_.reset(new PointCloudPreprocess());
  p_imu_.reset(new ImuProcess());
}

LioBase::~LioBase() {
  scan_down_body_ = nullptr;
  scan_undistort_ = nullptr;
  scan_down_world_ = nullptr;
  LOG(INFO) << "[LIO] LioBase deconstruct";
}

void LioBase::LiarInertialOdometryThread() {

  ros::Rate rate(5000);
  while (ros::ok())
  {
    rate.sleep();
    Run();
  }
}

bool LioBase::Init(ros::NodeHandle &nh) {
  LoadParams(nh);

  if (lio_cfg_.lidar_type == 1) {
    preprocess_->SetLidarType(LidarType::AVIA);
    ROS_INFO_STREAM("Using AVIA Lidar");
  } else if (lio_cfg_.lidar_type == 2) {
    preprocess_->SetLidarType(LidarType::VELO32);
    ROS_INFO_STREAM("Using Velodyne 32 Lidar");
  } else if (lio_cfg_.lidar_type == 3) {
    preprocess_->SetLidarType(LidarType::OUST64);
    ROS_INFO_STREAM("Using OUST 64 Lidar");
  } else {
    ROS_ERROR_STREAM("Unknown lidar_type");
    return false;
  }

  voxel_scan_.setLeafSize(lio_cfg_.filter_size_surf, lio_cfg_.filter_size_surf, lio_cfg_.filter_size_surf);

  Vec3d lidar2IMU_T = VecFromArray<double>(lio_cfg_.extrinsic_T);
  Mat3d lidar2IMU_R = MatFromArray<double>(lio_cfg_.extrinsic_R);

  p_imu_->SetExtrinsic(lidar2IMU_T, lidar2IMU_R);
  p_imu_->SetGyrCov(Vec3d(lio_cfg_.gyr_cov, lio_cfg_.gyr_cov, lio_cfg_.gyr_cov));
  p_imu_->SetAccCov(Vec3d(lio_cfg_.acc_cov, lio_cfg_.acc_cov, lio_cfg_.acc_cov));
  p_imu_->SetGyrBiasCov(Vec3d(lio_cfg_.b_gyr_cov, lio_cfg_.b_gyr_cov, lio_cfg_.b_gyr_cov));
  p_imu_->SetAccBiasCov(Vec3d(lio_cfg_.b_acc_cov, lio_cfg_.b_acc_cov, lio_cfg_.b_acc_cov));

  preprocess_->Blind() = lio_cfg_.blind;
  preprocess_->TimeScale() = lio_cfg_.time_scale;
  preprocess_->NumScans() = lio_cfg_.scan_line;
  preprocess_->PointFilterNum() = lio_cfg_.point_filter_num;
  preprocess_->FeatureEnabled() = lio_cfg_.feature_extract_enable;

  if (preprocess_->GetLidarType() == LidarType::AVIA) {
    sub_pcl_ = nh.subscribe<livox_ros_driver::CustomMsg>(
        lio_cfg_.lid_topic, 200000, [this](const livox_ros_driver::CustomMsg::ConstPtr &msg) { LivoxPCLCallBack(msg); });
  } else {
    sub_pcl_ = nh.subscribe<sensor_msgs::PointCloud2>(
        lio_cfg_.lid_topic, 200000, [this](const sensor_msgs::PointCloud2::ConstPtr &msg) { StandardPCLCallBack(msg); });
  }
  sub_imu_ = nh.subscribe<sensor_msgs::Imu>(
      lio_cfg_.imu_topic, 200000,[this](const sensor_msgs::Imu::ConstPtr &msg) { IMUCallBack(msg); });

  return true;
}

void LioBase::LoadParams(ros::NodeHandle &nh) {
  // common params
  nh.param<std::string>("lio_base/lidar_topic", lio_cfg_.lid_topic, "/livox/lidar");
  nh.param<std::string>("lio_base/imu_topic", lio_cfg_.imu_topic, "/livox/imu");
  nh.param<bool>("lio_base/time_sync_en", lio_cfg_.time_sync_en, false);

  // lidar params
  nh.param<int>("lio_base/lidar_type", lio_cfg_.lidar_type, 1);
  nh.param<int>("lio_base/scan_line", lio_cfg_.scan_line, 32);
  nh.param<double>("lio_base/blind", lio_cfg_.blind, 1);
  nh.param<float>("lio_base/time_scale", lio_cfg_.time_scale, 1e-3);
  nh.param<bool>("lio_base/feature_extract_enable", lio_cfg_.feature_extract_enable, false);

  // imu params
  nh.param<double>("lio_base/acc_cov", lio_cfg_.acc_cov, 0.1);
  nh.param<double>("lio_base/gyr_cov", lio_cfg_.gyr_cov, 0.1);
  nh.param<double>("lio_base/b_acc_cov", lio_cfg_.b_acc_cov, 0.0001);
  nh.param<double>("lio_base/b_gyr_cov", lio_cfg_.b_gyr_cov, 0.0001);

  // lidar-imu params
  nh.param<std::vector<double>>("lio_base/extrinsic_T", lio_cfg_.extrinsic_T, std::vector<double>());
  nh.param<std::vector<double>>("lio_base/extrinsic_R", lio_cfg_.extrinsic_R, std::vector<double>());

  // preprocess params
  nh.param<int>("lio_base/point_filter_num", lio_cfg_.point_filter_num, 1);
  nh.param<float>("lio_base/filter_size_surf", lio_cfg_.filter_size_surf, 0.5);

  // frame info
  nh.param<std::string>("lio_base/body_frame", lio_cfg_.body_frame, "body");
  nh.param<std::string>("lio_base/init_frame", lio_cfg_.init_frame, "camera_init");
}

void LioBase::StandardPCLCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg) {
  mtx_buffer_.lock();
  if (msg->header.stamp.toSec() < last_timestamp_lidar_) {
    LOG(ERROR) << "lidar loop back, clear buffer";
    lidar_buffer_.clear();
  }

  PointCloudType::Ptr ptr(new PointCloudType());
  preprocess_->Process(msg, ptr);
  lidar_buffer_.push_back(ptr);
  time_buffer_.push_back(msg->header.stamp.toSec());
  last_timestamp_lidar_ = msg->header.stamp.toSec();
  mtx_buffer_.unlock();
}

void LioBase::LivoxPCLCallBack(const livox_ros_driver::CustomMsg::ConstPtr &msg) {
  mtx_buffer_.lock();
  if (msg->header.stamp.toSec() < last_timestamp_lidar_) {
    LOG(WARNING) << "lidar loop back, clear buffer";
    lidar_buffer_.clear();
  }

  last_timestamp_lidar_ = msg->header.stamp.toSec();
  if (!lio_cfg_.time_sync_en && abs(last_timestamp_imu_ - last_timestamp_lidar_) > 10.0 && !imu_buffer_.empty() &&
      !lidar_buffer_.empty()) {
    LOG(INFO) << "IMU and LiDAR not Synced, IMU time: " << last_timestamp_imu_
              << ", lidar header time: " << last_timestamp_lidar_;
  }

  if (lio_cfg_.time_sync_en && !timediff_set_flg_ && abs(last_timestamp_lidar_ - last_timestamp_imu_) > 1 &&
      !imu_buffer_.empty()) {
    timediff_set_flg_ = true;
    timediff_lidar_wrt_imu_ = last_timestamp_lidar_ + 0.1 - last_timestamp_imu_;
    LOG(INFO) << "Self sync IMU and LiDAR, time diff is " << timediff_lidar_wrt_imu_;
  }

  PointCloudType::Ptr ptr(new PointCloudType());
  preprocess_->Process(msg, ptr);
  lidar_buffer_.emplace_back(ptr);
  time_buffer_.emplace_back(last_timestamp_lidar_);
  mtx_buffer_.unlock();
}

void LioBase::IMUCallBack(const sensor_msgs::Imu::ConstPtr &msg_in) {
  sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

  if (abs(timediff_lidar_wrt_imu_) > 0.1 && lio_cfg_.time_sync_en) {
    msg->header.stamp = ros::Time().fromSec(timediff_lidar_wrt_imu_ + msg_in->header.stamp.toSec());
  }

  double timestamp = msg->header.stamp.toSec();

  mtx_buffer_.lock();
  if (timestamp < last_timestamp_imu_) {
    LOG(WARNING) << "imu loop back, clear buffer";
    imu_buffer_.clear();
  }

  last_timestamp_imu_ = timestamp;
  imu_buffer_.emplace_back(msg);
  mtx_buffer_.unlock();
}

bool LioBase::SyncPackages() {
  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return false;
  }

  /*** push a lidar scan ***/
  if (!lidar_pushed_) {
    measures_.lidar_ = lidar_buffer_.front();
    measures_.lidar_beg_time_ = time_buffer_.front();

    if (measures_.lidar_->points.size() <= 1) {
      LOG(WARNING) << "Too few input point cloud!";
      lidar_end_time_ = measures_.lidar_beg_time_ + scan_mean_time_;
    } else if (measures_.lidar_->points.back().curvature / double(1000) < 0.5 * scan_mean_time_) {
      lidar_end_time_ = measures_.lidar_beg_time_ + scan_mean_time_;
    } else {
      scan_num_++;
      lidar_end_time_ = measures_.lidar_beg_time_ + measures_.lidar_->points.back().curvature / double(1000);
      scan_mean_time_ +=
          (measures_.lidar_->points.back().curvature / double(1000) -
           scan_mean_time_) / scan_num_;
    }

    measures_.lidar_end_time_ = lidar_end_time_;
    lidar_pushed_ = true;
  }

  if (last_timestamp_imu_ < lidar_end_time_) {
    return false;
  }

  /*** push imu_ data, and pop from imu_ buffer ***/
  double imu_time = imu_buffer_.front()->header.stamp.toSec();
  measures_.imu_.clear();
  while ((!imu_buffer_.empty()) && (imu_time < lidar_end_time_)) {
    imu_time = imu_buffer_.front()->header.stamp.toSec();
    if (imu_time > lidar_end_time_) break;
    measures_.imu_.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }

  lidar_buffer_.pop_front();
  time_buffer_.pop_front();
  lidar_pushed_ = false;
  return true;
}


}  // namespace faster_lio

