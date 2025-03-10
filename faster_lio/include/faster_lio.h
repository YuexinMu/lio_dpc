//
// Created by myx on 2025/3/5.
//

#pragma once
#include "lio_base.h"

#include "ivox3d/ivox3d.h"
#include "common/options.h"
#include "common/common_lib.h"

#include <nav_msgs/Path.h>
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

struct FasterLioConfig{
  // ivox params
  float resolution;
  int nearby_type;

  // filter params
  float map_filter_size;
  bool extrinsic_est_en;
  float plane_threshold;
  int max_iteration;
};

class FasterLio2 {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
#ifdef IVOX_NODE_TYPE_PHC
  using IVoxType = IVox<3, IVoxNodeType::PHC, PointType>;
#else
  using IVoxType = IVox<3, IVoxNodeType::DEFAULT, PointType>;
#endif

  FasterLio2();
  ~FasterLio2();


  bool InitROS(ros::NodeHandle &nh);
  void Run();
  // interface of mtk, customized obseravtion model
  void ObsModel(state_ikfom &state_ikf,
                esekfom::dyn_share_datastruct<double> &ekfom_data);

private:
  template <typename T> void SetPoseStamp(T &out);
  SopSE3 State2SE3(state_ikfom state);

  // callbacks of lidar and imu
  void StandardPCLCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg);
  void LivoxPCLCallBack(const livox_ros_driver::CustomMsg::ConstPtr &msg);
  void IMUCallBack(const sensor_msgs::Imu::ConstPtr &msg_in);

  // sync lidar with imu
  bool SyncPackages();
  void MapIncremental();

  void SubAndPubToROS(ros::NodeHandle &nh);
  bool InitParamsFromROS(ros::NodeHandle &nh);


  // debug save / show
  void PointBodyToWorld(PointType const *pi, PointType *const po);
  void PointBodyToWorld(const Vec3f &pi, PointType *const po);
  void PointBodyLidarToIMU(PointType const *const pi, PointType *const po);
  void SopSE3ToTransOrientation(SopSE3 &se_3, Vec3d &trans, Vec4d &ori);
  void SopSE3ToPose(SopSE3 se_3, geometry_msgs::Pose &pose);

  // publish data
  void PublishPath();
  void PublishOdom();
  void PublishPointCloudWorld();
  void PublishPointCloudBody();


private:
  /// nearest neighbor type select
  IVoxType::Options ivox_options_;
  std::shared_ptr<IVoxType> ivox_ = nullptr;

  std::shared_ptr<PointCloudPreprocess> preprocess_ = nullptr;                                  // point cloud preprocess
  std::shared_ptr<ImuProcess> p_imu_ = nullptr; // imu process

  /// local map related
  float filter_size_surf_min_ = 0.0;
  float filter_size_map_min_ = 0.0;

  /// params
  std::vector<double> extrinT_{3, 0.0}; // lidar-imu translation
  std::vector<double> extrinR_{9, 0.0}; // lidar-imu rotation

  /// point clouds data
  CloudPtr scan_undistort_{new PointCloudType()};  // scan after undistortion
  CloudPtr scan_down_body_{new PointCloudType()};  // downsampled scan in body
  CloudPtr scan_down_world_{new PointCloudType()}; // downsampled scan in world
  std::vector<PointVector> nearest_points_; // nearest points of current scan
  VVec4F corr_pts_;                         // inlier pts
  VVec4F corr_norm_;                        // inlier plane norms
  pcl::VoxelGrid<PointType> voxel_scan_;    // voxel filter for current scan
  std::vector<float> residuals_;            // point-to-plane residuals
  std::vector<bool> point_selected_surf_;   // selected points
  VVec4F plane_coef_;                       // plane coeffs

  /// ros pub and sub stuffs
  ros::Subscriber sub_pcl_;
  ros::Subscriber sub_imu_;


  ros::Publisher pub_odom_;
  ros::Publisher pub_path_;
  ros::Publisher pub_laser_cloud_world_;
  ros::Publisher pub_laser_cloud_body_;
  nav_msgs::Odometry odometry_;
  nav_msgs::Path path_;

  std::string imu_frame_id_;
  std::string world_frame_id_;

  std::mutex mtx_buffer_;
  std::deque<double> time_buffer_;
  std::deque<PointCloudType::Ptr> lidar_buffer_;
  std::deque<sensor_msgs::Imu::ConstPtr> imu_buffer_;

  /// options
  bool time_sync_en_ = false;
  double timediff_lidar_wrt_imu_ = 0.0;
  double last_timestamp_lidar_ = 0;
  double lidar_end_time_ = 0;
  double last_timestamp_imu_ = -1.0;
  double first_lidar_time_ = 0.0;
  bool lidar_pushed_ = false;

  /// statistics and flags ///
  int publish_count_ = 0;
  bool flg_first_scan_ = true;
  bool flg_EKF_inited_ = false;
  int pcd_index_ = 0;
  double lidar_mean_scantime_ = 0.0;
  int scan_num_ = 0;
  bool timediff_set_flg_ = false;
  int effect_feat_num_ = 0;

  ///////////////////////// EKF inputs and output ///////////////////////////////////////////////////////
  MeasureGroup measures_;                           // sync IMU and lidar scan
  esekfom::esekf<state_ikfom, 12, input_ikfom> kf_; // esekf
  state_ikfom state_point_;                         // ekf current state
  bool extrinsic_est_en_ = true;

  /////////////////////////  debug show / save /////////////////////////////////////////////////////////
  bool output_debug_en_ = false;
  bool scan_pub_en_ = false;
  bool dense_pub_en_ = false;
  bool scan_body_pub_en_ = false;
  bool pcd_save_en_ = false;
  int pcd_save_interval_ = -1;
  bool traj_save_en_ = false;
  std::string dataset_;

  geometry_msgs::PoseStamped msg_body_pose_;


  ///////////////////////// loop closure ///////////////////////////
  IdType frame_id_ = 0;


};

} // namespace faster_lio