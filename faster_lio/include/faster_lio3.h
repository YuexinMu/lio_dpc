//
// Created by myx on 2025/3/5.
//

#pragma once
#include "lio_base.h"

#include "ivox3d/ivox3d.h"
#include "common/options.h"
#include "common/common_lib.h"

#include <nav_msgs/Path.h>


namespace faster_lio{

struct FasterLioConfig{
  // ivox params
  float resolution;
  int nearby_type;

  // filter params
  double map_filter_size;
  bool extrinsic_est_en;
  double plane_threshold;
  int max_iteration;
};

class FasterLio3: public LioBase{
//class FasterLio3{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  using IVoxType = IVox<3, IVoxNodeType::DEFAULT, PointType>;

//  FasterLio3() = default;
  FasterLio3();
  ~FasterLio3();

  bool Init(ros::NodeHandle &nh);
  void Run();
  // interface of mtk, customized obseravtion model
  void ObsModel(state_ikfom &state_ikf,
                esekfom::dyn_share_datastruct<double> &ekfom_data);

private:
  template <typename T> void SetPoseStamp(T &out);
  SopSE3 State2SE3(state_ikfom state);


  // sync lidar with imu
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


  /// point clouds data
  CloudPtr scan_undistort_{new PointCloudType()};  // scan after undistortion
  CloudPtr scan_down_body_{new PointCloudType()};  // downsampled scan in body
  CloudPtr scan_down_world_{new PointCloudType()}; // downsampled scan in world
  std::vector<PointVector> nearest_points_; // nearest points of current scan
  VVec4F corr_pts_;                         // inlier pts
  VVec4F corr_norm_;                        // inlier plane norms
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





  /// options
  double first_lidar_time_ = 0.0;

  /// statistics and flags ///
  bool flg_first_scan_ = true;
  bool flg_EKF_inited_ = false;
  int pcd_index_ = 0;
  int effect_feat_num_ = 0;

  /////////////////////// ///////////////////////////////////////////////////////
  esekfom::esekf<state_ikfom, 12, input_ikfom> kf_; // esekf
  state_ikfom state_point_;                         // ekf current state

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