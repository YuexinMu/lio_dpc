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
  double resolution;
  int nearby_type;

  // filter params
  double map_filter_size;
  bool extrinsic_est_en;
  double plane_threshold;
  int max_iteration;
};

class FasterLio2: public LioBase{
public:
EIGEN_MAKE_ALIGNED_OPERATOR_NEW
#ifdef IVOX_NODE_TYPE_PHC
  using IVoxType = IVox<3, IVoxNodeType::PHC, PointType>;
#else
  using IVoxType = IVox<3, IVoxNodeType::DEFAULT, PointType>;
#endif

  FasterLio2() = default;

  bool Init(ros::NodeHandle &nh) override;

  // interface of mtk, customized observation model
  void ObsModel(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data);
  void MapIncremental();

  void Run() override;

private:
  void PointBodyToWorld(PointType const *pi, PointType *const po);

  void PublishPointCloudWorld();
  void PublishPath();

  FasterLioConfig faster_lio_cf_{};

  IVoxType::Options ivox_options_;
  std::shared_ptr<IVoxType> ivox_ = nullptr;
  esekfom::esekf<state_ikfom, 12, input_ikfom> kf_; // esekf

  std::vector<PointVector> nearest_points_;
  std::vector<float> residuals_; // point-to-plane residuals
  state_ikfom state_point_; // ekf current state

  std::vector<bool> point_selected_surf_; // selected points
  VVec4F plane_coef_; // plane coeffs
  VVec4F corr_pts_;
  VVec4F corr_norm_;

  // options
  double first_lidar_time_ = 0.0;

  // statistics and flags
  int effect_feat_num_ = 0;
  bool flg_first_scan_ = true;
  bool flg_EKF_inited_ = false;


  ros::Publisher pub_laser_cloud_world_;
  ros::Publisher pub_path_;
  geometry_msgs::PoseStamped msg_body_pose_;
  nav_msgs::Path path_;
};

} // namespace faster_lio