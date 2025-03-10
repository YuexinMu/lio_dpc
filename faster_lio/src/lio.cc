//
// Created by myx on 2024/8/17.
//

#include <pcl/common/transforms.h>
#include <pcl/registration/ndt.h>
#include <pcl/registration/icp.h>
#include <tf/transform_broadcaster.h>
#include <visualization_msgs/MarkerArray.h>
#include <g2o/solvers/cholmod/linear_solver_cholmod.h>
#include <g2o/core/sparse_block_matrix.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel.h>
#include <filesystem>

#include "lio.h"
#include "common/lidar_utils.h"
#include "common/utm_convert.h"


namespace faster_lio{

// public
lio_test::lio_test() {
  preprocess_.reset(new PointCloudPreprocess());
  p_imu_.reset(new ImuProcess());
}

lio_test::~lio_test() {
  scan_down_body_ = nullptr;
  scan_undistort_ = nullptr;
  scan_down_world_ = nullptr;
  LOG(INFO) << "lio_test deconstruct";
}

// init with ros
bool lio_test::InitROS(ros::NodeHandle &nh) {
  if(!InitParamsFromROS(nh)){
    LOG(ERROR) << "InitParamsFromROS ERROR!";
    return false;
  }

  SubAndPubToROS(nh);
  LoopGraphInit();

  if(nn_type_ == nearest_neighbor_type::IVOX){
    ivox_ = std::make_shared<IVoxType>(ivox_options_);
  }

  // esekf init
  std::vector<double> epsi(23, 0.001);
  kf_.init_dyn_share(
      get_f, df_dx, df_dw,
      [this](state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) { ObsModel(s, ekfom_data); },
      options::NUM_MAX_ITERATIONS, epsi.data());
  return true;
}

void lio_test::Run(){
  if(opt_pose_update_){
    PublishOptPath();
    opt_pose_update_ = false;
  }
  if (!SyncPackages()) {
    return;
  }

  KeyFrameInfoPtr kf_ptr = std::make_shared<KeyFrameInfo>();
  bool return_flag = false;
  paper10_test_mtx_.lock();
  Timer::Evaluate([&](){
    // IMU process, kf prediction, undistortion
    p_imu_->Process(measures_, kf_, scan_undistort_);

    if (scan_undistort_->empty() || (scan_undistort_ == nullptr)) {
      LOG(WARNING) << "No point, skip this scan!";
      return_flag = true;
      return;
    }

    // down_sample
    voxel_scan_.setInputCloud(scan_undistort_);
    voxel_scan_.filter(*scan_down_body_);
    unsigned long cur_pts = scan_down_body_->size();
    if (cur_pts <= 5) {
      LOG(WARNING) << "Too few points, skip this scan!" << scan_undistort_->size() << ", " << scan_down_body_->size();
      return_flag = true;
      return;
    }
    if(flg_first_scan_){
      if(nn_type_ == nearest_neighbor_type::IVOX){
        ivox_->AddPoints(scan_undistort_->points);
        first_lidar_time_ = measures_.lidar_beg_time_;

        scan_down_world_->resize(cur_pts);
        for(int i = 0; i < cur_pts; i++)
        {
          PointBodyToWorld(&(scan_down_body_->points[i]), &(scan_down_world_->points[i]));
        }
        flg_first_scan_ = false;
      } else if(nn_type_ == nearest_neighbor_type::IKD_TREE){
        if(ikd_tree_.Root_Node == nullptr){
          ikd_tree_.set_downsample_param(filter_size_map_min_);
          first_lidar_time_ = measures_.lidar_beg_time_;

          scan_down_world_->resize(cur_pts);
          for(int i = 0; i < cur_pts; i++)
          {
            PointBodyToWorld(&(scan_down_body_->points[i]), &(scan_down_world_->points[i]));
          }
          ikd_tree_.Build(scan_down_world_->points);

          flg_first_scan_ = false;
        }
      } else{
        LOG(ERROR) << "No nearst type is specified.";
      }

      last_pose_ = State2SE3(state_point_);
      kf_ptr->id = frame_id_;
      kf_ptr->timestamp = lidar_end_time_;
      kf_ptr->keyframe_undistort.reset(new PointCloudType);
      *kf_ptr->keyframe_undistort = *scan_down_world_;
      kf_ptr->ori_pose = State2SE3(state_point_);
      kf_ptr->relative_pose = SopSE3();
      kf_ptr->opti_pose = State2SE3(state_point_);
      temp_frame_ptr_buffer_.push_back(kf_ptr);

      frame_id_++;

      return_flag = true;
      return;
    }

    flg_EKF_inited_ = (measures_.lidar_beg_time_ - first_lidar_time_) >= options::INIT_TIME;

    scan_down_world_->resize(cur_pts);
    nearest_points_.resize(cur_pts);
    residuals_.resize(cur_pts, 0);
    point_selected_surf_.resize(cur_pts, true);
    plane_coef_.resize(cur_pts, Vec4f::Zero());

    double solve_H_time = 0;
    // update the observation model, will call nn and point-to-plane residual computation
//    paper10_test_mtx_.lock();
    kf_.update_iterated_dyn_share_modified(options::LASER_POINT_COV, solve_H_time);

    // save the state
    state_point_ = kf_.get_x();
  }, "Process Time Per Scan:");
  paper10_test_mtx_.unlock();
  if(return_flag){
    return;
  }

  // update local map
  MapIncremental();

  SopSE3 current_pose = State2SE3(state_point_);
  SopSE3 delta_pose = last_pose_.inverse() * current_pose;
  path_length_ += delta_pose.translation().norm();
  if (delta_pose.translation().norm() > 1.0 || delta_pose.so3().log().norm() > math::deg2rad(10.0)){
    kf_ptr->id = frame_id_;
    kf_ptr->timestamp = lidar_end_time_;
    kf_ptr->keyframe_undistort.reset(new PointCloudType);
    *kf_ptr->keyframe_undistort = *scan_down_world_;
    kf_ptr->ori_pose = State2SE3(state_point_);
    kf_ptr->relative_pose = last_pose_.inverse() * State2SE3(state_point_);
    kf_ptr->opti_pose = last_pose_ * kf_ptr->relative_pose;
    temp_frame_ptr_buffer_.push_back(kf_ptr);

    last_pose_ = State2SE3(state_point_);
    frame_id_++;
  }

//  *pcl_wait_save_ += *scan_undistort_;
//  *pcl_wait_save_ += *scan_down_world_;
//  static int scan_wait_num = 0;
//  if(scan_wait_num == 0){
//    pcd_cur_pose_ = current_pose;
//  }
//  scan_wait_num++;
//  if (pcl_wait_save_->size() > 0 && scan_wait_num >= 10) {
//    std::stringstream ss;
//    ss << std::string(ROOT_DIR) << "PCD/nclt_loop/" << dataset_ << "/"
//       << std::setfill('0') << std::setw(6) << pcd_index_ << ".pcd";
//
//    pcd_index_++;
//    pcl::PCDWriter pcd_writer;
//    LOG(INFO) << "current scan saved to: " << ss.str();
//    pcd_writer.writeBinary(ss.str(), *pcl_wait_save_);
//    pcl_wait_save_->clear();
//    pcl_wait_save_->clear();
//    scan_wait_num = 0;
//
//    geometry_msgs::PoseStamped pose;
//    pose.header.stamp = ros::Time().fromSec(lidar_end_time_);
//    SopSE3ToPose(pcd_cur_pose_, pose.pose);
//    loop_path_.poses.push_back(pose);
//  } else{
//    AccumulatePointCloud(pcl_wait_save_, scan_undistort_, pcd_cur_pose_, current_pose);
//  }

  // publish path and point cloud
//  PublishOptPath();
  PublishRosInfo();

}

void lio_test::SaveDPC(string num){
  std::ofstream ofs;
  string storage_file = "/home/myx/lio_paper/experiment/internal_storage/" + num;
  ofs.open(storage_file, std::ios::out);
  if (!ofs.is_open()) {
    LOG(ERROR) << "Failed to open internal_storage file: " << storage_file;
    return;
  }

  // tum trajectory format
//  ofs << "#timestamp x y z q_x q_y q_z q_w" << std::endl;
  for (const auto &p : opt_path_.poses) {
    ofs << std::fixed << std::setprecision(15)
        << p.pose.position.x << " " << p.pose.position.y << " " << p.pose.position.z << " " << p.pose.orientation.x
        << " " << p.pose.orientation.y << " " << p.pose.orientation.z << " " << p.pose.orientation.w << std::endl;
  }
  for (const auto &p : opt_path_.poses) {
    ofs << std::fixed << std::setprecision(15)
        << p.pose.position.x << " " << p.pose.position.y << " " << p.pose.position.z << " " << p.pose.orientation.x
        << " " << p.pose.orientation.y << " " << p.pose.orientation.z << " " << p.pose.orientation.w << std::endl;
  }
  LOG(INFO) << "Write path into: " << storage_file;
  ofs.close();
}

void lio_test::AccumulatePointCloud(CloudPtr &cur_point_cloud,
                                    CloudPtr &acc_point_cloud,
                          const SopSE3& cur_pose, SopSE3 acc_pose){

  SopSE3 DeltaPose = cur_pose.inverse() * acc_pose;
//  DeltaPose = DeltaPose.inverse();

  CloudPtr cloud_trans(new PointCloudType);
  pcl::transformPointCloud(*acc_point_cloud, *cloud_trans, DeltaPose.matrix());
  *cur_point_cloud += *cloud_trans;
}

// callbacks of lidar and imu
void lio_test::StandardPCLCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg) {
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

void lio_test::LivoxPCLCallBack(const livox_ros_driver::CustomMsg::ConstPtr &msg) {
  mtx_buffer_.lock();

  if (msg->header.stamp.toSec() < last_timestamp_lidar_) {
    LOG(WARNING) << "lidar loop back, clear buffer";
    lidar_buffer_.clear();
  }

  last_timestamp_lidar_ = msg->header.stamp.toSec();

  if (!time_sync_en_ && abs(last_timestamp_imu_ - last_timestamp_lidar_) > 10.0 && !imu_buffer_.empty() &&
      !lidar_buffer_.empty()) {
    LOG(INFO) << "IMU and LiDAR not Synced, IMU time: " << last_timestamp_imu_
              << ", lidar header time: " << last_timestamp_lidar_;
  }

  if (time_sync_en_ && !timediff_set_flg_ && abs(last_timestamp_lidar_ - last_timestamp_imu_) > 1 &&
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

void lio_test::IMUCallBack(const sensor_msgs::Imu::ConstPtr &msg_in) {
  publish_count_++;
  sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

  if (abs(timediff_lidar_wrt_imu_) > 0.1 && time_sync_en_) {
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

void lio_test::RTKCallBack(const sensor_msgs::NavSatFix::ConstPtr &msg){
  if (msg == nullptr) {
    return;
  }

  GNSSPtr gnss(new GNSS(msg));
  ConvertGps2UTMOnlyTrans(*gnss);
  //  if (std::isnan(gnss->lat_lon_alt_[2]) || abs(gnss->lat_lon_alt_[2]) > 5.0) {
  if (std::isnan(gnss->lat_lon_alt_[2])) {
    // remove nan value
    // LOG(INFO) << "Rtk altitude is Nan.";
    return;
  }

  if(!rtk_origin_set_){
    if(gnss->status_ == GpsStatusType::GNSS_FIXED_SOLUTION){
      rtk_origin_ = gnss->utm_pose_.translation();
      rtk_origin_set_ = true;
      LOG(INFO) << "rtk origin is set to: " << rtk_origin_.transpose();

      gnss->utm_pose_.translation() -= rtk_origin_;
      for (auto& p : gnss_) {
        p.second->utm_pose_.translation() -= rtk_origin_;
      }
    }
  } else{
    gnss->utm_pose_.translation() -= rtk_origin_;
  }
  gnss->utm_pose_ = T_lidar2rtk_ * gnss->utm_pose_;

  gnss_.emplace(gnss->unix_time_, gnss);
}

void lio_test::LoopClosureCallback(){
  if(!lp_closure_enable_){
    return;
  }
  KfQueueUpdate();

  LoopCandidate lc;
  if(!temp_frame_ptr_deque_.empty()){
    kf_buf_mtx_.lock();
    KeyFrameInfoPtr kf_ptr;
    kf_ptr = temp_frame_ptr_deque_.front();
    if(!frame_ptr_buffer_.empty()){
      kf_ptr->opti_pose = frame_ptr_buffer_.back()->opti_pose * kf_ptr->relative_pose;
    }
    frame_ptr_buffer_.push_back(kf_ptr);
    kf_buf_mtx_.unlock();
    temp_frame_ptr_deque_.pop_front();
    if(DetectLoopCandidates(lc)){
      ComputeLoop(lc);
    }
  }
//  PublishOptPath();
}

void lio_test::GrapheOptCallback(){
  if(!loop_closure_deque_.empty()){
    LOG(INFO) << "************** loop size: " << loop_closure_deque_.size() << " ***********";
    LoopCandidate lc;
    if(lp_sparse_enable_){
      LoopGreedySelect(lc);
    } else{
      lc = loop_closure_deque_.front();
      loop_closure_deque_.pop_front();
    }

    AddVertices(lc);
    AddLidarEdges(lc);
    AddLoopEdges(lc);

//    DebugOutput([&, this](){
//      SaveG2O(std::string(ROOT_DIR) + "log/" + "before_" + to_string(lc.cur_id) + ".g2o");});
//    DebugOutput([&, this](){
//      SaveLoopPath(std::string(ROOT_DIR) + "log/" + "loop_before_" + to_string(lc.cur_id) + ".txt", lc);});

    paper10_test_mtx_.lock();
    GraphOptimizeSolve(lc);
    paper10_test_mtx_.unlock();

//    DebugOutput([&, this](){
//      SaveG2O(std::string(ROOT_DIR) + "log/" + "after_" + to_string(lc.cur_id) + ".g2o");});
//    DebugOutput([&, this](){
//      SaveLoopPath(std::string(ROOT_DIR) + "log/" + "loop_after_" + to_string(lc.cur_id) + ".txt", lc);});

    LoopGraphReset();
//    PublishOptPath();
  }
}

// sync lidar with imu
bool lio_test::SyncPackages() {
  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return false;
  }

  /*** push a lidar scan ***/
  if (!lidar_pushed_) {
    measures_.lidar_ = lidar_buffer_.front();
    measures_.lidar_beg_time_ = time_buffer_.front();

    if (measures_.lidar_->points.size() <= 1) {
      LOG(WARNING) << "Too few input point cloud!";
      lidar_end_time_ = measures_.lidar_beg_time_ + lidar_mean_scantime_;
    } else if (measures_.lidar_->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime_) {
      lidar_end_time_ = measures_.lidar_beg_time_ + lidar_mean_scantime_;
    } else {
      scan_num_++;
      lidar_end_time_ = measures_.lidar_beg_time_ + measures_.lidar_->points.back().curvature / double(1000);
      lidar_mean_scantime_ +=
          (measures_.lidar_->points.back().curvature / double(1000) - lidar_mean_scantime_) / scan_num_;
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

// interface of mtk, customized observation model
void lio_test::ObsModel(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data){
  unsigned long cnt_pts = scan_down_body_->size();

  std::vector<size_t> index(cnt_pts);
  for (size_t i = 0; i < index.size(); ++i) {
    index[i] = i;
  }

  auto R_wl = (s.rot * s.offset_R_L_I).cast<float>();
  auto t_wl = (s.rot * s.offset_T_L_I + s.pos).cast<float>();

  /** closest surface search and residual computation **/
  std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
    PointType &point_body = scan_down_body_->points[i];
    PointType &point_world = scan_down_world_->points[i];

    /* transform to world frame */
    Vec3f p_body = point_body.getVector3fMap();
    point_world.getVector3fMap() = R_wl * p_body + t_wl;
    point_world.intensity = point_body.intensity;

    vector<float> pointSearchSqDis(options::NUM_MATCH_POINTS);
    auto &points_near = nearest_points_[i];
    if (ekfom_data.converge) {
      /** Find the closest surfaces in the map **/
      if(nn_type_ == nearest_neighbor_type::IKD_TREE){
        ikd_tree_.Nearest_Search(point_world, options::NUM_MATCH_POINTS, points_near, pointSearchSqDis);
        point_selected_surf_[i] = points_near.size() >= options::NUM_MATCH_POINTS && pointSearchSqDis[options::NUM_MATCH_POINTS - 1] <= 5.0;
      } else if(nn_type_ == nearest_neighbor_type::IVOX){
        ivox_->GetClosestPoint(point_world, points_near, options::NUM_MATCH_POINTS);
        point_selected_surf_[i] = points_near.size() >= options::MIN_NUM_MATCH_POINTS;
      } else{
        ROS_ERROR("nearest neighbor type is error!");
        return ;
      }
      if (point_selected_surf_[i]) {
        point_selected_surf_[i] = esti_plane(plane_coef_[i], points_near, options::ESTI_PLANE_THRESHOLD);
      }
    }

    if (point_selected_surf_[i]) {
      auto temp = point_world.getVector4fMap();
      temp[3] = 1.0;
      float pd2 = plane_coef_[i].dot(temp);

      bool valid_corr = p_body.norm() > 81 * pd2 * pd2;
      if (valid_corr) {
        point_selected_surf_[i] = true;
        residuals_[i] = pd2;
      } else{
        point_selected_surf_[i] = false;
      }
    }
  });

  effect_feat_num_ = 0;
  corr_pts_.resize(cnt_pts);
  corr_norm_.resize(cnt_pts);
  for (unsigned long i = 0; i < cnt_pts; i++) {
    if (point_selected_surf_[i]) {
      corr_norm_[effect_feat_num_] = plane_coef_[i];
      corr_pts_[effect_feat_num_] = scan_down_body_->points[i].getVector4fMap();
      corr_pts_[effect_feat_num_][3] = residuals_[i];

      effect_feat_num_++;
    }
  }
  corr_pts_.resize(effect_feat_num_);
  corr_norm_.resize(effect_feat_num_);

  /*** Computation of Measurement Jacobian matrix H and measurements vector ***/
  ekfom_data.h_x = Eigen::MatrixXd::Zero(effect_feat_num_, 12);  // 23
  ekfom_data.h.resize(effect_feat_num_);

  index.resize(effect_feat_num_);
  const Mat3f off_R = s.offset_R_L_I.toRotationMatrix().cast<float>();
  const Vec3f off_t = s.offset_T_L_I.cast<float>();
  const Mat3f Rt = s.rot.toRotationMatrix().transpose().cast<float>();

  std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
    // have be is lidar frame pose
    Vec3f point_this_be = corr_pts_[i].head<3>();
    Mat3f point_be_crossmat = SKEW_SYM_MATRIX(point_this_be);
    // haven't be is imu frame pose
    Vec3f point_this = off_R * point_this_be + off_t;
    Mat3f point_crossmat = SKEW_SYM_MATRIX(point_this);

    /*** get the normal vector of closest surface/corner ***/
    Vec3f norm_vec = corr_norm_[i].head<3>();

    /*** calculate the Measurement Jacobian matrix H ***/
    Vec3f C(Rt * norm_vec);
    Vec3f A(point_crossmat * C);

    if (extrinsic_est_en_) {
      Vec3f B(point_be_crossmat * off_R.transpose() * C);
      ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], B[0],
          B[1], B[2], C[0], C[1], C[2];
    } else {
      ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], 0.0,
          0.0, 0.0, 0.0, 0.0, 0.0;
    }

    /*** Measurement: distance to the closest surface/corner ***/
    ekfom_data.h(i) = -corr_pts_[i][3];
  });
}

// debug save / show
void lio_test::PublishPath() {
  SetPoseStamp(msg_body_pose_);
  msg_body_pose_.header.stamp = ros::Time().fromSec(lidar_end_time_);
  msg_body_pose_.header.frame_id = world_frame_id_;

  /*** if path is too large, the rvis will crash ***/
  path_.poses.push_back(msg_body_pose_);

  pub_path_.publish(path_);
}

void lio_test::PublishOptPath(){
  if(opt_pose_size_ == 0){
    return;
  }
  opt_pose_mtx_.try_lock();
  opt_path_.poses.clear();
  std::vector<size_t> index(opt_pose_size_);
  for (size_t i = 0; i < index.size(); ++i) {
    index[i] = i;
  }
  opt_path_.poses.resize(opt_pose_size_);
  std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i){
    geometry_msgs::PoseStamped bp_pose_msg;
    SopSE3 bp_se3;
    bp_se3 = opt_pose_time_[i].opti_pose;
    SopSE3ToPose(bp_se3, bp_pose_msg.pose);
    bp_pose_msg.header.stamp = ros::Time().fromSec(opt_pose_time_[i].timestamp);
    bp_pose_msg.header.frame_id = imu_frame_id_;

    opt_path_.poses[i] = bp_pose_msg;
  });

  pub_opt_path_.publish(opt_path_);
  opt_pose_mtx_.unlock();
}

void lio_test::PublishRtkPath(){
  if (!gnss_.empty()){
    geometry_msgs::PoseStamped rtk_pose_msg;
    SopSE3 rtk_se3;
    rtk_se3 = gnss_.rbegin()->second->utm_pose_;
    SopSE3ToPose(rtk_se3, rtk_pose_msg.pose);
    rtk_pose_msg.header.stamp = ros::Time().fromSec(gnss_.rbegin()->second->unix_time_);
    rtk_pose_msg.header.frame_id = imu_frame_id_;

    rtk_path_.poses.push_back(rtk_pose_msg);
    pub_rtk_path_.publish(rtk_path_);
  }
}

void lio_test::PublishOdom() {
  odometry_.header.stamp = ros::Time().fromSec(lidar_end_time_);  // ros::Time().fromSec(lidar_end_time_);
  SetPoseStamp(odometry_.pose);
  pub_odom_.publish(odometry_);
  auto P = kf_.get_P();
  for (int i = 0; i < 6; i++) {
    int k = i < 3 ? i + 3 : i - 3;
    odometry_.pose.covariance[i * 6 + 0] = P(k, 3);
    odometry_.pose.covariance[i * 6 + 1] = P(k, 4);
    odometry_.pose.covariance[i * 6 + 2] = P(k, 5);
    odometry_.pose.covariance[i * 6 + 3] = P(k, 0);
    odometry_.pose.covariance[i * 6 + 4] = P(k, 1);
    odometry_.pose.covariance[i * 6 + 5] = P(k, 2);
  }

  static tf::TransformBroadcaster br;
  tf::Transform transform;
  tf::Quaternion q;
  transform.setOrigin(tf::Vector3(odometry_.pose.pose.position.x,
                                  odometry_.pose.pose.position.y,
                                  odometry_.pose.pose.position.z));
  q.setW(odometry_.pose.pose.orientation.w);
  q.setX(odometry_.pose.pose.orientation.x);
  q.setY(odometry_.pose.pose.orientation.y);
  q.setZ(odometry_.pose.pose.orientation.z);
  transform.setRotation(q);
  br.sendTransform(tf::StampedTransform(transform, odometry_.header.stamp,
                                        world_frame_id_, imu_frame_id_));
}

void lio_test::PublishPointCloudWorld() {
  PointCloudType::Ptr laserCloudWorld;
  if (dense_pub_en_) {
    PointCloudType::Ptr laserCloudFullRes(scan_undistort_);
    unsigned long size = laserCloudFullRes->points.size();
    laserCloudWorld.reset(new PointCloudType(size, 1));
    for (int i = 0; i < size; i++) {
      PointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
    }
  } else {
    laserCloudWorld = scan_down_world_;
  }

  sensor_msgs::PointCloud2 laserCloudmsg;
  pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
  laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time_);
  laserCloudmsg.header.frame_id = world_frame_id_;
  pub_laser_cloud_world_.publish(laserCloudmsg);
  publish_count_ -= options::PUBFRAME_PERIOD;


  /**************** save map ****************/
  /* 1. make sure you have enough memories **/
  /* 2. noted that pcd save will influence the real-time performances **/
//  if (pcd_save_en_) {
//    *pcl_wait_save_ += *scan_undistort_;
//    static int scan_wait_num = 0;
//    scan_wait_num++;
//    if (pcl_wait_save_->size() > 0 && pcd_save_interval_ > 0 && scan_wait_num >= pcd_save_interval_) {
//      pcd_index_++;
//      std::stringstream ss;
//      ss << std::string(ROOT_DIR) << "PCD/nclt_loop/" << dataset_ << "/"
//         << std::setfill('0') << std::setw(6) << pcd_index_ << ".pcd";
//
//      pcl::PCDWriter pcd_writer;
//      LOG(INFO) << "current scan saved to: " << ss.str();
//      pcd_writer.writeBinary(ss.str(), *pcl_wait_save_);
//      pcl_wait_save_->clear();
//      scan_wait_num = 0;
//      loop_path_.poses.push_back(msg_body_pose_);
//    }
//  }
}

void lio_test::PublishPointCloudBody() {
  unsigned long size = scan_undistort_->points.size();
  PointCloudType::Ptr laser_cloud_imu_body(new PointCloudType(size, 1));

//  pcl::transformPointCloud(*laser_cloud_imu_body, *scan_undistort_, current_pose.matrix());

  for (int i = 0; i < size; i++) {
    PointBodyLidarToIMU(&scan_undistort_->points[i], &laser_cloud_imu_body->points[i]);
  }

  sensor_msgs::PointCloud2 laserCloudmsg;
  pcl::toROSMsg(*laser_cloud_imu_body, laserCloudmsg);
  laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time_);
  laserCloudmsg.header.frame_id = imu_frame_id_;
  pub_laser_cloud_body_.publish(laserCloudmsg);
  publish_count_ -= options::PUBFRAME_PERIOD;
}

void lio_test::PublishRosInfo(){
  PublishOdom();
  PublishPath();
  PublishRtkPath();

  PublishPointCloudWorld();

  if (scan_body_pub_en_) {
    PublishPointCloudBody();
  }
}

void lio_test::SavePathTum(const std::string &traj_file, nav_msgs::Path path) {
  std::ofstream ofs;
  ofs.open(traj_file, std::ios::out);
  if (!ofs.is_open()) {
    LOG(ERROR) << "Failed to open traj_file: " << traj_file;
    return;
  }

  // tum trajectory format
//  ofs << "#timestamp x y z q_x q_y q_z q_w" << std::endl;
  for (const auto &p : path.poses) {
    ofs << std::fixed << std::setprecision(6) << p.header.stamp.toSec() << " " << std::setprecision(15)
        << p.pose.position.x << " " << p.pose.position.y << " " << p.pose.position.z << " " << p.pose.orientation.x
        << " " << p.pose.orientation.y << " " << p.pose.orientation.z << " " << p.pose.orientation.w << std::endl;
  }
  LOG(INFO) << "Write path into: " << traj_file;
  ofs.close();
}

void lio_test::VisualizeLoopClosure(const LoopCandidate& lc){
//  visualization_msgs::MarkerArray markerArray;
  // 闭环顶点
  visualization_msgs::Marker markerNode;
  markerNode.header.frame_id = world_frame_id_;
  markerNode.action = visualization_msgs::Marker::ADD;
  markerNode.type = visualization_msgs::Marker::SPHERE_LIST;
  markerNode.ns = "loop_nodes";
  markerNode.id = (int)lc.cur_id;
  markerNode.pose.orientation.w = 1;
  markerNode.scale.x = 0.3; markerNode.scale.y = 0.3; markerNode.scale.z = 0.3;
  markerNode.color.r = 0; markerNode.color.g = 0.8; markerNode.color.b = 1;
  markerNode.color.a = 1;
  // 闭环边
  visualization_msgs::Marker markerEdge;
  markerEdge.header.frame_id = world_frame_id_;
  markerEdge.action = visualization_msgs::Marker::ADD;
  markerEdge.type = visualization_msgs::Marker::LINE_LIST;
  markerEdge.ns = "loop_edges";
  markerEdge.id = (int)lc.cur_id;
  markerEdge.pose.orientation.w = 1;
  markerEdge.scale.x = 0.1;
  markerEdge.color.r = 0.9; markerEdge.color.g = 0.9; markerEdge.color.b = 0;
  markerEdge.color.a = 1;

  geometry_msgs::Point p;
  SopSE3 cur_pose = lc.cur_pose;
  SopSE3 pre_pose = lc.pre_pose;

  markerNode.header.stamp = ros::Time().fromSec(lc.cur_timestamp);
  markerEdge.header.stamp = markerNode.header.stamp;

  p.x = cur_pose.translation().x();
  p.y = cur_pose.translation().y();
  p.z = cur_pose.translation().z();
  markerNode.points.push_back(p);
  markerEdge.points.push_back(p);

  p.x = pre_pose.translation().x();
  p.y = pre_pose.translation().y();
  p.z = pre_pose.translation().z();
  markerNode.points.push_back(p);
  markerEdge.points.push_back(p);

  lp_marker_array_.markers.push_back(markerNode);
  lp_marker_array_.markers.push_back(markerEdge);
  DebugOutput([&, this](){
    LOG(INFO) << "Loop marker array size: " <<  lp_marker_array_.markers.size();
  });
  pub_loop_.publish(lp_marker_array_);
}

template <class F>
void lio_test::DebugOutput(F&& func){
  if(output_debug_en_){
    std::forward<F>(func)();
  }
}

void lio_test::SavePcd(){
  for(int i = 0; i < frame_ptr_buffer_.size(); i++){
    KeyFrameInfoPtr frame = frame_ptr_buffer_[i];
    CloudPtr cloud_trans(new PointCloudType);
    SopSE3 DeltaPose = frame->ori_pose.inverse() * frame->opti_pose;
    DeltaPose = DeltaPose.inverse();
    pcl::transformPointCloud(*frame->keyframe_undistort, *cloud_trans, DeltaPose.matrix());
    *pcl_wait_save_ += *cloud_trans;
  }
  if(pcl_wait_save_->size() > 0){
    std::string file_name = std::string("scans.pcd");
    std::string all_points_dir(std::string(std::string(ROOT_DIR) + "PCD/") + file_name);
    pcl::PCDWriter pcd_writer;
    LOG(INFO) << "current scan saved to /PCD/" << file_name;
    pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
  }
}

void lio_test::Finish() {
  /**************** save map ****************/
  /* 1. make sure you have enough memories **/
  /* 2. pcd save will largely influence the real-time performances **/
//  if(pcd_save_en_){
//    SavePcd();
//  }

  /**************** save path ****************/
  std::string log_dir = std::string(ROOT_DIR) + "log/" + dataset_;
  std::filesystem::path log_path(log_dir);
  // check the log path whether exist
  if (!std::filesystem::exists(log_path)) {
    // creat log path
    if (!std::filesystem::create_directories(log_path)) {
      std::cout << "Failed to create path: " << log_path << std::endl;
    }
  }

  if (log_dir.back() != '/') {
    log_dir += '/';
  }

  Timer::PrintAll();
  std::string run_log_name_ = log_dir + "run_time_log.csv";
  Timer::DumpIntoFile(run_log_name_);

  std::string path_save_name_ = log_dir + "ori_path.txt";
  std::string opt_path_save_name_ = log_dir + "opt_path.txt";
  std::string rtk_path_save_name_ = log_dir + "rtk_path.txt";
  std::string loop_path_save_name_ = log_dir + "loop_path.txt";

  SavePathTum(loop_path_save_name_, loop_path_);
  if(traj_save_en_){
    SavePathTum(path_save_name_, path_);


    geometry_msgs::PoseStamped pose;
    opt_path_.poses.clear();

    pose.header.stamp = ros::Time().fromSec(frame_ptr_buffer_[0]->timestamp);
    SopSE3ToPose(frame_ptr_buffer_[0]->opti_pose, pose.pose);
    opt_path_.poses.push_back(pose);

    for(int i = 1; i <= frame_ptr_buffer_.size(); ++i){
      frame_ptr_buffer_[i]->opti_pose = frame_ptr_buffer_[i-1]->opti_pose *
                                        frame_ptr_buffer_[i]->relative_pose;

      pose.header.stamp = ros::Time().fromSec(frame_ptr_buffer_[i]->timestamp);
      SopSE3ToPose(frame_ptr_buffer_[i]->opti_pose, pose.pose);
      opt_path_.poses.push_back(pose);
    }

    SavePathTum(opt_path_save_name_, opt_path_);
    SavePathTum(rtk_path_save_name_, rtk_path_);
  }

  /**************** print and save timer log ****************/
//  Timer::PrintAll();
//  std::string run_log_name_ = log_dir + "run_time_log.csv";
//  Timer::DumpIntoFile(run_log_name_);

  LOG(INFO) << "finish done";
}

// private
template <typename T>
void lio_test::SetPoseStamp(T &out) {
  out.pose.position.x = state_point_.pos(0);
  out.pose.position.y = state_point_.pos(1);
  out.pose.position.z = state_point_.pos(2);
  out.pose.orientation.x = state_point_.rot.coeffs()[0];
  out.pose.orientation.y = state_point_.rot.coeffs()[1];
  out.pose.orientation.z = state_point_.rot.coeffs()[2];
  out.pose.orientation.w = state_point_.rot.coeffs()[3];
}

SopSE3 lio_test::State2SE3(state_ikfom state){
  SopSE3 se_3 = SopSE3(state.rot, state.pos);
  return se_3;
}

void lio_test::PointBodyToWorld(const PointType *pi, PointType *const po) {
  Vec3d p_body(pi->x, pi->y, pi->z);
  Vec3d p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) +
                       state_point_.pos);

  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
}

void lio_test::PointBodyToWorld(const Vec3f &pi, PointType *const po) {
  Vec3d p_body(pi.x(), pi.y(), pi.z());
  Vec3d p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) +
                       state_point_.pos);

  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = std::abs(po->z);
}

void lio_test::PointBodyLidarToIMU(PointType const *const pi, PointType *const po) {
  Vec3d p_body_lidar(pi->x, pi->y, pi->z);
  Vec3d p_body_imu(state_point_.offset_R_L_I * p_body_lidar + state_point_.offset_T_L_I);

  po->x = p_body_imu(0);
  po->y = p_body_imu(1);
  po->z = p_body_imu(2);
  po->intensity = pi->intensity;
}

void lio_test::SopSE3ToTransOrientation(SopSE3 &se_3, Vec3d &trans, Vec4d &ori){
  trans.x() = se_3.translation().x();
  trans.y() = se_3.translation().y();
  trans.z() = se_3.translation().z();
  ori.x() = se_3.so3().unit_quaternion().x();
  ori.y() = se_3.so3().unit_quaternion().y();
  ori.z() = se_3.so3().unit_quaternion().z();
  ori.w() = se_3.so3().unit_quaternion().w();
}

void lio_test::SopSE3ToPose(SopSE3 se_3, geometry_msgs::Pose &pose){
  pose.position.x = se_3.translation().x();
  pose.position.y = se_3.translation().y();
  pose.position.z = se_3.translation().z();
  pose.orientation.x = se_3.so3().unit_quaternion().x();
  pose.orientation.y = se_3.so3().unit_quaternion().y();
  pose.orientation.z = se_3.so3().unit_quaternion().z();
  pose.orientation.w = se_3.so3().unit_quaternion().w();
}

void lio_test::MapIncremental(){
  PointVector points_to_add;
  PointVector point_no_need_down_sample;

  unsigned long cur_pts = scan_down_body_->size();
  points_to_add.reserve(cur_pts);
  point_no_need_down_sample.reserve(cur_pts);

  std::vector<size_t> index(cur_pts);
  for (size_t i = 0; i < cur_pts; ++i) {
    index[i] = i;
  }

  std::for_each(std::execution::unseq, index.begin(), index.end(), [&](const size_t &i) {
    /* transform to world frame */
    PointBodyToWorld(&(scan_down_body_->points[i]), &(scan_down_world_->points[i]));

    /* decide if need add to map */
    PointType &point_world = scan_down_world_->points[i];
    if (!nearest_points_[i].empty() && flg_EKF_inited_) {
      const PointVector &points_near = nearest_points_[i];

      Eigen::Vector3f center =
          ((point_world.getVector3fMap() / filter_size_map_min_).array().floor() + 0.5) * filter_size_map_min_;

      Eigen::Vector3f dis_2_center = points_near[0].getVector3fMap() - center;

      if (fabs(dis_2_center.x()) > 0.5 * filter_size_map_min_ &&
          fabs(dis_2_center.y()) > 0.5 * filter_size_map_min_ &&
          fabs(dis_2_center.z()) > 0.5 * filter_size_map_min_) {
        point_no_need_down_sample.emplace_back(point_world);
        return;
      }

      bool need_add = true;
      float dist = calc_dist(point_world.getVector3fMap(), center);
      if (points_near.size() >= options::NUM_MATCH_POINTS) {
        for (int read_i = 0; read_i < options::NUM_MATCH_POINTS; read_i++) {
          if (calc_dist(points_near[read_i].getVector3fMap(), center) < dist + 1e-6) {
            need_add = false;
            break;
          }
        }
      }
      if (need_add) {
        points_to_add.emplace_back(point_world);
      }
    } else {
      points_to_add.emplace_back(point_world);
    }
  });

  if(nn_type_ == nearest_neighbor_type::IKD_TREE){
    ikd_tree_.Add_Points(points_to_add, true);
    ikd_tree_.Add_Points(point_no_need_down_sample, false);
  } else if(nn_type_ == nearest_neighbor_type::IVOX){
    ivox_->AddPoints(points_to_add);
    ivox_->AddPoints(point_no_need_down_sample);
  }
}

void lio_test::SubAndPubToROS(ros::NodeHandle &nh){
  // ROS subscribe initialization
  std::string lidar_topic, imu_topic, rtk_topic;
  nh.param<std::string>("common/lid_topic", lidar_topic, "/livox/lidar");
  nh.param<std::string>("common/imu_topic", imu_topic, "/livox/imu");
  nh.param<std::string>("common/rtk_topic", rtk_topic, "/fix");

  if (preprocess_->GetLidarType() == LidarType::AVIA) {
    sub_pcl_ = nh.subscribe<livox_ros_driver::CustomMsg>(lidar_topic, 200000, [this](const livox_ros_driver::CustomMsg::ConstPtr &msg) { LivoxPCLCallBack(msg); });
  } else {
    sub_pcl_ = nh.subscribe<sensor_msgs::PointCloud2>(lidar_topic, 200000, [this](const sensor_msgs::PointCloud2::ConstPtr &msg) { StandardPCLCallBack(msg); });
  }
  sub_imu_ = nh.subscribe<sensor_msgs::Imu>(imu_topic, 200000,[this](const sensor_msgs::Imu::ConstPtr &msg) { IMUCallBack(msg); });
  sub_rtk_ = nh.subscribe<sensor_msgs::NavSatFix>(rtk_topic, 200000,[this](const sensor_msgs::NavSatFix::ConstPtr &msg) { RTKCallBack(msg); });
  loop_wall_timer_ = nh.createWallTimer(ros::WallDuration(1.0/lp_closure_frequency_), [this](const ros::WallTimerEvent&) {LoopClosureCallback();});
  graph_wall_timer_ = nh.createWallTimer(ros::WallDuration(1.0/50.0), [this](const ros::WallTimerEvent&) {GrapheOptCallback();});

  // ROS publisher init
  path_.header.stamp = ros::Time::now();
  path_.header.frame_id = world_frame_id_;
  opt_path_.header.frame_id = world_frame_id_;
  rtk_path_.header.frame_id = world_frame_id_;
  odometry_.header.frame_id = world_frame_id_;
  odometry_.child_frame_id = imu_frame_id_;

  pub_laser_cloud_world_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100000);
  pub_laser_cloud_body_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_body", 100000);
  pub_odom_ = nh.advertise<nav_msgs::Odometry>("/Odometry", 100);
  pub_path_ = nh.advertise<nav_msgs::Path>("/path", 100);
  pub_opt_path_ = nh.advertise<nav_msgs::Path>("/opt_path", 100);
  pub_rtk_path_ = nh.advertise<nav_msgs::Path>("/rtk_path", 100);
  pub_loop_ = nh.advertise<visualization_msgs::MarkerArray>("/loop_vis", 100);

  cur_loop_map_ = nh.advertise<sensor_msgs::PointCloud2>("/cur_loop_map", 100);
  pre_loop_map_ = nh.advertise<sensor_msgs::PointCloud2>("/pre_loop_map", 100);
}

bool lio_test::InitParamsFromROS(ros::NodeHandle &nh){
  // get params from param server
  int lidar_type, nn_type, ivox_nearby_type;
  double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov;
  std::vector<double> rtk_ext_t = {0.0, 0.0, 0.0}, rtk_ext_r = {0.0, 0.0, 0.0};

  nh.param<bool>("common/time_sync_en", time_sync_en_, false);
  nh.param<std::string>("common/dataset", dataset_, "unset_dataset_name");
  nh.param<bool>("path_save_en", traj_save_en_, true);
  nh.param<bool>("publish/scan_publish_en", scan_pub_en_, true);
  nh.param<bool>("publish/dense_publish_en", dense_pub_en_, false);
  nh.param<bool>("publish/scan_bodyframe_pub_en", scan_body_pub_en_, true);
  nh.param<std::string>("publish/tf_imu_frame", imu_frame_id_, "body");
  nh.param<std::string>("publish/tf_world_frame", world_frame_id_, "camera_init");
  nh.param<bool>("output_debug_en", output_debug_en_, false);

  nh.param<int>("max_iteration", options::NUM_MAX_ITERATIONS, 4);
  nh.param<std::string>("map_file_path", map_file_path_, "");
  nh.param<float>("filter_size_surf", filter_size_surf_min_, 0.5);
  nh.param<float>("filter_size_map", filter_size_map_min_, 0.0);
  nh.param<double>("cube_side_length", cube_len_, 200);
  nh.param<float>("mapping/det_range", det_range_, 300.f);
  nh.param<double>("mapping/gyr_cov", gyr_cov, 0.1);
  nh.param<double>("mapping/acc_cov", acc_cov, 0.1);
  nh.param<double>("mapping/b_gyr_cov", b_gyr_cov, 0.0001);
  nh.param<double>("mapping/b_acc_cov", b_acc_cov, 0.0001);
  nh.param<double>("preprocess/blind", preprocess_->Blind(), 0.01);
  nh.param<float>("preprocess/time_scale", preprocess_->TimeScale(), 1e-3);
  nh.param<int>("preprocess/lidar_type", lidar_type, 1);
  nh.param<int>("preprocess/scan_line", preprocess_->NumScans(), 16);
  nh.param<int>("point_filter_num", preprocess_->PointFilterNum(), 2);
  nh.param<bool>("feature_extract_enable", preprocess_->FeatureEnabled(), false);
  nh.param<bool>("mapping/extrinsic_est_en", extrinsic_est_en_, true);
  nh.param<bool>("pcd_save/pcd_save_en", pcd_save_en_, false);
  nh.param<int>("pcd_save/interval", pcd_save_interval_, -1);
  nh.param<std::vector<double>>("mapping/extrinsic_T", extrinT_, std::vector<double>());
  nh.param<std::vector<double>>("mapping/extrinsic_R", extrinR_, std::vector<double>());

  nh.param<int>("nearest_neighbor_type", nn_type, 1);
  nh.param<float>("ivox_grid_resolution", ivox_options_.resolution_, 0.2);
  nh.param<int>("ivox_nearby_type", ivox_nearby_type, 18);
  nh.param<float>("esti_plane_threshold", options::ESTI_PLANE_THRESHOLD, 0.1);

  // loop closure
  nh.param("loop_closure/loop_closure_frequency", lp_closure_frequency_, 50.0);
  nh.param("loop_closure/loop_closure_enable", lp_closure_enable_, true);
  nh.param("loop_closure/loop_sparse_enable", lp_sparse_enable_, true);
  nh.param("loop_closure/graph_iter_num", graph_iter_num_, 10);
  nh.param("loop_closure/history_time_threshold", history_time_th_, 60.0);
  nh.param("loop_closure/lp_distance_threshold", lp_dis_th_, 20.0);
  nh.param("loop_closure/lp_delta_trans", lp_delta_trans_, 5.0);
  nh.param("loop_closure/lp_delta_degree", lp_delta_degree_, 45.0);
  nh.param("loop_closure/lp_ndt_trans_score_threshold", lp_ndt_trans_score_th_, 5.0);
  nh.param("loop_closure/lp_ndt_fitness_score_threshold", lp_ndt_fitness_score_th, 1.0);
  nh.param("loop_closure/lp_pose_noise", lp_pos_noise_, 0.01);
  nh.param("loop_closure/lp_angle_noise", lp_ang_noise_, 0.05);
  nh.param("loop_closure/kf_num_sub_map", kf_num_sub_map_, 10);
  nh.param("loop_closure/min_id_threshold", min_id_th_, 20);
  nh.param("loop_closure/skip_id", skip_id_, 5);

  // rtk trans
  nh.param("rtk_trans/extrinsic_T", rtk_ext_t, std::vector<double>());
  nh.param("rtk_trans/extrinsic_R", rtk_ext_r, std::vector<double>());

  LOG(INFO) << "lidar_type " << lidar_type;
  if (lidar_type == 1) {
    preprocess_->SetLidarType(LidarType::AVIA);
    LOG(INFO) << "Using AVIA Lidar";
  } else if (lidar_type == 2) {
    preprocess_->SetLidarType(LidarType::VELO32);
    LOG(INFO) << "Using Velodyne 32 Lidar";
  } else if (lidar_type == 3) {
    preprocess_->SetLidarType(LidarType::OUST64);
    LOG(INFO) << "Using OUST 64 Lidar";
  } else {
    LOG(WARNING) << "unknown lidar_type";
    return false;
  }

  if (ivox_nearby_type == 0) {
    ivox_options_.nearby_type_ = IVoxType::NearbyType::CENTER;
  } else if (ivox_nearby_type == 6) {
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY6;
  } else if (ivox_nearby_type == 18) {
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
  } else if (ivox_nearby_type == 26) {
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY26;
  } else {
    LOG(WARNING) << "unknown ivox_nearby_type, use NEARBY18";
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
  }

  if (nn_type == 1) {
    nn_type_ = nearest_neighbor_type::IKD_TREE;
    LOG(INFO) << "Using IKD_TREE as nearest neighbor type";
  } else if (nn_type == 2) {
    nn_type_ = nearest_neighbor_type::IVOX;
    LOG(INFO) << "Using IVOX as nearest neighbor type";
  } else {
    LOG(WARNING) << "unknown nearest neighbor type";
    return false;
  }

  voxel_scan_.setLeafSize(filter_size_surf_min_, filter_size_surf_min_, filter_size_surf_min_);

  Vec3d lidar_T_wrt_IMU = VecFromArray<double>(extrinT_);
  Mat3d lidar_R_wrt_IMU = MatFromArray<double>(extrinR_);

  Eigen::Matrix<double, 3, 1> euler(rtk_ext_r[0], rtk_ext_r[1], rtk_ext_r[2] * math::kDEG2RAD);
  Mat3d R = RpyToRotM2<double>(euler[0], euler[1], euler[2]);
  Vec3d t = {rtk_ext_t[0], rtk_ext_t[1], rtk_ext_t[2]};
  T_lidar2rtk_ = SopSE3(R, t);

  p_imu_->SetExtrinsic(lidar_T_wrt_IMU, lidar_R_wrt_IMU);
  p_imu_->SetGyrCov(Vec3d(gyr_cov, gyr_cov, gyr_cov));
  p_imu_->SetAccCov(Vec3d(acc_cov, acc_cov, acc_cov));
  p_imu_->SetGyrBiasCov(Vec3d(b_gyr_cov, b_gyr_cov, b_gyr_cov));
  p_imu_->SetAccBiasCov(Vec3d(b_acc_cov, b_acc_cov, b_acc_cov));
  return true;
}

void lio_test::LoopGraphInit(){
  using BlockSolverType = g2o::BlockSolverX;
  using LinearSolverType = g2o::LinearSolverCholmod<BlockSolverType::PoseMatrixType>;
  auto* solver = new g2o::OptimizationAlgorithmLevenberg(
      g2o::make_unique<BlockSolverType>(g2o::make_unique<LinearSolverType>()));

  optimizer_.setAlgorithm(solver);
}

void lio_test::LoopGraphReset(){
  vertices_.clear();
  lidar_edge_.clear();
  loop_edge_.clear();
  optimizer_.clear();
}

void lio_test::KfQueueUpdate(){
  temp_kf_queue_mtx_.lock();
  for (const auto& iter : temp_frame_ptr_buffer_) {
    temp_frame_ptr_deque_.push_back(iter);
    SopSE3 pose;
    if(opt_pose_time_.empty()){
      pose = iter->opti_pose;
    } else{
      pose = opt_pose_time_.back().opti_pose * iter->relative_pose;
    }
    PoseTime opt_pose_time(iter->timestamp,iter->opti_pose);
    opt_pose_time_.push_back(opt_pose_time);
    opt_pose_update_ = true;
  }
  temp_frame_ptr_buffer_.clear();
  opt_pose_size_ = opt_pose_time_.size();
  temp_kf_queue_mtx_.unlock();
}

bool lio_test::DetectLoopCandidates(LoopCandidate &lc){
  if(frame_ptr_buffer_.size() < 5){
    return false;
  }
  KeyFrameInfoPtr cur_frame = frame_ptr_buffer_.back();
  if(cur_frame->keyframe_undistort == nullptr){
    return false;
  }
  // 避免回环点太集中
  SopSE3 current_pose = cur_frame->ori_pose;
  SopSE3 delta_pose = last_loop_pose_.inverse() * current_pose;
  if (delta_pose.translation().norm() <= lp_delta_trans_ &&
      delta_pose.so3().log().norm() <= math::deg2rad(lp_delta_degree_)) {
    return false;
  }

  IdType cur_id = cur_frame->id;
  double cur_time = cur_frame->timestamp;

  std::vector<LoopCandidate> loop_temp;
  for(int i = (int)frame_ptr_buffer_.size() -1; i > 0; i = i - skip_id_){
    KeyFrameInfoPtr pre_frame = frame_ptr_buffer_[i];

    if(pre_frame->keyframe_undistort == nullptr){
      continue;
    }
    // if the id too near, continue
    if(cur_id - pre_frame->id < min_id_th_){
      continue;
    }
    // if the time too near, continue
    if(cur_time - pre_frame->timestamp < history_time_th_){
      continue;
    }
    Vec3d dt = cur_frame->ori_pose.translation() - pre_frame->ori_pose.translation();
    double t2d = dt.head<2>().norm();  // x-y distance
    double dis_time = abs(cur_time - pre_frame->timestamp);  // x-y time
    if(t2d > lp_dis_th_){
      continue;
    }
    LoopCandidate c;
    c.cur_id = cur_id;
    c.pre_id = pre_frame->id;
    c.cur_pose = cur_frame->ori_pose;
    c.pre_pose = pre_frame->ori_pose ;
    c.cur_timestamp = cur_frame->timestamp;
    c.distance_ = t2d;
    c.dis_time_ = dis_time;
    loop_temp.push_back(c);

//    if(loop_temp.size() >= 10){
//      break;
//    }
  }

  if(loop_temp.empty()){
    return false;
  }
  std::sort(loop_temp.begin(), loop_temp.end(), [](const LoopCandidate& a, const LoopCandidate& b) {
    return a.distance_ < b.distance_;
  });
  lc = loop_temp.front();
  last_loop_pose_ = current_pose;
  return true;
}

bool lio_test::ComputeLoop(LoopCandidate &lc){
  KeyFrameInfoPtr cur_frame, pre_frame;
  cur_frame = frame_ptr_buffer_[lc.cur_id];
  pre_frame = frame_ptr_buffer_[lc.pre_id];

  auto build_submap = [this](int given_id) -> CloudPtr {
    CloudPtr submap(new PointCloudType);
    int kf_num = 0;
    for(int i = given_id; i > 0; --i){
      KeyFrameInfoPtr kf = frame_ptr_buffer_[i];
      if(kf->keyframe_undistort == nullptr){
        continue;
      }
      // 转到pre pose坐标系下
      *submap += *kf->keyframe_undistort;

      kf_num++;
      if(kf_num >= kf_num_sub_map_){
        break;
      }
    }

    kf_num = 0;
    for (int i = given_id+1; i < frame_ptr_buffer_.size(); ++i) {
      KeyFrameInfoPtr kf = frame_ptr_buffer_[i];
      if(kf->keyframe_undistort == nullptr){
        continue;
      }
      // 转到pre pose坐标系下
      *submap += *kf->keyframe_undistort;

      kf_num++;
      if(kf_num >= kf_num_sub_map_){
        break;
      }
    }
    return submap;
  };

  SopSE3 Twb = cur_frame->ori_pose.inverse();
  CloudPtr cloud_trans(new PointCloudType);
  pcl::transformPointCloud(*cur_frame->keyframe_undistort, *cloud_trans, Twb.matrix());
  const CloudPtr& cur_sub_map = cloud_trans;

  SopSE3 preTwb = pre_frame->ori_pose.inverse();
  auto sub_map = build_submap((int)pre_frame->id);
  CloudPtr pre_cloud_trans(new PointCloudType);
  pcl::transformPointCloud(*sub_map, *pre_cloud_trans, preTwb.matrix());
  const CloudPtr& pre_sub_map = pre_cloud_trans;

  if (pre_sub_map->empty() || cur_sub_map == nullptr) {
    lc.ndt_score_ = 0;
    return false;
  }

  sensor_msgs::PointCloud2 laserCloudmsg;
  pcl::toROSMsg(*cur_sub_map, laserCloudmsg);
  laserCloudmsg.header.stamp = ros::Time().fromSec(cur_frame->timestamp);
  laserCloudmsg.header.frame_id = imu_frame_id_;
  cur_loop_map_.publish(laserCloudmsg);

  sensor_msgs::PointCloud2 laserCloudmsg1;
  pcl::toROSMsg(*pre_sub_map, laserCloudmsg1);
  laserCloudmsg1.header.stamp = ros::Time().fromSec(pre_frame->timestamp);
  laserCloudmsg1.header.frame_id = imu_frame_id_;
  pre_loop_map_.publish(laserCloudmsg1);

  Mat4f Tw2 = (frame_ptr_buffer_[pre_frame->id]->ori_pose.inverse() * cur_frame->ori_pose).matrix().cast<float>();

  /// 不同分辨率下的匹配
  pcl::NormalDistributionsTransform<PointType, PointType> ndt;
  ndt.setTransformationEpsilon(0.05);
  ndt.setStepSize(0.5);
  ndt.setMaximumIterations(40);
  CloudPtr output(new PointCloudType);
  std::vector<double> res{10.0, 5.0, 4.0, 3.0};
  Timer::Evaluate([&]() {
    for (auto& r : res) {
      ndt.setResolution(r);
      ndt.setStepSize(r*0.1);
      auto rough_map1 = VoxelCloud(pre_sub_map, r * 0.1);
      auto rough_map2 = VoxelCloud(cur_sub_map, r * 0.1);
      ndt.setInputTarget(rough_map1);
      ndt.setInputSource(rough_map2);

      ndt.align(*output, Tw2);
      Tw2 = ndt.getFinalTransformation();
    }
  }, "Loop align time:");


  Mat4d T = Tw2.cast<double>();
  Quatd q(T.block<3, 3>(0, 0));
  q.normalize();
  Vec3d t = T.block<3, 1>(0, 3);
  lc.T_cf_pf = SopSE3(q, t);
  lc.ndt_score_ = ndt.getTransformationProbability();

  if(!ndt.hasConverged()){
    DebugOutput([&, this](){
      LOG(INFO) << "loop candidate align ndt not converged.";
    });
    LOG(INFO) << "loop candidate align ndt not converged.";
    return false;
  }

  if(ndt.getFitnessScore() > lp_ndt_fitness_score_th){
    DebugOutput([&, this](){
      LOG(INFO) << "loop candidate fitnessScore too large, score: " << ndt.getFitnessScore();
    });
    LOG(INFO) << "loop candidate fitnessScore too large, score: " << ndt.getFitnessScore();
    return false;
  }
  if(lc.ndt_score_ < lp_ndt_trans_score_th_){
    DebugOutput([&, this](){
      LOG(INFO) << "loop candidate align ndt trans_score too small, score: " << lc.ndt_score_;
    });
    LOG(INFO) << "loop candidate align ndt trans_score too small, score: " << lc.ndt_score_;
    return false;
  }
  loop_closure_deque_.push_back(lc);
  VisualizeLoopClosure(lc);
  return true;
}

void lio_test::LoopGreedySelect(LoopCandidate &lc){
  if(loop_closure_deque_.size() == 1){
    lc = loop_closure_deque_.front();
    loop_closure_deque_.pop_front();
    return;
  }
  std::vector<LoopCandidate> loops;
  std::vector<unsigned long> lp_id_dis;
  std::vector<double> lp_scores;
  unsigned long all_id_dis = 0;
  double all_lp_scores = 0;

  while (!loop_closure_deque_.empty()){
    LoopCandidate loop = loop_closure_deque_.front();
    loops.emplace_back(loop);
    loop_closure_deque_.pop_front();

    all_id_dis += loop.cur_id - loop.pre_id;
    all_lp_scores += loop.ndt_score_;

    lp_id_dis.push_back(loop.cur_id - loop.pre_id);
    lp_scores.push_back(loop.ndt_score_);
  }

  int max_index = 0;
  double max_weight = 0;
  for(int i = 0; i < loops.size(); i++){
    double weight = (double)lp_id_dis[i] / (double)all_id_dis + lp_scores[i] / all_lp_scores;
    if(weight > max_weight){
      weight = max_weight;
      max_index = i;
    }
  }
  lc = loops[max_index];
}

void lio_test::AddVertices(LoopCandidate &lc){
  if(lc.pre_id >= lc.cur_id){
    LOG(INFO) << "Loop id is error, pre_id: " << lc.pre_id << " cur_id: " << lc.cur_id;
    return;
  }

  for (IdType i = lc.pre_id; i <= lc.cur_id; ++i) {
    // make g2o vertex for this kf
    auto kf = frame_ptr_buffer_[i];
    auto v = new VertexPose();
    v->setId((int)(kf->id - lc.pre_id));
    if(kf->id == lc.pre_id){
      v->setFixed(true);
    }
    v->setEstimate(frame_ptr_buffer_[lc.pre_id]->opti_pose.inverse() * kf->opti_pose);

    optimizer_.addVertex(v);
    vertices_.emplace((int)kf->id - lc.pre_id, v);
  }
  DebugOutput([&, this](){
    LOG(INFO) << "vertex: " << vertices_.size();
  });
}

void lio_test::AddLidarEdges(LoopCandidate &lc){
  const double lidar_ang_noise = lidar_ang_noise_ * math::kDEG2RAD;  // 回环观测的噪声
  Mat3d info_pos = Mat3d::Identity() * 1.0 / (lidar_pos_noise_ * lidar_pos_noise_);
  Mat3d info_ang = Mat3d::Identity() * 1.0 / (lidar_ang_noise * lidar_ang_noise);
  Mat6d info_all = Mat6d::Identity();
  info_all.block<3, 3>(0, 0) = info_pos;
  info_all.block<3, 3>(3, 3) = info_ang;

  for (int i = (int)lc.pre_id; i < lc.cur_id; ++i) {
    int i_next = i + 1;

    // 添加iter和iter_next之间的相邻运动
    auto edge = new EdgeRelativeMotion(vertices_.at(i - lc.pre_id), vertices_.at(i_next - lc.pre_id),
                                       frame_ptr_buffer_[i]->opti_pose.inverse() * frame_ptr_buffer_[i_next]->opti_pose);
    edge->setInformation(info_all);
    optimizer_.addEdge(edge);
    lidar_edge_.emplace_back(edge);

    if (i_next == lc.cur_id) {
      break;
    }
  }
  DebugOutput([&, this](){
    LOG(INFO) << "lidar edges: " << lidar_edge_.size();
  });
}

void lio_test::AddLoopEdges(LoopCandidate &lc){
  const double loop_ang_noise = lp_ang_noise_ * math::kDEG2RAD;  // 回环观测的噪声
  Mat3d info_pos = Mat3d::Identity() * 1.0 / (lp_pos_noise_ * lp_pos_noise_);
  Mat3d info_ang = Mat3d::Identity() * 1.0 / (loop_ang_noise * loop_ang_noise);
  Mat6d info_all = Mat6d::Identity();
  info_all.block<3, 3>(0, 0) = info_pos;
  info_all.block<3, 3>(3, 3) = info_ang;

  auto edge = new EdgeRelativeMotion(vertices_.at(0), vertices_.at(lc.cur_id - lc.pre_id), lc.T_cf_pf);
  edge->setInformation(info_all);
  auto rk = new g2o::RobustKernelCauchy();
  rk->setDelta(lp_robust_kernel_th_);
  edge->setRobustKernel(rk);
  optimizer_.addEdge(edge);
  loop_edge_.emplace_back(edge);
}

void lio_test::GraphOptimizeSolve(LoopCandidate &lc){
  // Open debug info outputting to terminal
  optimizer_.setVerbose(false);
  optimizer_.initializeOptimization(0);

  Timer::Evaluate([&]() {optimizer_.optimize(graph_iter_num_); }, "Graph Optimization time:");

  kf_buf_mtx_.lock();
  frame_ptr_buffer_[lc.pre_id]->opti_pose =
      frame_ptr_buffer_[lc.pre_id]->opti_pose * vertices_[0]->estimate();
  for (int i = 1; i < vertices_.size(); ++i){
    frame_ptr_buffer_[i + lc.pre_id]->opti_pose =
        frame_ptr_buffer_[lc.pre_id]->opti_pose * vertices_[i]->estimate();
    frame_ptr_buffer_[i + lc.pre_id]->relative_pose =
        frame_ptr_buffer_[i + lc.pre_id - 1]->opti_pose.inverse() *
        frame_ptr_buffer_[i + lc.pre_id]->opti_pose;
    if(i + lc.pre_id == lc.cur_id){
      break;
    }
  }

  for(int i = 1; i <= frame_ptr_buffer_.size(); ++i){
    frame_ptr_buffer_[i]->opti_pose = frame_ptr_buffer_[i-1]->opti_pose *
                                      frame_ptr_buffer_[i]->relative_pose;

    opt_pose_time_[i].timestamp = frame_ptr_buffer_[i]->timestamp;
    opt_pose_time_[i].opti_pose = frame_ptr_buffer_[i]->opti_pose;

    if(i == frame_ptr_buffer_.back()->id){
      break;
    }
  }

  opt_pose_update_ = true;
  kf_buf_mtx_.unlock();
}

void lio_test::SaveG2O(const std::string& file_name){
  std::ofstream fout(file_name);
  for (auto& v : vertices_) {
    v.second->write(fout);
  }

  for (auto& e : lidar_edge_) {
    e->write(fout);
  }
  for (auto& e : loop_edge_) {
    e->write(fout);
  }
  LOG(INFO) << "Write pcd file to open: " << file_name;
  fout.close();
}

void lio_test::SaveLoopPath(const std::string& file_name, LoopCandidate &lc){
  std::ofstream fout(file_name);
  fout << "***** pose vertice *****";
  fout << "# id x y z ori_x ori_y ori_z ori_w";
  for (auto& v : vertices_) {
    SopSE3 lp_se3 = v.second->estimate();
    Vec3d trans;
    Vec4d ori;
    SopSE3ToTransOrientation(lp_se3, trans, ori);

    fout << "\n" << "id: " << lc.pre_id + v.second->id() << " "
         << trans.x() << " " << trans.y() << " " << trans.z();
    fout << " " << ori.x() << " " << ori.y() << " " << ori.z() << " " << ori.w();
  }

  int i = 0;
  fout << "\n***** lidar edge *****";
  for (auto& e : lidar_edge_) {
    SopSE3 lp_se3 = e->measurement();
    Vec3d trans;
    Vec4d ori;
    SopSE3ToTransOrientation(lp_se3, trans, ori);

    fout << "\n" << "id: " << lc.pre_id + i << " "
         << trans.x() << " " << trans.y() << " " << trans.z();
    fout << " " << ori.x() << " " << ori.y() << " " << ori.z() << " " << ori.w();
    i++;
  }

  fout << "\n***** lop edge *****";
  for (auto& e : loop_edge_) {
    SopSE3 lp_se3 = e->measurement();
    Vec3d trans;
    Vec4d ori;
    SopSE3ToTransOrientation(lp_se3, trans, ori);

    fout << "\n" << "pre id: " << lc.pre_id << " "
         << trans.x() << " " << trans.y() << " " << trans.z();
    fout << " " << ori.x() << " " << ori.y() << " " << ori.z() << " " << ori.w();
  }

  fout.close();
}

void lio_test::SaveLoopPath(const std::string& file_name){
  std::ofstream fout(file_name);
  fout << "***** pose vertice *****";
  for (auto& v : vertices_) {
    SopSE3 lp_se3 = v.second->estimate();
    Vec3d trans;
    Vec4d ori;
    SopSE3ToTransOrientation(lp_se3, trans, ori);

    fout << "\n" << trans.x() << " " << trans.y() << " " << trans.z();
    fout << " " << ori.x() << " " << ori.y() << " " << ori.z() << " " << ori.w();
  }

  fout << "\n***** lidar edge *****";
  for (auto& e : lidar_edge_) {
    SopSE3 lp_se3 = e->measurement();
    Vec3d trans;
    Vec4d ori;
    SopSE3ToTransOrientation(lp_se3, trans, ori);

    fout << "\n" << trans.x() << " " << trans.y() << " " << trans.z();
    fout << " " << ori.x() << " " << ori.y() << " " << ori.z() << " " << ori.w();
  }

  fout << "\n***** lop edge *****";
  for (auto& e : loop_edge_) {
    SopSE3 lp_se3 = e->measurement();
    Vec3d trans;
    Vec4d ori;
    SopSE3ToTransOrientation(lp_se3, trans, ori);

    fout << "\n" << trans.x() << " " << trans.y() << " " << trans.z();
    fout << " " << ori.x() << " " << ori.y() << " " << ori.z() << " " << ori.w();
  }

  fout.close();
}

} // namespace faster_lio