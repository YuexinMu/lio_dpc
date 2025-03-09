//
// Created by myx on 2024/9/28.
//

#include <pcl/common/transforms.h>
#include <pcl/registration/ndt.h>

#include "lp_detect/lp_detect.h"
#include "common/utils.h"
#include "common/lidar_utils.h"

namespace faster_lio{

loop_closure_detect::loop_closure_detect(ros::NodeHandle &nh, bool output_debug){
  // loop closure
  nh.param("loop_closure/loop_closure_frequency", lp_closure_frequency_, 50.0);
  nh.param("loop_closure/loop_closure_enable", lp_closure_enable_, true);
  nh.param("loop_closure/graph_iter_num", graph_iter_num_, 10);
  nh.param("loop_closure/history_time_threshold", history_time_th_, 60.0);
  nh.param("loop_closure/lp_distance_threshold", lp_dis_th_, 20.0);
  nh.param("loop_closure/lp_ndt_trans_score_threshold", lp_ndt_trans_score_th_, 5.0);
  nh.param("loop_closure/lp_ndt_fitness_score_threshold", lp_ndt_fitness_score_th, 1.0);
  nh.param("loop_closure/kf_num_sub_map", kf_num_sub_map_, 10);
  nh.param("loop_closure/min_id_threshold", min_id_th_, 20);
  nh.param("loop_closure/skip_id", skip_id_, 5);

  output_debug_en_ = output_debug;
}

bool loop_closure_detect::DetectLoopCandidates(LoopCandidate &lc){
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
  if (delta_pose.translation().norm() <= 5.0 &&
      delta_pose.so3().log().norm() <= math::deg2rad(45.0)) {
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
    c.pre_pose = pre_frame->ori_pose;
    c.cur_timestamp = cur_frame->timestamp;
    c.distance_ = t2d;
    c.dis_time_ = dis_time;
    loop_temp.push_back(c);

    if(loop_temp.size() >= 10){
      break;
    }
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

bool loop_closure_detect::ComputeLoop(LoopCandidate &lc){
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
      SopSE3 Twb = frame_ptr_buffer_[given_id]->ori_pose.inverse() * kf->ori_pose;
      CloudPtr cloud_trans(new PointCloudType);
      pcl::transformPointCloud(*kf->keyframe_undistort, *cloud_trans, Twb.matrix());
      *submap += *cloud_trans;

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
      SopSE3 Twb = frame_ptr_buffer_[given_id]->ori_pose.inverse() * kf->ori_pose;
      CloudPtr cloud_trans(new PointCloudType);
      pcl::transformPointCloud(*kf->keyframe_undistort, *cloud_trans, Twb.matrix());
      *submap += *cloud_trans;

      kf_num++;
      if(kf_num >= kf_num_sub_map_){
        break;
      }
    }
    return submap;
  };

  auto pre_sub_map = build_submap((int)pre_frame->id);
  CloudPtr cur_sub_map = cur_frame->keyframe_undistort;

  if (pre_sub_map->empty() || cur_sub_map == nullptr) {
    lc.ndt_score_ = 0;
    return false;
  }

  pcl::NormalDistributionsTransform<PointType, PointType> ndt;
  ndt.setTransformationEpsilon(0.05);
  ndt.setStepSize(0.7);
  ndt.setMaximumIterations(40);

  Mat4f Tw2 = (frame_ptr_buffer_[pre_frame->id]->ori_pose.inverse() * cur_frame->ori_pose).matrix().cast<float>();

  /// 不同分辨率下的匹配
  CloudPtr output(new PointCloudType);
  std::vector<double> res{10.0, 5.0, 4.0, 3.0};
  Timer::Evaluate([&]() {
    for (auto& r : res) {
      ndt.setResolution(r);
      auto rough_map1 = VoxelCloud(pre_sub_map, r * 0.1);
      auto rough_map2 = VoxelCloud(cur_sub_map, r * 0.1);
      ndt.setInputTarget(rough_map1);
      ndt.setInputSource(rough_map2);

      ndt.align(*output, Tw2);
      Tw2 = ndt.getFinalTransformation();
    }
  }, "Loop ndt align.");


  Mat4d T = Tw2.cast<double>();
  Quatd q(T.block<3, 3>(0, 0));
  q.normalize();
  Vec3d t = T.block<3, 1>(0, 3);
  lc.T_cf_pf = SopSE3(q, t);
  lc.ndt_score_ = ndt.getTransformationProbability();

  if(!ndt.hasConverged() || ndt.getFitnessScore() > lp_ndt_fitness_score_th){
    DebugOutput([&, this](){
      LOG(INFO) << "loop candidate align ndt not converged or FitnessScore too large, score: " << ndt.getFitnessScore();
    });
    return false;
  }
  if(lc.ndt_score_ < lp_ndt_trans_score_th_){
    DebugOutput([&, this](){
      LOG(INFO) << "loop candidate align ndt trans_score too small, score: " << lc.ndt_score_;
    });
    return false;
  }

  DebugOutput([&, this](){
    LOG(INFO) << "Get loop closure, cur id: " << lc.cur_id << ", pre id: " << lc.pre_id;
  });
  return true;
}

template <class F>
void loop_closure_detect::DebugOutput(F&& func){
  if(output_debug_en_){
    std::forward<F>(func)();
  }
}


}
