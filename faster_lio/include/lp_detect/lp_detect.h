//
// Created by myx on 2024/9/28.
//

#pragma once

#include <ros/ros.h>

#include "common/common_lib.h"

namespace faster_lio{

struct LoopCandidate {
  LoopCandidate(){}
  LoopCandidate(IdType id1, IdType id2) : cur_id(id1), pre_id(id2){}

  // cur_id > pre_id
  IdType cur_id = 0;
  IdType pre_id = 0;

  SopSE3 pre_pose;
  SopSE3 cur_pose;
  // the transform between pre frame and cur frame, T_curFrame_preFrame
  SopSE3 T_cf_pf;

  double cur_timestamp = 0;
  double distance_;
  double dis_time_;
  double ndt_score_ ;
};

class loop_closure_detect{

public:
  loop_closure_detect(ros::NodeHandle &nh, bool output_debug = false);
  ~loop_closure_detect() = default;

  bool DetectLoopCandidates(LoopCandidate &lc);
  bool ComputeLoop(LoopCandidate &lc);

private:
  template <class F>
  void DebugOutput(F&& func);

  bool output_debug_en_ = false;
  ///////////////////////// loop closure ///////////////////////////
  SopSE3 last_pose_;
  std::vector<KeyFrameInfoPtr> temp_frame_ptr_buffer_;
  std::vector<KeyFrameInfoPtr> frame_ptr_buffer_;
  std::deque<KeyFrameInfoPtr> temp_frame_ptr_deque_;

  std::mutex kf_queue_mtx_;

  bool lp_closure_enable_ = true;
  double lp_closure_frequency_ = 50.0;
  // graph optimization iter num
  int graph_iter_num_ = 50;
  // seconds, history_time_threshold
  double history_time_th_ = 60.0;
  // meters, the distance between too keyframe
  double lp_dis_th_ = 20.0;
  // the score of between two scan-map by ndt align
  double lp_ndt_trans_score_th_ = 5.0;
  // the fitness score of between two scan-map by ndt align
  double lp_ndt_fitness_score_th = 1.0;
  // the keyframe number that add to sub_map
  int kf_num_sub_map_ = 10;
  // 被选为候选的两个关键帧之间的ID差值
  int min_id_th_ = 20;
  // 如果选择了一个候选帧，那么隔开多少个ID之后再选一个
  int skip_id_ = 5;
  SopSE3 last_loop_pose_;

};
}
