add_library(lio_dpc SHARED lio_dpc.cpp dynamic_pose_chain.cpp loop_closure_detection.cpp pose_graph_opt.cpp log_utils.cpp)
target_link_libraries(lio_dpc PUBLIC ${catkin_LIBRARIES} ${PCL_LIBRARIES}
  ${GLOG_LIBRARIES} gflags Sophus::Sophus ${Boost_LIBRARIES} Threads::Threads
  PRIVATE g2o::core g2o::stuff g2o::solver_cholmod)
