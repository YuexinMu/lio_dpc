add_library(lio_dpc SHARED lio_dpc.cpp dynamic_pose_chain.cpp
  loop_closure_detection.cpp pose_graph_opt.cpp log_utils.cpp)
target_include_directories(lio_dpc PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(lio_dpc PUBLIC ${ROS_DEPENDENCIES})
target_link_libraries(lio_dpc PUBLIC simple_lio::simple_lio
  PRIVATE ${PCL_LIBRARIES} Glog::glog gflags Sophus::Sophus
  ${Boost_LIBRARIES} Threads::Threads g2o::core g2o::stuff g2o::solver_cholmod)
