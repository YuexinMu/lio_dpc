add_library(${PROJECT_NAME}
#        lio.cc
        faster_lio.cpp
        lio_base.cpp
        common/pointcloud_preprocess.cpp
        common/imu_processing.cpp
        common/lp_detect/lp_detect.cpp
        common/options.cpp
        common/utils.cpp
        common/g2o_types.cpp
        common/utm_convert/tranmerc.cpp
        common/utm_convert/utm.cpp
        common/utm_convert.cpp
        )

add_dependencies(${PROJECT_NAME} livox_ros_driver_gencpp)

target_link_libraries(${PROJECT_NAME}
        ${catkin_LIBRARIES}
        ${g2o_libs}
        ${PCL_LIBRARIES}
        ${PYTHON_LIBRARIES}
        ${CSPARSE_LIBRARY}
        ${CHOLMOD_LIBRARY}
        ${CHOLMOD_LIBRARIES}
        tbb
        glog
        yaml-cpp
        )

target_include_directories(${PROJECT_NAME} PRIVATE ${PYTHON_INCLUDE_DIRS})


add_executable(run_lio_mapping run_lio_mapping.cpp)
target_link_libraries(run_lio_mapping
        ${PROJECT_NAME} gflags
        )

add_executable(test_code test_code.cpp)
target_link_libraries(test_code
        ${PROJECT_NAME} gflags
        )