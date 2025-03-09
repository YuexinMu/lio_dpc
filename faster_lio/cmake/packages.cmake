list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

# glog
find_package(Glog REQUIRED)
include_directories(${Glog_INCLUDE_DIRS})

# for ubuntu 18.04, update gcc/g++ to 9, and download tbb2018 from
# https://github.com/oneapi-src/oneTBB/releases/download/2018/tbb2018_20170726oss_lin.tgz,
# extract it into CUSTOM_TBB_DIR 
# specifiy tbb2018, e.g. CUSTOM_TBB_DIR=/home/idriver/Documents/tbb2018_20170726oss
if (CUSTOM_TBB_DIR)
    set(TBB2018_INCLUDE_DIR "${CUSTOM_TBB_DIR}/include")
    set(TBB2018_LIBRARY_DIR "${CUSTOM_TBB_DIR}/lib/intel64/gcc4.7")
    include_directories(${TBB2018_INCLUDE_DIR})
    link_directories(${TBB2018_LIBRARY_DIR})
endif ()

find_package(catkin REQUIRED COMPONENTS
        geometry_msgs
        nav_msgs
        sensor_msgs
        roscpp
        rospy
        std_msgs
        pcl_ros
        tf
        message_generation
        eigen_conversions
        livox_ros_driver

        lio_dpc_common
        )


catkin_package(
        CATKIN_DEPENDS
        geometry_msgs
        nav_msgs
        roscpp
        rospy
        std_msgs
        message_runtime

        lio_dpc_common

        DEPENDS EIGEN3 PCL
        INCLUDE_DIRS
)


find_package(Eigen3 REQUIRED)
find_package(PCL 1.8 REQUIRED)
find_package(yaml-cpp REQUIRED)

# sophus
find_package(Sophus REQUIRED)
include_directories(${Sophus_INCLUDE_DIRS})

#添加G2O库，头文件
set(G2O_DIRECTORY /home/myx/develop/kfg_lio_ws/src/kfg_lio/thirdparty/g2o)
LIST(APPEND CMAKE_MODULE_PATH ${G2O_DIRECTORY}/cmake_modules)
SET(G2O_ROOT ${G2O_DIRECTORY}/g2o)
find_package(G2O REQUIRED)
include_directories(${G2O_INCLUDE_DIRS})
# g2o 使用thirdparty中的
include_directories(${G2O_DIRECTORY})
set(g2o_libs
        ${G2O_DIRECTORY}/lib/libg2o_stuff.so
        ${G2O_DIRECTORY}/lib/libg2o_core.so
        ${G2O_DIRECTORY}/lib/libg2o_solver_cholmod.so
        ${G2O_DIRECTORY}/lib/libg2o_solver_dense.so
        ${G2O_DIRECTORY}/lib/libg2o_solver_csparse.so
        ${G2O_DIRECTORY}/lib/libg2o_csparse_extension.so
        ${G2O_DIRECTORY}/lib/libg2o_types_sba.so
        ${CSPARSE_LIBRARY}
        ${CHOLMOD_LIBRARY}
        ${CHOLMOD_LIBRARIES}
        )

# cholmod
find_package(Cholmod REQUIRED)
include_directories(${CHOLMOD_INCLUDE_DIRS})

include_directories(
        ${catkin_INCLUDE_DIRS}
        ${g2o_libs}
        ${EIGEN3_INCLUDE_DIR}
        ${PCL_INCLUDE_DIRS}
        ${PYTHON_INCLUDE_DIRS}
        ${yaml-cpp_INCLUDE_DIRS}
        include
)
