list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)
find_package(Glog REQUIRED)
find_package(gflags REQUIRED COMPONENTS shared)
find_package(Eigen3 REQUIRED)
find_package(PCL 1.8 REQUIRED)
find_package(Sophus REQUIRED)
get_target_property(Sophus_INCLUDE_DIRS Sophus::Sophus INTERFACE_INCLUDE_DIRECTORIES)
find_package(Threads REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem system)
# Version 0.1.0 exports the frontend callback and factory used by DPC.
find_package(simple_lio 0.1.0 REQUIRED)
find_package(catkin REQUIRED COMPONENTS simple_lio roscpp geometry_msgs
  nav_msgs sensor_msgs std_msgs visualization_msgs pcl_ros tf roslib)
catkin_package(INCLUDE_DIRS include
  LIBRARIES lio_dpc
  CATKIN_DEPENDS simple_lio roscpp geometry_msgs nav_msgs sensor_msgs
    std_msgs visualization_msgs pcl_ros tf roslib
  DEPENDS EIGEN3 PCL Sophus)

include(FetchContent)
if(POLICY CMP0135)
  cmake_policy(SET CMP0135 NEW)
endif()
# Upstream 20200410_git: same optimizer implementation as the original KFG copy.
FetchContent_Declare(g2o
  URL https://codeload.github.com/RainerKuemmerle/g2o/tar.gz/6759465171a21087b47c246b611ab0aa19bd3be6
  URL_HASH SHA256=effbdd9471909d7260ed297535643910dd91e24e1a7049547fa5bdad91247b55
  TLS_VERIFY TRUE)
set(G2O_BUILD_APPS OFF CACHE BOOL "Build g2o apps" FORCE)
set(G2O_BUILD_EXAMPLES OFF CACHE BOOL "Build g2o examples" FORCE)
set(G2O_USE_OPENGL OFF CACHE BOOL "Use g2o OpenGL" FORCE)
set(G2O_USE_CHOLMOD ON CACHE BOOL "Build g2o CHOLMOD solver" FORCE)
set(G2O_USE_CSPARSE OFF CACHE BOOL "Build g2o CSparse solver" FORCE)
set(BUILD_UNITTESTS OFF CACHE BOOL "Build g2o unit tests" FORCE)
set(g2o_LIBRARY_OUTPUT_DIRECTORY "${CATKIN_DEVEL_PREFIX}/lib" CACHE PATH "g2o libraries" FORCE)
set(g2o_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/_deps/g2o-build/bin" CACHE PATH "g2o binaries" FORCE)
FetchContent_MakeAvailable(g2o)
# Build only the g2o targets needed by lio_dpc.
set_property(DIRECTORY "${g2o_SOURCE_DIR}" PROPERTY EXCLUDE_FROM_ALL TRUE)
if(NOT TARGET solver_cholmod)
  message(FATAL_ERROR "g2o CHOLMOD solver requires SuiteSparse, BLAS and LAPACK development packages")
endif()
# This release predates namespaced build targets and public build include paths.
add_library(g2o::core ALIAS core)
add_library(g2o::stuff ALIAS stuff)
add_library(g2o::solver_cholmod ALIAS solver_cholmod)
target_include_directories(core PUBLIC
  $<BUILD_INTERFACE:${g2o_SOURCE_DIR}>
  $<BUILD_INTERFACE:${g2o_BINARY_DIR}>)
target_include_directories(solver_cholmod PUBLIC $<BUILD_INTERFACE:${CHOLMOD_INCLUDE_DIR}>)

include_directories(include ${Sophus_INCLUDE_DIRS} ${GLOG_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
