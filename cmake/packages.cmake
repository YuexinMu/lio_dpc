list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)
find_package(ament_cmake REQUIRED)
find_package(simple_lio 0.2.0 REQUIRED)
find_package(Glog REQUIRED)
find_package(gflags REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL 1.8 REQUIRED COMPONENTS common io filters registration)
find_package(Sophus REQUIRED)
find_package(Threads REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem system)
set(ROS_DEPENDENCIES rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs visualization_msgs)
foreach(dependency IN LISTS ROS_DEPENDENCIES)
  find_package(${dependency} REQUIRED)
endforeach()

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
set(g2o_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/lib" CACHE PATH "g2o libraries" FORCE)
set(g2o_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/_deps/g2o-build/bin" CACHE PATH "g2o binaries" FORCE)
# Exclude g2o's unrelated build and install rules at directory creation time.
# LIO-DPC installs only its three linked optimizer libraries.
FetchContent_GetProperties(g2o)
if(NOT g2o_POPULATED)
  FetchContent_Populate(g2o)
  add_subdirectory(${g2o_SOURCE_DIR} ${g2o_BINARY_DIR} EXCLUDE_FROM_ALL)
endif()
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
