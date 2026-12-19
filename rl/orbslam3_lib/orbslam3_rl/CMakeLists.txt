cmake_minimum_required(VERSION 3.5)
project(orbslam3_rl)

IF(NOT CMAKE_BUILD_TYPE)
  SET(CMAKE_BUILD_TYPE Debug)
ENDIF()


MESSAGE("${PROJECT_NAME}: Build type: " ${CMAKE_BUILD_TYPE})

# You should set the PYTHONPATH to your own python site-packages path
#set(ENV{PYTHONPATH} "/opt/ros/humble/install/lib/python3.10/site-packages/")
set(ENV{PYTHONPATH} "/usr/bin/python3:$ENV{PYTHONPATH}")

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ../CMakeModules)

# Default to C++14
#if(NOT CMAKE_CXX_STANDARD)
#  set(CMAKE_CXX_STANDARD 14)
#endif()

#if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#  add_compile_options(-Wall -Wextra -Wpedantic -O3 -w)
#endif()

find_package(ament_cmake REQUIRED)
find_package(ORB_SLAM3 REQUIRED)
find_package(Eigen3 3.1.0 REQUIRED)
find_package(Pangolin REQUIRED)

#Jussi: Switch to OpenCV 4.2 from 4.4 to make it work with ros2 wrapper
find_package(OpenCV 4.2)
if(NOT OpenCV_FOUND)
  message(FATAL_ERROR "OpenCV > 4.2 not found.")
endif()


set(HEADERS
  include/orbslam3/mono.h
  include/orbslam3/utility.hpp
)

set(SOURCES
  src/mono.cpp
)
MESSAGE(${PROJECT_SOURCE_DIR})

# Interface Library
add_library(${PROJECT_NAME} src/mono.cpp)
#include_directories(
#  include
#
#)
  #${ORB_SLAM3_ROOT_DIR}/include/CameraModels
target_include_directories(${PROJECT_NAME}
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include  # for building this project
    ${ORB_SLAM3_ROOT_DIR}/include
    ${ORB_SLAM3_ROOT_DIR}/include/CameraModels
    ${ORB_SLAM3_ROOT_DIR}
)

  target_link_libraries(${PROJECT_NAME} 
  PUBLIC
  orbslam3 
  ORB_SLAM3
  ${OpenCV_LIBS}
${EIGEN3_LIBS}
${Pangolin_LIBRARIES}
  -lboost_serialization)





#MESSAGE("OPENCV VERSION:")
#MESSAGE(${OpenCV_VERSION})
#
#include_directories(
#  include
#  ${ORB_SLAM3_ROOT_DIR}/include
#)
##${ORB_SLAM3_ROOT_DIR}/include/CameraModels
#
#link_directories(
#  include
#)
#
#
#
#add_library(mono
#  src/mono.cpp
#)
##ament_target_dependencies(slam_distributor rclcpp std_msgs omnetpp_interfaces orbslam3_interfaces cv_bridge ORB_SLAM3 Sophus Pangolin)
#
#target_link_libraries(mono 
#  orbslam3
#  -lboost_serialization
#)
#
