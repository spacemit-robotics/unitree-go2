# SPDX-License-Identifier: Apache-2.0
# Build just the camera consumer against an existing ROS installation.
cmake_minimum_required(VERSION 3.16)
project(go2_left_snapshot LANGUAGES C CXX)
if(CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR "Build the snapshot node natively on K3")
endif()
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nlohmann_json REQUIRED)
include(snapshot.cmake)
