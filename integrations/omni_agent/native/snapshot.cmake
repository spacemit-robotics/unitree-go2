# SPDX-License-Identifier: Apache-2.0
find_package(mpp_msgs REQUIRED)
find_package(JPEG REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(SPACEMIT_MPP REQUIRED IMPORTED_TARGET spacemit_mpp)
add_executable(left_snapshot "${CMAKE_CURRENT_LIST_DIR}/left_snapshot.cpp")
target_compile_features(left_snapshot PRIVATE cxx_std_17)
target_compile_options(left_snapshot PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(left_snapshot JPEG::JPEG nlohmann_json::nlohmann_json)
ament_target_dependencies(left_snapshot rclcpp std_srvs mpp_msgs)

# The publisher and the consumer share MPP buffers. Matching ROS messages alone
# do not imply compatible shared memory. Never load two MPP implementations.
if(DEFINED GO2_SNAPSHOT_MPP_LIBRARY)
  if(NOT IS_ABSOLUTE "${GO2_SNAPSHOT_MPP_LIBRARY}" OR
     NOT EXISTS "${GO2_SNAPSHOT_MPP_LIBRARY}" OR IS_DIRECTORY "${GO2_SNAPSHOT_MPP_LIBRARY}" OR
     NOT GO2_SNAPSHOT_MPP_LIBRARY MATCHES "[.]so([.][0-9]+)*$")
    message(FATAL_ERROR "GO2_SNAPSHOT_MPP_LIBRARY must name an existing absolute .so file")
  endif()
  message(STATUS "left_snapshot: camera MPP library ${GO2_SNAPSHOT_MPP_LIBRARY}")
  target_include_directories(left_snapshot SYSTEM PRIVATE ${SPACEMIT_MPP_INCLUDE_DIRS})
  target_compile_options(left_snapshot PRIVATE ${SPACEMIT_MPP_CFLAGS_OTHER})
  target_link_libraries(left_snapshot "${GO2_SNAPSHOT_MPP_LIBRARY}")
  get_filename_component(snapshot_mpp_dir "${GO2_SNAPSHOT_MPP_LIBRARY}" DIRECTORY)
  set_property(TARGET left_snapshot PROPERTY INSTALL_RPATH "${snapshot_mpp_dir}")
else()
  target_link_libraries(left_snapshot PkgConfig::SPACEMIT_MPP)
endif()
