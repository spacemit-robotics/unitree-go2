cmake_minimum_required(VERSION 3.16)
project(unitree_go2 VERSION 0.1.0 LANGUAGES C CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)
# Import motor's driver dependencies before the SDK aggregate adds its targets.
find_package(motor REQUIRED)
find_package(Components REQUIRED)
add_library(go2_motor INTERFACE)
if(MOTOR_WHOLE_ARCHIVE)
  # The SDK motor library is static; retain its constructor-based driver registry.
  target_link_libraries(go2_motor INTERFACE
    -Wl,--whole-archive motor::motor -Wl,--no-whole-archive)
else()
  target_link_libraries(go2_motor INTERFACE motor::motor)
endif()
option(BUILD_TESTING "Build Go2 tests" OFF)
include(CTest)

# colcon reads package.xml before CMake. For SDK and direct CMake builds,
# mirror the selection before rosidl first evaluates the same manifest.
option(GO2_INSTALL_AGENT "Install the Omni Agent integration in a native SDK prefix" OFF)
if(DEFINED ENV{BUILD_TARGET_FILE} AND EXISTS "$ENV{BUILD_TARGET_FILE}")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "$ENV{BUILD_TARGET_FILE}")
  execute_process(COMMAND jq -r
    [[.enabled_package_options["application/ros2/unitree-go2"].enabled_integrations // [] | join(";")]]
    "$ENV{BUILD_TARGET_FILE}" OUTPUT_VARIABLE go2_integrations
    OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE go2_target_status)
  if(NOT go2_target_status EQUAL 0)
    message(FATAL_ERROR "Cannot read Go2 target options")
  endif()
endif()
if(GO2_INSTALL_AGENT OR "omni_agent" IN_LIST go2_integrations)
  set(ENV{GO2_INSTALL_AGENT} ON)
endif()

option(GO2_BUILD_PERSON_FOLLOW "Build the LAS2 stereo person follower" OFF)
if("person_follow" IN_LIST go2_integrations)
  set(GO2_BUILD_PERSON_FOLLOW ON)
endif()
option(GO2_BUILD_PERSON_FOLLOW_SIM "Build the ROS image follower for replay" OFF)
if(GO2_BUILD_PERSON_FOLLOW_SIM)
  set(ENV{GO2_BUILD_PERSON_FOLLOW_SIM} ON)
endif()
if(GO2_BUILD_PERSON_FOLLOW)
  set(ENV{GO2_BUILD_PERSON_FOLLOW} ON)
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FollowVelocity.msg"
  "msg/AgentFollow.msg"
  "srv/SetMode.srv"
  "srv/Calibration.srv"
  DEPENDENCIES std_msgs geometry_msgs)

add_library(go2_control STATIC
  src/hardware.cpp src/controller.cpp
  src/policy.cpp src/policy_adapter.cpp)
target_include_directories(go2_control PUBLIC src)
target_link_libraries(go2_control PUBLIC
  components::rl Eigen3::Eigen go2_motor components::imu Threads::Threads yaml-cpp)
target_compile_options(go2_control PRIVATE -Wall -Wextra -Wpedantic)
add_executable(go2_node src/main.cpp src/node.cpp)
target_link_libraries(go2_node go2_control nlohmann_json::nlohmann_json components::led)
ament_target_dependencies(go2_node rclcpp rcl_interfaces ament_index_cpp geometry_msgs sensor_msgs std_msgs std_srvs)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(go2_node ${typesupport})
add_executable(sbus_teleop_node src/sbus_teleop_node.cpp)
target_link_libraries(sbus_teleop_node components::rc_receiver ${typesupport})
target_compile_options(sbus_teleop_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(sbus_teleop_node rclcpp rcl_interfaces geometry_msgs std_msgs std_srvs)
if(GO2_BUILD_PERSON_FOLLOW OR GO2_BUILD_PERSON_FOLLOW_SIM)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
  find_package(tf2 REQUIRED)
  function(add_person_follow_target target)
    add_executable(${target} src/follow.cpp)
    target_compile_definitions(${target} PRIVATE GO2_FOLLOW_VISION)
    target_include_directories(${target} PRIVATE ${OpenCV_INCLUDE_DIRS}
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../components/model_zoo/rl/src)
    ament_target_dependencies(${target} rclcpp geometry_msgs sensor_msgs std_msgs tf2)
    target_link_libraries(${target} components::rl ${OpenCV_LIBS} nlohmann_json::nlohmann_json ${typesupport})
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
  endfunction()
endif()
if(GO2_BUILD_PERSON_FOLLOW)
  find_package(common REQUIRED)
  find_package(mpp_msgs REQUIRED)
  # Resolve the headers and shared library from the same merged SDK as its descriptor messages.
  get_filename_component(follow_mpp_prefix "${mpp_msgs_DIR}/../../.." ABSOLUTE)
  find_path(GO2_MPP_INCLUDE_DIR NAMES vb_api.h
    PATHS "${follow_mpp_prefix}/include/spacemit_mpp/sys" NO_DEFAULT_PATH REQUIRED)
  find_library(GO2_MPP_LIBRARY NAMES spacemit_mpp PATHS "${follow_mpp_prefix}/lib" NO_DEFAULT_PATH REQUIRED)
  add_person_follow_target(person_follow_node)
  target_include_directories(person_follow_node SYSTEM PRIVATE
    "${GO2_MPP_INCLUDE_DIR}" "${GO2_MPP_INCLUDE_DIR}/..")
  ament_target_dependencies(person_follow_node common mpp_msgs)
  target_link_libraries(person_follow_node "${GO2_MPP_LIBRARY}")
  install(PROGRAMS scripts/person_follow_session.py DESTINATION lib/${PROJECT_NAME})
  set(GO2_EIS_SOURCE "" CACHE PATH "Optional SpacemiT perception/eis source directory for preview")
  if(GO2_EIS_SOURCE)
    find_package(OpenCL REQUIRED)
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
      pkg_check_modules(GO2_GLES QUIET IMPORTED_TARGET egl glesv2 gbm libdrm)
    endif()
    # Keep the GPL EIS implementation in a separate optional preview process.
    add_library(go2_eis_core STATIC
      "${GO2_EIS_SOURCE}/third_party/vqf/vqf.cpp"
      "${GO2_EIS_SOURCE}/src/motion/quaternion.cpp"
      "${GO2_EIS_SOURCE}/src/lens/fisheye.cpp"
      "${GO2_EIS_SOURCE}/src/mapping/adaptive_zoom.cpp"
      "${GO2_EIS_SOURCE}/src/mapping/gyroflow_map.cpp"
      "${GO2_EIS_SOURCE}/src/mapping/rolling_shutter.cpp"
      "${GO2_EIS_SOURCE}/src/synchronization/time_offset.cpp"
      "${GO2_EIS_SOURCE}/src/pipeline/gyroflow_smoothing.cpp")
    target_include_directories(go2_eis_core SYSTEM PUBLIC
      "${GO2_EIS_SOURCE}/include" "${GO2_EIS_SOURCE}/third_party/vqf" ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(go2_eis_core PUBLIC Eigen3::Eigen ${OpenCV_LIBS})
    add_executable(follow_eis_node src/follow.cpp)
    target_compile_definitions(follow_eis_node PRIVATE GO2_FOLLOW_EIS)
    if(TARGET PkgConfig::GO2_GLES)
      target_compile_definitions(follow_eis_node PRIVATE GO2_EIS_GLES)
      target_link_libraries(follow_eis_node PkgConfig::GO2_GLES)
    else()
      message(STATUS "EDU1 EIS disabled: missing EGL, GLESv2, GBM or libdrm development files")
    endif()
    target_include_directories(follow_eis_node SYSTEM PRIVATE
      "${GO2_MPP_INCLUDE_DIR}" "${GO2_MPP_INCLUDE_DIR}/..")
    ament_target_dependencies(follow_eis_node rclcpp sensor_msgs std_msgs mpp_msgs)
    target_link_libraries(follow_eis_node go2_eis_core nlohmann_json::nlohmann_json OpenCL::OpenCL
      "${GO2_MPP_LIBRARY}")
    target_compile_options(follow_eis_node PRIVATE -Wall -Wextra -Wpedantic)
    install(TARGETS follow_eis_node DESTINATION lib/${PROJECT_NAME})
    install(FILES "${GO2_EIS_SOURCE}/LICENSE" DESTINATION share/${PROJECT_NAME}/eis)
    install(FILES "${GO2_EIS_SOURCE}/third_party/vqf/LICENSE" DESTINATION share/${PROJECT_NAME}/eis/vqf)
  endif()
endif()
if(GO2_BUILD_PERSON_FOLLOW_SIM)
  add_person_follow_target(person_follow_sim_node)
  target_compile_definitions(person_follow_sim_node PRIVATE GO2_PERSON_FOLLOW_SIM)
endif()
add_executable(motor_brake_capture tool/calibration/motor_brake_capture.cpp)
target_link_libraries(motor_brake_capture go2_motor Threads::Threads)
target_compile_options(motor_brake_capture PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS go2_node sbus_teleop_node DESTINATION lib/${PROJECT_NAME})
install(TARGETS motor_brake_capture DESTINATION lib/${PROJECT_NAME}/tool/calibration)
install(DIRECTORY config launch resources DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
install(DIRECTORY clients/web DESTINATION share/${PROJECT_NAME})
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})
install(DIRECTORY policy DESTINATION share/${PROJECT_NAME} OPTIONAL
        FILES_MATCHING PATTERN "*.onnx")
if("$ENV{GO2_INSTALL_AGENT}" STREQUAL "ON")
  include(integrations/omni_agent/install.cmake)
endif()
install(FILES scripts/go2_mapping.py scripts/go2_web_services.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/go2_web_services.sh DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/web_teleop_server.py scripts/go2_network.py
        scripts/download_models_go2.py
        scripts/start-go2.sh DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tool/calibration/calibrate_robot.py DESTINATION lib/${PROJECT_NAME}/tool/calibration)
install(FILES tool/calibration/calibration_pose_xyz.yaml
        tool/calibration/CALIBRATION.md
        DESTINATION share/${PROJECT_NAME}/tool/calibration)
install(DIRECTORY tool/calibration/assets DESTINATION share/${PROJECT_NAME}/tool/calibration)
install(FILES README.md LICENSE NOTICE
        DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  set(GO2_TEST_MODEL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/policy" CACHE PATH "Go2 test model assets")
  add_executable(follow_detour_test test/follow_detour_test.cpp)
  target_compile_definitions(follow_detour_test PRIVATE GO2_FOLLOW_DETOUR)
  target_include_directories(follow_detour_test PRIVATE src)
  target_compile_options(follow_detour_test PRIVATE -UNDEBUG)
  add_test(NAME go2_follow_detour COMMAND follow_detour_test)
  if(GO2_BUILD_PERSON_FOLLOW OR GO2_BUILD_PERSON_FOLLOW_SIM)
    add_executable(follow_association_test test/follow_association_test.cpp)
    target_compile_definitions(follow_association_test PRIVATE GO2_FOLLOW_VISION)
    target_include_directories(follow_association_test PRIVATE src ${OpenCV_INCLUDE_DIRS})
    target_compile_options(follow_association_test PRIVATE -UNDEBUG)
    add_test(NAME go2_follow_association COMMAND follow_association_test)
  endif()
  if(TARGET follow_eis_node)
    add_executable(follow_eis_test test/follow_eis_test.cpp)
    target_compile_definitions(follow_eis_test PRIVATE GO2_FOLLOW_EIS)
    target_include_directories(follow_eis_test PRIVATE src)
    target_link_libraries(follow_eis_test go2_eis_core)
    target_compile_options(follow_eis_test PRIVATE -UNDEBUG)
    add_test(NAME go2_follow_eis COMMAND follow_eis_test)
  endif()
  add_executable(sbus_event_test test/sbus_event_test.cpp)
  target_link_libraries(sbus_event_test components::rc_receiver ${typesupport})
  target_compile_options(sbus_event_test PRIVATE -UNDEBUG)
  ament_target_dependencies(sbus_event_test rclcpp rcl_interfaces geometry_msgs std_msgs std_srvs)
  add_test(NAME go2_sbus_event COMMAND sbus_event_test)
  set_tests_properties(go2_sbus_event PROPERTIES TIMEOUT 15 ENVIRONMENT "ROS_DOMAIN_ID=197;ROS_LOCALHOST_ONLY=1")
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  if(GO2_BUILD_PERSON_FOLLOW_SIM)
    set(GO2_REPLAY_IMAGE "" CACHE FILEPATH "SpacemiT person-follow test.jpg for offline replay")
    if(GO2_REPLAY_IMAGE)
      add_test(NAME go2_follow_replay COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/person_follow_replay.py $<TARGET_FILE:person_follow_sim_node>
        "${GO2_TEST_MODEL_DIR}" "${GO2_REPLAY_IMAGE}")
      set_tests_properties(go2_follow_replay PROPERTIES RUN_SERIAL TRUE TIMEOUT 90
        ENVIRONMENT "ROS_DOMAIN_ID=196;ROS_LOCALHOST_ONLY=1;OMP_NUM_THREADS=1;OPENBLAS_NUM_THREADS=1")
    endif()
  endif()
  add_test(NAME go2_follow_control COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/follow_control_test.py $<TARGET_FILE:go2_node> "${GO2_TEST_MODEL_DIR}")
  # Separate ROS discovery cycles share this test. Avoid contention with other mock controllers.
  set_tests_properties(go2_follow_control PROPERTIES RUN_SERIAL TRUE TIMEOUT 90
    ENVIRONMENT "ROS_DOMAIN_ID=195;ROS_LOCALHOST_ONLY=1;LD_PRELOAD=$<TARGET_FILE:no_hardware_io>")
  add_test(NAME go2_agent_dependencies COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/agent_dependencies_test.py)
  add_test(NAME go2_mapping COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/go2_mapping_test.py)
  add_test(NAME go2_web_services COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/go2_web_services_test.py)
  add_test(NAME go2_web_teleop COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/web_teleop_test.py)
  set_tests_properties(go2_web_teleop PROPERTIES TIMEOUT 15)
  add_test(NAME go2_calibration COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/calibration_test.py --capture-tool $<TARGET_FILE:motor_brake_capture>)
  set_tests_properties(go2_calibration PROPERTIES TIMEOUT 30)
  add_test(NAME go2_board_profiles COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/board_profiles_test.py ${CMAKE_CURRENT_SOURCE_DIR})
  add_library(no_hardware_io SHARED test/no_hardware_io.c)
  target_link_libraries(no_hardware_io dl)
  foreach(test_name policy controller hardware skill)
    add_executable(${test_name}_test test/${test_name}_test.cpp)
    target_link_libraries(${test_name}_test PRIVATE go2_control)
    target_compile_options(${test_name}_test PRIVATE -UNDEBUG)
    target_compile_definitions(${test_name}_test PRIVATE
      GO2_TEST_APP="${CMAKE_CURRENT_SOURCE_DIR}"
      GO2_TEST_MODEL_DIR="${GO2_TEST_MODEL_DIR}"
      GO2_TEST_POLICY_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/policies.yaml")
    add_test(NAME go2_${test_name} COMMAND ${test_name}_test "${GO2_TEST_MODEL_DIR}")
    set_tests_properties(go2_${test_name} PROPERTIES TIMEOUT 30)
  endforeach()
  set_tests_properties(go2_hardware PROPERTIES ENVIRONMENT "LD_PRELOAD=$<TARGET_FILE:no_hardware_io>")
endif()
ament_export_dependencies(rosidl_default_runtime)
ament_package()
