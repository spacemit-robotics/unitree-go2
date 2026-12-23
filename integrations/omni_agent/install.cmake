# SPDX-License-Identifier: Apache-2.0
# colcon uses the same merged prefix as the native SDK components.
if(CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR "Build the Go2 Agent target natively on K3")
endif()
find_package(Python3 3.11 REQUIRED COMPONENTS Interpreter)
include("${CMAKE_CURRENT_LIST_DIR}/native/snapshot.cmake")
install(TARGETS left_snapshot DESTINATION lib/${PROJECT_NAME})

set(agent_dir "share/${PROJECT_NAME}/omni_agent")
install(PROGRAMS "${CMAKE_CURRENT_LIST_DIR}/go2_agent.py" DESTINATION bin RENAME go2-agent)
install(PROGRAMS "${CMAKE_CURRENT_LIST_DIR}/run.sh" DESTINATION "${agent_dir}")
install(DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/src" "${CMAKE_CURRENT_LIST_DIR}/config"
        DESTINATION "${agent_dir}" PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
set(follow_args "")
if(GO2_BUILD_PERSON_FOLLOW)
  set(GO2_VSLAM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../middleware/ros2/slam/spacemit-vslam"
      CACHE PATH "VSLAM checkout for LAS2 and the WebRTC gateway")
  set(follow_args "--navigation-models \"${GO2_VSLAM_ROOT}/tools/download_navigation_models.sh\"")
  if(RTSP_PREVIEW_WEBRTC_GATEWAY_BINARY)
    set(go2_gateway "${RTSP_PREVIEW_WEBRTC_GATEWAY_BINARY}")
  else()
    find_program(GO2_GO go REQUIRED)
    set(go2_gateway "${CMAKE_CURRENT_BINARY_DIR}/rtsp-preview-webrtc-gateway")
    set(gateway_dir "${GO2_VSLAM_ROOT}/src/rtsp_preview/webrtc_gateway")
    add_custom_command(OUTPUT "${go2_gateway}"
      COMMAND "${GO2_GO}" build -trimpath -buildvcs=false -mod=readonly -o "${go2_gateway}" .
      WORKING_DIRECTORY "${gateway_dir}"
      DEPENDS "${gateway_dir}/main.go" "${gateway_dir}/rtsp.go" "${gateway_dir}/go.mod" "${gateway_dir}/go.sum"
      VERBATIM)
    add_custom_target(go2_preview_gateway ALL DEPENDS "${go2_gateway}")
  endif()
  install(PROGRAMS "${go2_gateway}" DESTINATION bin RENAME rtsp-preview-webrtc-gateway)
endif()
# Only the full integration target stages the shared vision weights.
install(CODE "
  execute_process(COMMAND \"${Python3_EXECUTABLE}\" -B
                  \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/bin/go2-agent\" prepare
                  --policies \"${CMAKE_CURRENT_SOURCE_DIR}/scripts/download_models_go2.py\"
                  ${follow_args}
                  RESULT_VARIABLE prepare_result)
  if(NOT prepare_result EQUAL 0)
    message(FATAL_ERROR \"Go2 Agent model preparation failed\")
  endif()
")
