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
# Download only for this target. The existing locomotion installer verifies each policy.
install(CODE "
  execute_process(COMMAND \"${Python3_EXECUTABLE}\" -B
                  \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/bin/go2-agent\" prepare
                  --policies \"${CMAKE_CURRENT_SOURCE_DIR}/scripts/download_models_go2.py\"
                  RESULT_VARIABLE prepare_result)
  if(NOT prepare_result EQUAL 0)
    message(FATAL_ERROR \"Go2 Agent model preparation failed\")
  endif()
")
