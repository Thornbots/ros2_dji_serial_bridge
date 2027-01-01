cmake_minimum_required(VERSION 3.8)
project(dji_serial_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SimFrameMetadata.msg"
  "msg/SimFrameAck.msg"
  "msg/RobotPose.msg"
  "msg/RefSysStatus.msg"
  "msg/CVTarget.msg"
  "msg/PanelDetection.msg"
  "msg/PanelDetectionArray.msg"
  "msg/ArmorKeypoints.msg"
  "msg/ArmorKeypointsArray.msg"
  "msg/TargetState.msg"
  "msg/Ping.msg"
  "msg/DebugBlob.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

include(cmake/thornbots_rust.cmake)
thornbots_rust_nodes(NODES dji_serial_bridge_node serial_debug test_bridge OWN_INTERFACES)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(node ${THORNBOTS_RUST_BIN_DIR}/dji_serial_bridge_node)
  add_test(NAME test_bridge_health
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_bridge_health.py
      ${node})
  set_tests_properties(test_bridge_health PROPERTIES TIMEOUT 30)
  add_test(NAME test_read_recovery
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_read_recovery.py
      ${node})
  set_tests_properties(test_read_recovery PROPERTIES TIMEOUT 60)
  add_test(NAME test_sim_frame_pty
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_sim_frame_pty.py
      ${node})
  set_tests_properties(test_sim_frame_pty PROPERTIES TIMEOUT 40)
  add_library(fake_uart SHARED test/fake_uart.cpp)
  target_link_libraries(fake_uart PRIVATE ${CMAKE_DL_LIBS})
  add_test(NAME test_dead_tx_reopen
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_dead_tx_reopen.py
      ${node} $<TARGET_FILE:fake_uart>)
  set_tests_properties(test_dead_tx_reopen PROPERTIES TIMEOUT 60)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# Gives packages that find this one thornbots_rust_nodes().
ament_package(CONFIG_EXTRAS cmake/thornbots_rust.cmake)
