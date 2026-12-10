cmake_minimum_required(VERSION 3.8)
project(rover_monitor)

# Default to C++17 for ROS 2 Jazzy
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- Dependencies ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(map_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Protobuf REQUIRED)
find_package(ZLIB REQUIRED)

# Optional: px4_msgs may not be available in all build environments
find_package(px4_msgs REQUIRED)

# paho-mqtt-cpp
find_package(PahoMqttCpp REQUIRED)

# --- Custom messages ---
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CamStatus.msg"
  "msg/Px4Status.msg"
  "msg/JetsonStatus.msg"
  "msg/Nav2Status.msg"
  "msg/ReadinessItem.msg"
  "msg/Readiness.msg"
  "msg/RoverHealth.msg"
  "msg/EgoWheel.msg"
  "msg/EgoGeometry.msg"
  "msg/EgoPath.msg"
  "msg/EgoState.msg"
  "msg/EgoCostmap.msg"
  "msg/EgoSemanticShape.msg"
  "msg/EgoSemanticMap.msg"
  DEPENDENCIES std_msgs
)

# --- Protobuf code generation ---
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS proto/rover_health.proto)

# --- Shared library for all components ---
add_library(${PROJECT_NAME}_components SHARED
  src/cam_probe.cpp
  src/px4_probe.cpp
  src/jetson_probe.cpp
  src/system_metrics_provider.cpp
  src/jetson_metrics_provider.cpp
  src/x86_mock_metrics_provider.cpp
  src/aggregator.cpp
  src/readiness.cpp
  src/network_files.cpp
  src/telemetry_publisher.cpp
  src/ego_geometry.cpp
  src/ego_costmap.cpp
  src/ego_semantic_map.cpp
  src/ego_probe.cpp
  ${PROTO_SRCS}
)

target_include_directories(${PROJECT_NAME}_components PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${Protobuf_INCLUDE_DIRS}
  ${CMAKE_CURRENT_BINARY_DIR}  # for generated protobuf headers
)

ament_target_dependencies(${PROJECT_NAME}_components
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  std_msgs
  nav_msgs
  nav2_msgs
  map_msgs
  visualization_msgs
  action_msgs
  tf2
  tf2_ros
  urdf
  rclcpp_action
  px4_msgs
)

target_link_libraries(${PROJECT_NAME}_components
  ${Protobuf_LIBRARIES}
  PahoMqttCpp::paho-mqttpp3
  ZLIB::ZLIB
)

# Use typesupport from generated messages
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(${PROJECT_NAME}_components ${cpp_typesupport_target})

# --- Register components ---
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "rover_monitor::CamProbe"
  EXECUTABLE cam_probe
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "rover_monitor::Px4Probe"
  EXECUTABLE px4_probe
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "rover_monitor::JetsonProbe"
  EXECUTABLE jetson_probe
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "rover_monitor::Aggregator"
  EXECUTABLE monitor_aggregator
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "rover_monitor::TelemetryPublisher"
  EXECUTABLE telemetry_publisher
)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "rover_monitor::EgoProbe"
  EXECUTABLE ego_probe
)

# --- Install ---
install(TARGETS ${PROJECT_NAME}_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY proto/
  DESTINATION share/${PROJECT_NAME}/proto
)

# --- Tests ---
# The readiness rules, the PX4 reason codes, the two text parsers, the
# brightness sampler, the rover network files and the ego view's URDF outline,
# path thinning, costmap layer, semantic map layer and command conversion have no ROS graph
# dependencies, so each test is built from the plain sources and runs without
# a ROS graph.
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_readiness test/test_readiness.cpp src/readiness.cpp)
  ament_add_gtest(test_readiness_parsers test/test_readiness_parsers.cpp src/readiness.cpp)
  ament_add_gtest(test_px4_preflight test/test_px4_preflight.cpp)
  ament_add_gtest(test_image_brightness test/test_image_brightness.cpp)
  ament_add_gtest(test_network_files test/test_network_files.cpp src/network_files.cpp)
  ament_add_gtest(test_ego_geometry test/test_ego_geometry.cpp src/ego_geometry.cpp)
  if(TARGET test_ego_geometry)
    ament_target_dependencies(test_ego_geometry urdf)
  endif()
  ament_add_gtest(test_ego_costmap test/test_ego_costmap.cpp src/ego_costmap.cpp)
  ament_add_gtest(test_nav2_reversing test/test_nav2_reversing.cpp)
  ament_add_gtest(test_ego_command test/test_ego_command.cpp)
  if(TARGET test_ego_costmap)
    target_link_libraries(test_ego_costmap ZLIB::ZLIB)
  endif()
  ament_add_gtest(test_ego_semantic_map test/test_ego_semantic_map.cpp src/ego_semantic_map.cpp)
  if(TARGET test_ego_semantic_map)
    ament_target_dependencies(test_ego_semantic_map visualization_msgs)
  endif()

  foreach(test_target
      test_readiness test_readiness_parsers test_px4_preflight test_image_brightness
      test_network_files test_ego_geometry test_ego_costmap test_nav2_reversing
      test_ego_semantic_map test_ego_command)
    if(TARGET ${test_target})
      target_include_directories(${test_target} PRIVATE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      )
    endif()
  endforeach()

  # The ego view's command parameters against the drive's and FollowLane's
  # files in this source tree.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_ego_command_params test/test_ego_command_params.py
    TIMEOUT 60)

  if(TARGET test_readiness_parsers)
    # Scratch directory for the supervisor state files the test writes.
    target_compile_definitions(test_readiness_parsers PRIVATE
      TEST_TMP_DIR="${CMAKE_CURRENT_BINARY_DIR}/test_tmp")
  endif()

  if(TARGET test_network_files)
    # Scratch directory for the network files the test writes (never the real
    # ones in /dev/shm/rover_units, which the host shares with the container).
    target_compile_definitions(test_network_files PRIVATE
      TEST_TMP_DIR="${CMAKE_CURRENT_BINARY_DIR}/test_tmp_network")
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_components)
ament_export_dependencies(
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  std_msgs
  nav_msgs
  nav2_msgs
  map_msgs
  visualization_msgs
  action_msgs
  tf2
  tf2_ros
  urdf
  rclcpp_action
  px4_msgs
)

ament_package()
