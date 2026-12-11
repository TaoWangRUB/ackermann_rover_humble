cmake_minimum_required(VERSION 3.8)
project(ackermann_nav2_bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_bt_navigator REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)

# Lane goal rules without ROS: the course position decision and the path ending at the goal
# (unit tested on their own).
add_library(${PROJECT_NAME}_lane_goal STATIC
  src/course_position_status.cpp
  src/end_path_at_goal.cpp)
set_target_properties(${PROJECT_NAME}_lane_goal PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_lane_goal PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Behaviour tree nodes of the lane trees (bt_navigator plugin_lib_names: ackermann_lane_goal_bt_nodes):
# CoursePositionConfirmed, HoldGoalInFrame, EndPathAtGoal.
add_library(ackermann_lane_goal_bt_nodes SHARED
  src/plugins/course_position_confirmed_condition.cpp
  src/plugins/end_path_at_goal_action.cpp
  src/plugins/hold_goal_in_frame_action.cpp
  src/plugins/register_lane_goal_bt_nodes.cpp)
target_link_libraries(ackermann_lane_goal_bt_nodes ${PROJECT_NAME}_lane_goal)
target_compile_definitions(ackermann_lane_goal_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(ackermann_lane_goal_bt_nodes
  rclcpp std_msgs geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs behaviortree_cpp
  nav2_behavior_tree)

# NavigateToPose navigator with the error message in the result (lane sessions).
add_library(ackermann_navigate_to_pose_navigator SHARED src/navigate_to_pose_with_error_msg.cpp)
target_include_directories(ackermann_navigate_to_pose_navigator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ackermann_navigate_to_pose_navigator
  rclcpp rclcpp_lifecycle behaviortree_cpp nav2_behavior_tree nav2_bt_navigator nav2_core
  nav2_util nav2_msgs pluginlib)
pluginlib_export_plugin_description_file(nav2_core navigator_plugins.xml)

# The collision monitor's steering adapter (monitor_steering_adapter.hpp): the monitor sees the
# true yaw rate and limits the speed only. A component (composed Nav2) and an executable.
add_library(ackermann_monitor_steering_adapter SHARED src/monitor_steering_adapter.cpp)
target_include_directories(ackermann_monitor_steering_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(ackermann_monitor_steering_adapter
  rclcpp rclcpp_components geometry_msgs)
rclcpp_components_register_node(ackermann_monitor_steering_adapter
  PLUGIN "ackermann_nav2_bringup::MonitorSteeringAdapter"
  EXECUTABLE monitor_steering_adapter)

# The blind-zone hold (blind_zone_hold.hpp): bearings of an object seen close and then blind are
# held at their last range as an extra obstacle source. The rule without ROS (unit tests, replay),
# and the node as a component (composed Nav2) and an executable.
add_library(${PROJECT_NAME}_blind_zone_hold_rule STATIC src/blind_zone_hold.cpp)
set_target_properties(${PROJECT_NAME}_blind_zone_hold_rule PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_blind_zone_hold_rule PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
add_library(ackermann_blind_zone_hold SHARED src/blind_zone_hold_node.cpp)
target_link_libraries(ackermann_blind_zone_hold ${PROJECT_NAME}_blind_zone_hold_rule)
ament_target_dependencies(ackermann_blind_zone_hold rclcpp rclcpp_components sensor_msgs)
rclcpp_components_register_node(ackermann_blind_zone_hold
  PLUGIN "ackermann_nav2_bringup::BlindZoneHoldNode"
  EXECUTABLE blind_zone_hold)

install(TARGETS ${PROJECT_NAME}_lane_goal ackermann_lane_goal_bt_nodes
  ackermann_navigate_to_pose_navigator ackermann_monitor_steering_adapter
  ${PROJECT_NAME}_blind_zone_hold_rule ackermann_blind_zone_hold
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/route_plan_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # Status parsing and decision, the path ending at the goal: no ROS graph.
  foreach(t test_course_position_status test_end_path_at_goal)
    ament_add_gtest(${t} test/${t}.cpp)
    if(TARGET ${t})
      target_link_libraries(${t} ${PROJECT_NAME}_lane_goal)
    endif()
  endforeach()

  # The two nodes loaded from the plugin library, in small trees and in the package's lane trees
  # (Nav2's control nodes and conditions, stand-ins for its action nodes), with fake status
  # messages on a ROS graph of the test's own and a TF buffer filled by hand; the error message
  # the navigator takes from the blackboard.
  ament_add_gtest(test_lane_goal_bt_nodes test/test_lane_goal_bt_nodes.cpp TIMEOUT 120)
  if(TARGET test_lane_goal_bt_nodes)
    target_link_libraries(test_lane_goal_bt_nodes ${PROJECT_NAME}_lane_goal
      ackermann_navigate_to_pose_navigator)
    ament_target_dependencies(test_lane_goal_bt_nodes
      rclcpp rclcpp_lifecycle std_msgs geometry_msgs nav_msgs nav2_msgs tf2 tf2_ros
      behaviortree_cpp nav2_behavior_tree nav2_bt_navigator nav2_core nav2_util pluginlib)
    add_dependencies(test_lane_goal_bt_nodes ackermann_lane_goal_bt_nodes)
    target_compile_definitions(test_lane_goal_bt_nodes PRIVATE
      LANE_GOAL_BT_NODES_LIB="$<TARGET_FILE:ackermann_lane_goal_bt_nodes>"
      TREE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees")
  endif()

  # The adapter's two mappings (no ROS graph), and the node between a stand-in monitor that
  # halves both components and the test on a ROS domain of its own (72, this machine only).
  ament_add_gtest(test_monitor_steering test/test_monitor_steering.cpp)
  if(TARGET test_monitor_steering)
    target_include_directories(test_monitor_steering PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()
  ament_add_gtest(test_monitor_steering_adapter test/test_monitor_steering_adapter.cpp
    TIMEOUT 60
    ENV ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=)
  if(TARGET test_monitor_steering_adapter)
    target_link_libraries(test_monitor_steering_adapter ackermann_monitor_steering_adapter)
    ament_target_dependencies(test_monitor_steering_adapter rclcpp geometry_msgs)
  endif()
  # Consistency with the drive's own mapping: px4_bringup's header from the source tree (the
  # package does not install it); left out where that tree is not beside this package.
  set(ROVER_MANUAL_MAPPING_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../px4_bringup/include)
  if(TARGET test_monitor_steering AND
      EXISTS ${ROVER_MANUAL_MAPPING_DIR}/px4_bringup/rover_manual_mapping.hpp)
    target_include_directories(test_monitor_steering PRIVATE ${ROVER_MANUAL_MAPPING_DIR})
    target_compile_definitions(test_monitor_steering PRIVATE HAVE_ROVER_MANUAL_MAPPING=1)
  endif()

  # The blind-zone hold: the rule with synthetic scans (no ROS graph), the node on a ROS domain of
  # its own (73, this machine only), and the replay tool for recorded scans (not installed).
  ament_add_gtest(test_blind_zone_hold test/test_blind_zone_hold.cpp)
  if(TARGET test_blind_zone_hold)
    target_link_libraries(test_blind_zone_hold ${PROJECT_NAME}_blind_zone_hold_rule)
  endif()
  ament_add_gtest(test_blind_zone_hold_node test/test_blind_zone_hold_node.cpp
    TIMEOUT 60
    ENV ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=)
  if(TARGET test_blind_zone_hold_node)
    target_link_libraries(test_blind_zone_hold_node ackermann_blind_zone_hold)
    ament_target_dependencies(test_blind_zone_hold_node rclcpp sensor_msgs)
  endif()
  add_executable(blind_zone_replay test/blind_zone_replay.cpp)
  target_link_libraries(blind_zone_replay ${PROJECT_NAME}_blind_zone_hold_rule)

  # The launch file's lane-session settings and the tree copies for lane_controller:=frenet.
  ament_add_pytest_test(test_nav2_bringup_launch test/test_nav2_bringup_launch.py)

  # The speed profile argument (speed_params): which nodes get which values, with and without
  # it. launch_setup looks up this package's share directory, so the install space goes on the
  # path even when it is not sourced.
  ament_add_pytest_test(test_speed_params_launch test/test_speed_params_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # The blind-zone hold in every launch variant, and its sources in both parameter files.
  ament_add_pytest_test(test_blind_zone_hold_launch test/test_blind_zone_hold_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # The adapter's place in the command chain (monitor_speed_only), both variants.
  ament_add_pytest_test(test_monitor_steering_launch test/test_monitor_steering_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )

  # The drive mode (drive_mode manual / speed_rate): FollowLane's angular output and the
  # monitor's chain for each, nothing else changed.
  ament_add_pytest_test(test_drive_mode_launch test/test_drive_mode_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )
endif()

ament_export_include_directories(include)
ament_package()
