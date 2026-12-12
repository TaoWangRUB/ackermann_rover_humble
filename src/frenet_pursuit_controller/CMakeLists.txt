cmake_minimum_required(VERSION 3.8)
project(frenet_pursuit_controller LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(nav_2d_utils REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# Planner, tracker and vehicle model: no ROS dependencies (unit tested on their own).
add_library(${PROJECT_NAME}_core STATIC
  src/reference_line.cpp
  src/frenet.cpp
  src/speed_profile.cpp
  src/frenet_planner.cpp
  src/lane_corridor.cpp
  src/pure_pursuit.cpp
  src/feedforward_feedback.cpp
  src/frenet_pursuit.cpp
  src/control_period.cpp
  src/seen_space.cpp
  src/vehicle_model.cpp)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# The Nav2 controller plugin, and the lane trees' progress checker (Nav2's SimpleProgressChecker
# that counts the controller's wait as progress, design D19): one library, so the two share the
# lane wait board in the controller server's process.
add_library(${PROJECT_NAME} SHARED src/frenet_pursuit_controller.cpp
  src/lane_wait_progress_checker.cpp)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_core)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_controller nav_2d_utils nav2_costmap_2d
  nav2_util geometry_msgs nav_msgs sensor_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs)

pluginlib_export_plugin_description_file(nav2_core frenet_pursuit_controller.xml)

install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES frenet_pursuit_controller.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # Library tests (no ROS graph).
  foreach(t test_reference_line test_frenet_planner test_pure_pursuit test_closed_loop
      test_control_period test_lane_corridor)
    ament_add_gtest(${t} test/${t}.cpp TIMEOUT 300)
    if(TARGET ${t})
      target_link_libraries(${t} ${PROJECT_NAME}_core)
      target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
    endif()
  endforeach()

  # The closed-loop model at the simulator's speed profile, with the controller parameters read
  # by the plugin from the files a simulator session loads (ackermann_nav2_bringup's config,
  # beside this package in the source tree; skipped when that package is not there).
  set(NAV2_CONFIG_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../ackermann_nav2_bringup/config)

  # Lane borrowing in the closed-loop model; its cases at the simulator's speed profile only
  # with those files (then through the plugin's parameter code, as test_sim_speed).
  ament_add_gtest(test_lane_borrow test/test_lane_borrow.cpp TIMEOUT 900)
  if(TARGET test_lane_borrow)
    target_include_directories(test_lane_borrow PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
    if(EXISTS ${NAV2_CONFIG_DIR}/nav2_params_sim_speed.yaml)
      target_link_libraries(test_lane_borrow ${PROJECT_NAME})
      target_compile_definitions(test_lane_borrow PRIVATE NAV2_CONFIG_DIR="${NAV2_CONFIG_DIR}")
      ament_target_dependencies(test_lane_borrow rclcpp rclcpp_lifecycle nav2_costmap_2d tf2_ros)
    else()
      target_link_libraries(test_lane_borrow ${PROJECT_NAME}_core)
    endif()
  endif()

  if(EXISTS ${NAV2_CONFIG_DIR}/nav2_params_sim_speed.yaml)
    ament_add_gtest(test_sim_speed test/test_sim_speed.cpp TIMEOUT 600)
    if(TARGET test_sim_speed)
      target_link_libraries(test_sim_speed ${PROJECT_NAME})
      target_include_directories(test_sim_speed PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
      target_compile_definitions(test_sim_speed PRIVATE NAV2_CONFIG_DIR="${NAV2_CONFIG_DIR}")
      ament_target_dependencies(test_sim_speed rclcpp rclcpp_lifecycle nav2_costmap_2d tf2_ros)
    endif()
    # The two steering laws compared on the simulator's drive and command chain.
    ament_add_gtest(test_steering_law test/test_steering_law.cpp TIMEOUT 600)
    if(TARGET test_steering_law)
      target_link_libraries(test_steering_law ${PROJECT_NAME})
      target_include_directories(test_steering_law PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
      target_compile_definitions(test_steering_law PRIVATE NAV2_CONFIG_DIR="${NAV2_CONFIG_DIR}")
      ament_target_dependencies(test_steering_law rclcpp rclcpp_lifecycle nav2_costmap_2d tf2_ros)
    endif()
  endif()

  # The plugin loaded through pluginlib, with a costmap and a TF buffer filled by hand.
  # pluginlib finds the plugin through the ament index of the install prefix.
  ament_add_gtest(test_plugin test/test_plugin.cpp TIMEOUT 120
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  if(TARGET test_plugin)
    target_link_libraries(test_plugin ${PROJECT_NAME})
    target_include_directories(test_plugin PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/test)
    target_compile_definitions(test_plugin PRIVATE
      FPC_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/follow_lane.yaml"
      NAV2_PARAMS_FILE="${NAV2_CONFIG_DIR}/nav2_params.yaml")
    ament_target_dependencies(test_plugin
      rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_costmap_2d nav_msgs tf2_ros)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_controller nav_2d_utils
  nav2_costmap_2d nav2_util
  geometry_msgs nav_msgs sensor_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs)
ament_package()
