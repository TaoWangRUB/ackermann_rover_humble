cmake_minimum_required(VERSION 3.8)
project(px4_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include)

# --- C++ mode executables ---

# 1. Offboard Trajectory Mode
add_executable(offboard_trajectory_mode
  src/offboard_trajectory_main.cpp
)
ament_target_dependencies(offboard_trajectory_mode
  rclcpp geometry_msgs tf2_ros tf2_geometry_msgs px4_ros2_cpp px4_msgs
)

# 2. Rover Speed Steering Mode
add_executable(rover_speed_steering_mode
  src/rover_speed_steering_main.cpp
)
ament_target_dependencies(rover_speed_steering_mode
  rclcpp geometry_msgs std_msgs px4_ros2_cpp px4_msgs
)

# 3. Rover Speed Attitude Mode
add_executable(rover_speed_attitude_mode
  src/rover_speed_attitude_main.cpp
)
ament_target_dependencies(rover_speed_attitude_mode
  rclcpp geometry_msgs std_msgs px4_ros2_cpp px4_msgs
)

# 3b. Rover Speed Rate Mode (linear.x → speed, angular.z → yaw rate)
add_executable(rover_speed_rate_mode
  src/rover_speed_rate_main.cpp
)
ament_target_dependencies(rover_speed_rate_mode
  rclcpp geometry_msgs std_msgs px4_ros2_cpp px4_msgs
)

# 4. Rover Manual Mode (open-loop throttle + steering)
add_executable(rover_manual_mode
  src/rover_manual_main.cpp
)
ament_target_dependencies(rover_manual_mode
  rclcpp geometry_msgs std_msgs px4_ros2_cpp px4_msgs
)

# --- C++ odometry bridge nodes ---

# 5. PX4 Vision Odometry (ENU/FLU → NED/FRD, replaces px4_vision_odom.py)
add_executable(px4_vision_odom_node
  src/px4_vision_odom_node.cpp
)
ament_target_dependencies(px4_vision_odom_node
  rclcpp nav_msgs tf2 tf2_ros px4_msgs
)
target_link_libraries(px4_vision_odom_node Eigen3::Eigen)

# 6. PX4 Vehicle Odometry (NED/FRD → ENU/FLU, replaces px4_vehicle_odometry.py)
add_executable(px4_vehicle_odometry_node
  src/px4_vehicle_odometry_node.cpp
)
ament_target_dependencies(px4_vehicle_odometry_node
  rclcpp nav_msgs tf2 tf2_ros px4_msgs
)
target_link_libraries(px4_vehicle_odometry_node Eigen3::Eigen)

# --- Install targets ---

install(TARGETS
  offboard_trajectory_mode
  rover_speed_steering_mode
  rover_speed_attitude_mode
  rover_speed_rate_mode
  rover_manual_mode
  px4_vision_odom_node
  px4_vehicle_odometry_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)

  # Rules of the automatic drive mode selection. Plain C++, no ROS.
  ament_add_gtest(test_drive_mode_selector test/test_drive_mode_selector.cpp)

  # RoverManual's cmd_vel -> throttle/steering mapping. Plain C++, no ROS.
  ament_add_gtest(test_rover_manual_mapping test/test_rover_manual_mapping.cpp)
  target_include_directories(test_rover_manual_mapping PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )

  # The same mapping with the parameter files the launch file loads: the rover's and the
  # simulator's drive calibration.
  ament_add_gtest(test_sim_drive_calibration test/test_sim_drive_calibration.cpp)
  target_include_directories(test_sim_drive_calibration PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_compile_definitions(test_sim_drive_calibration PRIVATE
    PX4_BRINGUP_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config"
  )
  ament_target_dependencies(test_sim_drive_calibration rclcpp)

  # The ROS side of it against fake PX4 topics. The test uses topic names of
  # its own; the isolated runner also gives it a ROS domain of its own when
  # the environment does not set one.
  ament_add_ros_isolated_gtest(test_drive_mode_auto test/test_drive_mode_auto.cpp
    TIMEOUT 180
  )
  ament_target_dependencies(test_drive_mode_auto
    rclcpp std_msgs px4_ros2_cpp px4_msgs
  )

  # Which rover mode the launch file gives auto_activate. Nothing is
  # started. The launch file looks up this package's share directory, so the
  # install space goes on the path even when it is not sourced.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_launch_auto_activate test/test_launch_auto_activate.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )
  # The drive calibration file reaches rover_manual_mode only when it is given.
  ament_add_pytest_test(test_launch_drive_calibration test/test_launch_drive_calibration.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )
endif()

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/px4_offboard_control.py
  scripts/px4_vision_odom.py
  scripts/px4_vehicle_odometry.py
  scripts/px4_mavlink_vpe.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
