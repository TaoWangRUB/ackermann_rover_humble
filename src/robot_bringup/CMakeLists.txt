cmake_minimum_required(VERSION 3.10)
project(robot_bringup)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

# C++ port of the Python relay — same kinematics, much lower CPU.
add_executable(cmd_vel_joint_relay src/cmd_vel_joint_relay.cpp)
ament_target_dependencies(cmd_vel_joint_relay
  rclcpp
  geometry_msgs
  sensor_msgs
)

install(TARGETS cmd_vel_joint_relay
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/t265_sim_camera_info.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # The Nav2 speed profile argument and the boot units. Nothing is started. The launch file looks
  # up share directories, so the install space goes on the path even when it is not sourced.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_nav2_speed_params test/test_nav2_speed_params.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )
  # The optional lidar's frame in the robot description (lidar:=none|rplidar). Runs xacro.
  ament_add_pytest_test(test_lidar_description test/test_lidar_description.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 120
  )
endif()

ament_package()
