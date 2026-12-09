cmake_minimum_required(VERSION 3.8)
project(ackermann_nav2_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/route_plan_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
