cmake_minimum_required(VERSION 3.8)
project(course_map LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

# The fit has no ROS dependencies (unit tested on its own).
add_library(${PROJECT_NAME}_fit STATIC src/rigid_fit_2d.cpp)
set_target_properties(${PROJECT_NAME}_fit PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_fit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# The semantic map's MarkerArray: message structs only, no ROS graph (unit
# tested on its own).
add_library(${PROJECT_NAME}_semantic STATIC src/semantic_markers.cpp)
set_target_properties(${PROJECT_NAME}_semantic PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_semantic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_semantic visualization_msgs)

# Filter on course -> map for marker fits and lane poses, the position state
# machine around it and the remembered pose file (no ROS, unit tested).
add_library(${PROJECT_NAME}_filter STATIC src/course_map_filter.cpp src/course_position_tracker.cpp
  src/course_pose_file.cpp)
set_target_properties(${PROJECT_NAME}_filter PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Lane markings: detection in the image, floor points, matching against the
# map's painted lines (message structs only, no ROS graph; unit tested).
add_library(${PROJECT_NAME}_lane STATIC src/lane_marking.cpp src/lane_acquire.cpp)
set_target_properties(${PROJECT_NAME}_lane PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_lane PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(${PROJECT_NAME}_lane SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_lane ${OpenCV_LIBS})
ament_target_dependencies(${PROJECT_NAME}_lane visualization_msgs)

add_library(${PROJECT_NAME}_components SHARED src/course_localizer.cpp)
target_link_libraries(${PROJECT_NAME}_components ${PROJECT_NAME}_fit ${PROJECT_NAME}_semantic
  ${PROJECT_NAME}_filter)
ament_target_dependencies(${PROJECT_NAME}_components
  rclcpp rclcpp_components std_msgs geometry_msgs visualization_msgs tf2_ros tf2_msgs)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "course_map::CourseLocalizer"
  EXECUTABLE course_localizer)

# lane_marking_localizer in its own library: course_localizer does not need OpenCV.
add_library(${PROJECT_NAME}_lane_components SHARED src/lane_marking_localizer.cpp)
target_link_libraries(${PROJECT_NAME}_lane_components ${PROJECT_NAME}_lane)
ament_target_dependencies(${PROJECT_NAME}_lane_components
  rclcpp rclcpp_components std_msgs geometry_msgs sensor_msgs visualization_msgs tf2_ros)
rclcpp_components_register_node(${PROJECT_NAME}_lane_components
  PLUGIN "course_map::LaneMarkingLocalizer"
  EXECUTABLE lane_marking_localizer)

# The per-frame work runs on the rover's Jetson, which is short of CPU, and the
# workspace is built without a build type (no optimisation): -O2 for these.
if(NOT CMAKE_BUILD_TYPE)
  target_compile_options(${PROJECT_NAME}_lane PRIVATE -O2)
  target_compile_options(${PROJECT_NAME}_lane_components PRIVATE -O2)
endif()

install(TARGETS ${PROJECT_NAME}_components ${PROJECT_NAME}_lane_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/course_gen scripts/course_sim_check.py scripts/lane_deviation.py
  DESTINATION lib/${PROJECT_NAME})

# Python module (course file + generator), importable by launch files.
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rigid_fit_2d test/test_rigid_fit_2d.cpp)
  if(TARGET test_rigid_fit_2d)
    target_link_libraries(test_rigid_fit_2d ${PROJECT_NAME}_fit)
  endif()
  ament_add_gtest(test_semantic_markers test/test_semantic_markers.cpp)
  if(TARGET test_semantic_markers)
    target_link_libraries(test_semantic_markers ${PROJECT_NAME}_semantic)
  endif()
  ament_add_gtest(test_course_map_filter test/test_course_map_filter.cpp)
  if(TARGET test_course_map_filter)
    target_link_libraries(test_course_map_filter ${PROJECT_NAME}_filter)
  endif()
  # Detection on images rendered from the hall course's semantic map (made
  # by the generator, like test_course_localizer_params) and matching.
  ament_add_gtest(test_lane_marking test/test_lane_marking.cpp TIMEOUT 120)
  if(TARGET test_lane_marking)
    target_link_libraries(test_lane_marking ${PROJECT_NAME}_lane ${PROJECT_NAME}_semantic)
    target_compile_definitions(test_lane_marking PRIVATE
      COURSE_MAP_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  endif()
  # The generator's parameter file for the hall course, loaded into the real
  # node from its component library (needs python3-yaml, like the generator).
  find_package(class_loader REQUIRED)
  ament_add_gtest(test_course_localizer_params test/test_course_localizer_params.cpp
    TIMEOUT 120)
  if(TARGET test_course_localizer_params)
    ament_target_dependencies(test_course_localizer_params
      rclcpp rclcpp_components class_loader visualization_msgs)
    add_dependencies(test_course_localizer_params ${PROJECT_NAME}_components)
    target_compile_definitions(test_course_localizer_params PRIVATE
      COURSE_MAP_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
      COURSE_MAP_COMPONENTS_LIB="$<TARGET_FILE:${PROJECT_NAME}_components>")
  endif()
  # course_localizer with and without lane poses (real node, own topics).
  ament_add_gtest(test_course_localizer_lane test/test_course_localizer_lane.cpp TIMEOUT 120)
  if(TARGET test_course_localizer_lane)
    ament_target_dependencies(test_course_localizer_lane
      rclcpp rclcpp_components class_loader std_msgs geometry_msgs visualization_msgs tf2_ros tf2_msgs)
    add_dependencies(test_course_localizer_lane ${PROJECT_NAME}_components)
    target_compile_definitions(test_course_localizer_lane PRIVATE
      COURSE_MAP_COMPONENTS_LIB="$<TARGET_FILE:${PROJECT_NAME}_components>")
  endif()

  # The position state machine and the remembered pose file.
  ament_add_gtest(test_course_position_tracker test/test_course_position_tracker.cpp)
  if(TARGET test_course_position_tracker)
    target_link_libraries(test_course_position_tracker ${PROJECT_NAME}_filter)
  endif()
  # The search as wide as the uncertainty, on small made-up maps.
  ament_add_gtest(test_lane_acquire test/test_lane_acquire.cpp TIMEOUT 120)
  if(TARGET test_lane_acquire)
    target_link_libraries(test_lane_acquire ${PROJECT_NAME}_lane)
    target_compile_definitions(test_lane_acquire PRIVATE COURSE_MAP_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  endif()
  # course_localizer's start without markers (real node, own topics).
  ament_add_gtest(test_course_localizer_start test/test_course_localizer_start.cpp TIMEOUT 180)
  if(TARGET test_course_localizer_start)
    ament_target_dependencies(test_course_localizer_start
      rclcpp rclcpp_components class_loader std_msgs geometry_msgs visualization_msgs tf2_ros tf2_msgs)
    target_link_libraries(test_course_localizer_start ${PROJECT_NAME}_filter)
    add_dependencies(test_course_localizer_start ${PROJECT_NAME}_components)
    target_compile_definitions(test_course_localizer_start PRIVATE
      COURSE_MAP_COMPONENTS_LIB="$<TARGET_FILE:${PROJECT_NAME}_components>")
  endif()
  # The marker-free start study (synthetic views, D7.3 and D7.4 of the
  # change): built with the tests, run by hand (see the file).
  add_executable(study_lane_start test/study_lane_start.cpp)
  target_link_libraries(study_lane_start ${PROJECT_NAME}_lane ${PROJECT_NAME}_semantic ${PROJECT_NAME}_filter)
  target_include_directories(study_lane_start PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../realsense_camera_bringup/include)
  target_compile_options(study_lane_start PRIVATE -O2)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_course_generate test/test_course_generate.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60)
  ament_add_pytest_test(test_course_lanes test/test_course_lanes.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300)
  ament_add_pytest_test(test_semantic_map test/test_semantic_map.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120)
  ament_add_pytest_test(test_route_graph test/test_route_graph.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 120)
  ament_add_pytest_test(test_lane_deviation test/test_lane_deviation.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 60)
endif()

ament_package()
