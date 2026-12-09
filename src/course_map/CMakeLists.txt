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

add_library(${PROJECT_NAME}_components SHARED src/course_localizer.cpp)
target_link_libraries(${PROJECT_NAME}_components ${PROJECT_NAME}_fit ${PROJECT_NAME}_semantic)
ament_target_dependencies(${PROJECT_NAME}_components
  rclcpp rclcpp_components std_msgs geometry_msgs visualization_msgs tf2_ros)
rclcpp_components_register_node(${PROJECT_NAME}_components
  PLUGIN "course_map::CourseLocalizer"
  EXECUTABLE course_localizer)

install(TARGETS ${PROJECT_NAME}_components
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
