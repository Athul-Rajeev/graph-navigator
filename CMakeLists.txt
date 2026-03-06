cmake_minimum_required(VERSION 3.8)
project(graph_nav_package)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)

include_directories(include/graph_nav_package)

add_executable(graph_navigator_node
  src/Main.cpp
  src/GraphNavigatorNode.cpp
  src/PurePursuitController.cpp
  src/GraphmlParser.cpp
  src/PathPlanner.cpp
)

target_include_directories(graph_navigator_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/graph_nav_package>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(graph_navigator_node
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  visualization_msgs
  interactive_markers
)

install(TARGETS graph_navigator_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config graphs
  DESTINATION share/${PROJECT_NAME}
)

ament_package()