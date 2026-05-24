cmake_minimum_required(VERSION 3.8)
project(sdf_slam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3 -march=native)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

set(msg_files
  "msg/SdfMap.msg"
)

set(srv_files
  "srv/SaveMap.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
)

include_directories(include)

# Create library for SLAM components
add_library(sdf_slam_core SHARED
  src/sdf/sdf_map.cpp
  src/matching/ray_caster.cpp
  src/matching/icp_matcher.cpp
  src/ekf/ekf_localization.cpp
  src/loop_closure/loop_detector.cpp
  src/loop_closure/pose_graph.cpp
)

target_include_directories(sdf_slam_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(sdf_slam_core
  ${OpenCV_LIBS}
)

ament_target_dependencies(sdf_slam_core
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
)

# Executables
add_executable(slam_node src/nodes/slam_node.cpp)
target_link_libraries(slam_node sdf_slam_core)
rosidl_target_interfaces(slam_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(map_server_node src/nodes/map_server_node.cpp)
target_link_libraries(map_server_node sdf_slam_core)
rosidl_target_interfaces(map_server_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

# Install rules
install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS sdf_slam_core slam_node map_server_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config sim scripts
  DESTINATION share/${PROJECT_NAME}
)

# Tests
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  
  find_package(ament_cmake_gtest REQUIRED)
  
  ament_add_gtest(test_sdf_map tests/test_sdf_map.cpp)
  target_link_libraries(test_sdf_map sdf_slam_core)
  
  ament_add_gtest(test_ekf tests/test_ekf.cpp)
  target_link_libraries(test_ekf sdf_slam_core)
  
  ament_add_gtest(test_icp tests/test_icp.cpp)
  target_link_libraries(test_icp sdf_slam_core)
endif()

ament_package()
