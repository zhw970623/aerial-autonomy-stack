cmake_minimum_required(VERSION 3.8)
project(ekf_to_px4_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(ekf_to_px4_bridge_node src/ekf_to_px4_bridge_node.cpp)
target_include_directories(ekf_to_px4_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(ekf_to_px4_bridge_node Eigen3::Eigen)
ament_target_dependencies(ekf_to_px4_bridge_node
  rclcpp
  px4_msgs
  nav_msgs
  geometry_msgs
)

install(TARGETS ekf_to_px4_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_enu2ned test/test_enu2ned.cpp)
  target_include_directories(test_enu2ned PRIVATE include)
  target_link_libraries(test_enu2ned Eigen3::Eigen)

  ament_add_gtest(test_timestamp_monotonic test/test_timestamp_monotonic.cpp)
  target_include_directories(test_timestamp_monotonic PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_dependencies(Eigen3 eigen3_cmake_module)
ament_package()
