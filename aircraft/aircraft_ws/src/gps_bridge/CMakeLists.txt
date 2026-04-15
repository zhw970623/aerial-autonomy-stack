cmake_minimum_required(VERSION 3.8)
project(gps_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(gps_bridge_node src/gps_bridge_node.cpp)
target_include_directories(gps_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(gps_bridge_node
  rclcpp
  px4_msgs
  sensor_msgs
  std_msgs
)

install(TARGETS gps_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_navsatfix_cov test/test_navsatfix_cov.cpp)
  target_include_directories(test_navsatfix_cov PRIVATE include)
  ament_target_dependencies(test_navsatfix_cov sensor_msgs)

  ament_add_gtest(test_fix_type_map test/test_fix_type_map.cpp)
  target_include_directories(test_fix_type_map PRIVATE include)
  ament_target_dependencies(test_fix_type_map sensor_msgs)
endif()

ament_export_include_directories(include)
ament_package()
