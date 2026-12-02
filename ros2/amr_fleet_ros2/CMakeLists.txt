cmake_minimum_required(VERSION 3.16)
project(amr_fleet_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(amr_fleet_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nlohmann_json REQUIRED)
find_library(MOSQUITTO_LIBRARY NAMES mosquitto REQUIRED)

add_library(amr_fleet_core
  src/protocol_parser.cpp
  src/diagnostics_node.cpp
)
target_include_directories(amr_fleet_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(amr_fleet_core
  amr_fleet_interfaces
  diagnostic_msgs
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
)
target_link_libraries(amr_fleet_core nlohmann_json::nlohmann_json)

add_executable(fleet_mqtt_bridge_node
  src/fleet_mqtt_bridge_node.cpp
)
target_link_libraries(fleet_mqtt_bridge_node
  amr_fleet_core
  ${MOSQUITTO_LIBRARY}
)
ament_target_dependencies(fleet_mqtt_bridge_node
  amr_fleet_interfaces
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2_ros
)

add_executable(fleet_diagnostics_node
  src/fleet_diagnostics_node.cpp
)
target_link_libraries(fleet_diagnostics_node
  amr_fleet_core
)
ament_target_dependencies(fleet_diagnostics_node
  amr_fleet_interfaces
  diagnostic_msgs
  geometry_msgs
  rclcpp
  std_msgs
)

install(TARGETS amr_fleet_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS fleet_mqtt_bridge_node fleet_diagnostics_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_protocol_parser test/test_protocol_parser.cpp)
  target_link_libraries(test_protocol_parser amr_fleet_core)

  ament_add_gtest(test_diagnostics_node test/test_diagnostics_node.cpp)
  target_link_libraries(test_diagnostics_node amr_fleet_core)
endif()

ament_package()
