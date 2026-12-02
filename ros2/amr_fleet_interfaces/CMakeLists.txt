cmake_minimum_required(VERSION 3.16)
project(amr_fleet_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FleetKpi.msg"
  "srv/DispatchOrder.srv"
  "srv/RobotCommand.srv"
  "srv/ZoneControl.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
