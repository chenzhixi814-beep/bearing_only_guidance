cmake_minimum_required(VERSION 3.10)
project(bearing_only_guidance_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(simulation_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TruthSnapshot.msg" "msg/BearingObservation.msg" "msg/GuidanceStatus.msg" "msg/LosRateNed.msg"
  DEPENDENCIES std_msgs simulation_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
