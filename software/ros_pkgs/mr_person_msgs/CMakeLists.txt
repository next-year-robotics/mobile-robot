cmake_minimum_required(VERSION 3.8)
project(mr_person_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LegCandidate.msg"
  "msg/LegCandidateArray.msg"
  "msg/PersonCandidate.msg"
  "msg/PersonCandidateArray.msg"
  "msg/TargetFusionDebug.msg"
  DEPENDENCIES std_msgs builtin_interfaces
)

ament_package()
