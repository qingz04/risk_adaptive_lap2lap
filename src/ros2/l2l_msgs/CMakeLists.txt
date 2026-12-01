cmake_minimum_required(VERSION 3.8)
project(l2l_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrackPosition.msg"
  "msg/SpeedProfile.msg"
  "msg/RiskReport.msg"
  "msg/LapSummary.msg"
  "msg/Attribution.msg"
  "msg/MemoryUpdate.msg"
  "msg/EnvConstraint.msg"
  "msg/RunState.msg"
  DEPENDENCIES std_msgs
)

ament_package()
