cmake_minimum_required(VERSION 3.20)
project(dm_armx_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# PickPlace.srv 里用了 geometry_msgs/PoseStamped
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PoseCommand.msg"
  "msg/CubeInfo.msg"
  "msg/CubesMsg.msg"
  "action/GripperGrasp.action"
  "srv/PickPlace.srv"
  DEPENDENCIES geometry_msgs
 )

ament_export_dependencies(rosidl_default_runtime geometry_msgs)

ament_package()
