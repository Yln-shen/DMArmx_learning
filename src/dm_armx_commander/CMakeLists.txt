cmake_minimum_required(VERSION 3.20)
project(dm_armx_commander)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(control_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(dm_armx_interfaces REQUIRED)


add_executable(moveit src/moveit.cpp)

add_executable(commander_template src/commander_template.cpp)

add_executable(mtc_tutorial src/mtc_tutorial.cpp)

add_executable(gripper_grasp_server src/gripper_grasp_server.cpp)

target_link_libraries(gripper_grasp_server
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  rclcpp_action::rclcpp_action
  control_msgs::control_msgs
  sensor_msgs::sensor_msgs
  std_msgs::std_msgs
  trajectory_msgs::trajectory_msgs
  dm_armx_interfaces::dm_armx_interfaces
)

target_link_libraries(mtc_tutorial
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  control_msgs::control_msgs
  dm_armx_interfaces::dm_armx_interfaces
  moveit_ros_planning_interface::moveit_ros_planning_interface
  moveit_task_constructor_core::moveit_task_constructor_core
  moveit_task_constructor_core::moveit_task_constructor_core_stages
  tf2_eigen::tf2_eigen
)

target_link_libraries(moveit
  rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_ros_planning_interface
  moveit_task_constructor_core::moveit_task_constructor_core
)

target_link_libraries(commander_template PUBLIC
  rclcpp::rclcpp
  moveit_ros_planning_interface::moveit_ros_planning_interface
  moveit_task_constructor_core::moveit_task_constructor_core
  example_interfaces::example_interfaces
  geometry_msgs::geometry_msgs
  moveit_msgs::moveit_msgs
  tf2::tf2
  dm_armx_interfaces::dm_armx_interfaces
)

install(
  TARGETS
    moveit
    commander_template
    mtc_tutorial
    gripper_grasp_server
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
