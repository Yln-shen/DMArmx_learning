cmake_minimum_required(VERSION 3.20)
project(detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc geometry)
# 检测节点（发布 /detector/cube_info）
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(dm_armx_interfaces REQUIRED)

# ---- 检测算法库 ----
add_library(detector SHARED src/detector.cpp)

target_include_directories(detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(detector PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(detector PUBLIC
  ${OpenCV_LIBS}
)

install(
  TARGETS detector
  EXPORT export_detector
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
# 检测参数（色窗等），launch 里按 share 路径读取
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

ament_export_targets(export_detector HAS_LIBRARY_TARGET)

# ---- 检测节点 ----
add_executable(cube_detector_node src/cube_detector_node.cpp)
target_include_directories(cube_detector_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(cube_detector_node
  detector
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  sensor_msgs::sensor_msgs
  cv_bridge::cv_bridge
  dm_armx_interfaces::dm_armx_interfaces
)
install(TARGETS cube_detector_node DESTINATION lib/${PROJECT_NAME})

ament_export_dependencies(rclcpp rclcpp_lifecycle sensor_msgs cv_bridge dm_armx_interfaces)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
