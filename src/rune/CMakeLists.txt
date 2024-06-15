cmake_minimum_required(VERSION 3.8)
project(rune)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake_auto REQUIRED)

# find_package(rclcpp REQUIRED)
# find_package(std_msgs REQUIRED)
# find_package(sensor_msgs REQUIRED)
# find_package(geometry_msgs REQUIRED)
# find_package(tf2 REQUIRED)
# find_package(tf2_eigen REQUIRED)
# find_package(tf2_geometry_msgs REQUIRED)
# find_package(cv_bridge REQUIRED)
# find_package(image_transport REQUIRED)
# find_package(OpenCV REQUIRED)
# find_package(rune_sys_interfaces REQUIRED)
# find_package(drivers_interfaces REQUIRED)
# find_package(rclcpp_components REQUIRED)
find_package(Ceres REQUIRED)
ament_auto_find_build_dependencies()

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

# RecognitionNode
# file(GLOB RecognitionNodeSrc CONFIGURE_DEPENDS src/recognition/*.cpp)
# add_library(recognition_node_component ${RecognitionNodeSrc})
# ament_target_dependencies(recognition_node_component
# rclcpp rclcpp_components sensor_msgs cv_bridge image_transport OpenCV rune_sys_interfaces geometry_msgs tf2_geometry_msgs tf2_eigen tf2)
# rclcpp_components_register_node(
# recognition_node_component
# PLUGIN "rune::RecognitionNode"
# EXECUTABLE recognition_node
# )
# ament_export_targets(export_recognition_node_component)
# install(TARGETS recognition_node_component
# EXPORT export_recognition_node_component
# ARCHIVE DESTINATION lib
# LIBRARY DESTINATION lib
# RUNTIME DESTINATION bin
# )
ament_auto_add_library(recognition_node SHARED
  DIRECTORY src/recognition)
target_include_directories(recognition_node PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(recognition_node
  ${OpenCV_LIBS})
rclcpp_components_register_node(recognition_node
  PLUGIN rune::RecognitionNode
  EXECUTABLE recognition_module
)

# TransformNode
# file(GLOB TransformNodeSrc CONFIGURE_DEPENDS src/transform/*.cpp)
# add_library(transform_node_component ${TransformNodeSrc})
# ament_target_dependencies(transform_node_component
# rclcpp rclcpp_components sensor_msgs rune_sys_interfaces geometry_msgs tf2_geometry_msgs tf2_eigen tf2)
# rclcpp_components_register_node(
# transform_node_component
# PLUGIN "rune::TransformNode"
# EXECUTABLE transform_node
# )
# ament_export_targets(export_transform_node_component)
# install(TARGETS transform_node_component
# EXPORT export_transform_node_component
# ARCHIVE DESTINATION lib
# LIBRARY DESTINATION lib
# RUNTIME DESTINATION bin
# )
ament_auto_add_library(transform_node SHARED
  DIRECTORY src/transform)
target_include_directories(transform_node PUBLIC ${OpenCV_INCLUDE_DIRS})
rclcpp_components_register_node(transform_node
  PLUGIN rune::TransformNode
  EXECUTABLE transform_module
)

# PredictionNode
# file(GLOB PredictionNodeSrc CONFIGURE_DEPENDS src/prediction/*.cpp)
# add_library(prediction_node_component ${PredictionNodeSrc})
# target_link_libraries(prediction_node_component Ceres::ceres)
# ament_target_dependencies(prediction_node_component
# rclcpp rclcpp_components sensor_msgs rune_sys_interfaces OpenCV geometry_msgs tf2_geometry_msgs tf2_eigen tf2)
# rclcpp_components_register_node(
# prediction_node_component
# PLUGIN "rune::PredictionNode"
# EXECUTABLE prediction_node
# )
# ament_export_targets(export_prediction_node_component)
# install(TARGETS prediction_node_component
# EXPORT export_prediction_node_component
# ARCHIVE DESTINATION lib
# LIBRARY DESTINATION lib
# RUNTIME DESTINATION bin
# )
ament_auto_add_library(prediction_node SHARED
  DIRECTORY src/prediction)
target_include_directories(prediction_node PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(prediction_node
  Ceres::ceres)
rclcpp_components_register_node(prediction_node
  PLUGIN rune::PredictionNode
  EXECUTABLE prediction_module
)

# ControlNode
# file(GLOB ControlNodeSrc CONFIGURE_DEPENDS src/control/*.cpp)
# add_library(control_node_component ${ControlNodeSrc})
# ament_target_dependencies(control_node_component
# rclcpp rclcpp_components sensor_msgs rune_sys_interfaces drivers_interfaces geometry_msgs tf2_geometry_msgs tf2_eigen tf2)
# rclcpp_components_register_node(
# control_node_component
# PLUGIN "rune::ControlNode"
# EXECUTABLE control_node
# )
# ament_export_targets(export_control_node_component)
# install(TARGETS control_node_component
# EXPORT export_control_node_component
# ARCHIVE DESTINATION lib
# LIBRARY DESTINATION lib
# RUNTIME DESTINATION bin
# )
ament_auto_add_library(control_node SHARED
  DIRECTORY src/control)
target_include_directories(control_node PUBLIC ${OpenCV_INCLUDE_DIRS})
rclcpp_components_register_node(control_node
  PLUGIN rune::ControlNode
  EXECUTABLE control_module
)

ament_auto_add_library(test_node SHARED
  DIRECTORY src/test)
target_include_directories(test_node PUBLIC ${OpenCV_INCLUDE_DIRS})
rclcpp_components_register_node(test_node
    PLUGIN rune::TestNode
    EXECUTABLE test_module
)

# install(DIRECTORY video DESTINATION share/${PROJECT_NAME}) # 测试用视频

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
)

# install(DIRECTORY video DESTINATION share/${PROJECT_NAME}) # 测试用视频
# install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# ament_package()