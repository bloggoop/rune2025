cmake_minimum_required(VERSION 3.8)
project(recognition_package)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
#find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
find_package(OpenCV 4.5.4 REQUIRED)
find_package(OpenVINO REQUIRED
        PATHS /opt/intel/openvino_2023.0.2/runtime/cmake)

set(OpenVINO_INCLUDE_DIRS /opt/intel/openvino_2023.0.2/runtime/include)
ament_auto_find_build_dependencies()

 ament_auto_add_library(recognition_node SHARED
   DIRECTORY src)
target_include_directories(recognition_node PUBLIC ${OpenCV_INCLUDE_DIRS} ${OpenVINO_INCLUDE_DIRS})
target_link_libraries(recognition_node
        ${OpenCV_LIBS}
        openvino::runtime)


rclcpp_components_register_node(recognition_node
        PLUGIN rm::RecognitionNode
        EXECUTABLE recognition_module
)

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

ament_auto_package(
  INSTALL_TO_SHARE
	config
	launch
    models
)
