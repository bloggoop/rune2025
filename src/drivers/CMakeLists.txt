cmake_minimum_required(VERSION 3.8)
project(drivers)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
ament_auto_find_build_dependencies()

include_directories(3rdparty/serial/include)

ament_auto_add_library(serial_bridge SHARED
        DIRECTORY src
        3rdparty/serial/src/serial.cc
        3rdparty/serial/src/impl/unix.cc
        3rdparty/serial/src/impl/list_ports/list_ports_linux.cc)


target_compile_features(serial_bridge PUBLIC c_std_99 cxx_std_20)  # Require C99 and C++20

rclcpp_components_register_node(serial_bridge
        PLUGIN drivers::SerialBridge
        EXECUTABLE serial_bridge_node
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
)
