cmake_minimum_required(VERSION 3.8)
project(fire_control_package)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED on)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(fire_control_node SHARED
        DIRECTORY src)
target_include_directories(fire_control_node PUBLIC ${Eigen3_INCLUDE_DIR})

add_subdirectory(3rdparty/TinyMPC)
target_link_libraries(fire_control_node tinympcstatic)

rclcpp_components_register_node(fire_control_node
        PLUGIN rm::FireControlNode
        EXECUTABLE fire_control_module
)


#add_executable(fire_control_node src/fire_control_node.cpp)
#target_include_directories(fire_control_node PUBLIC
#  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#  $<INSTALL_INTERFACE:include>)
#target_compile_features(fire_control_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
#
#install(TARGETS fire_control_node
#  DESTINATION lib/${PROJECT_NAME})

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
