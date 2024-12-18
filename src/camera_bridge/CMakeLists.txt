cmake_minimum_required(VERSION 3.8)
project(camera_bridge)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
# find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(ament_cmake_auto REQUIRED) 
find_package(OpenCV 4.5.4 REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(HIK SHARED src/HIK.cpp)
target_link_directories(HIK PUBLIC /opt/MVS/lib/64)
install(DIRECTORY /opt/MVS/lib/64/
        DESTINATION lib)
target_include_directories(HIK PUBLIC ${OpenCV_INCLUDE_DIRS} /opt/MVS/include)
target_link_libraries(HIK MvCameraControl ${OpenCV_LIBS})


rclcpp_components_register_node(HIK
        PLUGIN CameraBridge::HIK
        EXECUTABLE CameraBridge_HIK_module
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
    # camera_matrix
)
