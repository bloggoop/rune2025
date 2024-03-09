cmake_minimum_required (VERSION 3.8)
project(camera_sdk)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

find_package (ament_cmake_auto REQUIRED) 
find_package (OpenCV REQUIRED)
set (CMAKE_EXPORT_COMPILE_COMMANDS ON)

ament_auto_find_build_dependencies ()

include_directories(
    ${SOURCE_DIR} 
    ${OpenCV_INCLUDE_DIRS} 
    /usr/include
    /opt/MVS/include
)

ament_auto_add_library(HKCam SHARED
    DIRECTORY src)

target_link_directories(HKCam PUBLIC /opt/MVS/lib/64)
install(
    DIRECTORY /opt/MVS/lib/64/
    DESTINATION lib
)


target_link_libraries(HKCam MvCameraControl ${OpenCV_LIBS})

rclcpp_components_register_node(HKCam
    PLUGIN rmCamera::RosCam
    EXECUTABLE HKCam_module)

ament_auto_package(
    INSTALL_TO_SHARE
    config
    launch
)
