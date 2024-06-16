cmake_minimum_required (VERSION 3.8)
project(ros_camera)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

set(CamMDVS ON)
set(CamHK OFF)
set(CamIRay OFF)

find_package(ament_cmake_auto REQUIRED) 
find_package(OpenCV REQUIRED)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
ament_auto_find_build_dependencies()


include_directories(
    ${SOURCE_DIR} 
    ${OpenCV_INCLUDE_DIRS} 
    /usr/include
    /opt/MVS/include
    /home/phieluh/MDVS_sdk/include
)

if(CamHK)
    include_directories(/opt/MVS/include)
    ament_auto_add_library(HKCam SHARED DIRECTORY src/hik)
    target_link_directories(HKCam PUBLIC /opt/MVS/lib/64)
    install(DIRECTORY /opt/MVS/lib/64/
        DESTINATION lib)
    target_link_libraries(HKCam MvCameraControl ${OpenCV_LIBS})    
    rclcpp_components_register_node(HKCam
        PLUGIN rmCamera::HKCam
        EXECUTABLE hk_cam_module)
endif()

if(CamMDVS)
    include_directories(/home/phieluh/MDVS_sdk/include)
    ament_auto_add_library(mdvsCam SHARED DIRECTORY src/mdvs)
    target_link_directories(mdvsCam PUBLIC /home/phieluh/MDVS_sdk/lib/x64)
    install(DIRECTORY /home/phieluh/MDVS_sdk/lib/x64/
        DESTINATION lib)
    target_link_libraries(mdvsCam MVSDK ${OpenCV_LIBS}) 
    rclcpp_components_register_node(mdvsCam
        PLUGIN rmCamera::mdvsCam
        EXECUTABLE mdvs_cam_module)
endif()

ament_auto_package(
    INSTALL_TO_SHARE
    config
    launch
    camera_matrix
)
