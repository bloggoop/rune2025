cmake_minimum_required (VERSION 3.8)
project(sentry_camera)

find_package (ament_cmake_auto REQUIRED) 
find_package (OpenCV REQUIRED)

ament_auto_find_build_dependencies ()

include_directories(
	${SOURCE_DIR} 
    ${OpenCV_INCLUDE_DIRS} 
    /usr/include
    /opt/MVS/include
#    /opt/HuarayTech/MVviewer/include
)

#ament_auto_add_executable ( RosNode
#    src/main.cpp )
#
#ament_auto_add_executable ( MDVSCam
#    src/MDVSCam.cpp )

#ament_auto_add_executable ( HKCam
#    src/HKCam.cpp )

ament_auto_add_library(HKCam SHARED
		DIRECTORY src)

#target_link_libraries(MDVSCam /lib/libMVSDK.so)
target_link_libraries(HKCam /opt/MVS/lib/64/libMvCameraControl.so ${OpenCV_LIBS})

rclcpp_components_register_node(HKCam
		PLUGIN rm::CamNodeHK
		EXECUTABLE HKCam_module)

ament_auto_package(
		INSTALL_TO_SHARE
		launch
)
