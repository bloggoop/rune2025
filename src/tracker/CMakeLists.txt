cmake_minimum_required(VERSION 3.8)
project(tracker)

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
find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV 4.5.4 REQUIRED)
find_package(Ceres REQUIRED)
find_package(OpenCV 4.5.4 REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

ament_auto_find_build_dependencies()

# CV Model
ament_auto_add_library(CV_Model SHARED
        DIRECTORY src/CV_Model)
target_link_libraries(CV_Model Ceres::ceres)
rclcpp_components_register_node(CV_Model
        PLUGIN rm::tracker::CV_Model
        EXECUTABLE CV_Model_module)
# Normal Spinning Model
ament_auto_add_library(NormalSpinning_Model SHARED
        DIRECTORY src/NormalSpinning_Model)
target_link_libraries(NormalSpinning_Model Ceres::ceres)
rclcpp_components_register_node(NormalSpinning_Model
        PLUGIN rm::tracker::NormalSpinning_Model
        EXECUTABLE NormalSpinning_Model_module)
# Normal Outpost Model New
ament_auto_add_library(OutpostSpin_Model SHARED
        DIRECTORY src/OutpostSpin_Model)
target_link_libraries(OutpostSpin_Model Ceres::ceres)
rclcpp_components_register_node(OutpostSpin_Model
        PLUGIN rm::tracker::OutpostSpin_Model
        EXECUTABLE OutpostSpin_Model_module)
# Normal Spinning Model PEKF
ament_auto_add_library(NormalSpinning_Model_pekf SHARED
        DIRECTORY src/NormalSpinning_Model_pekf)
target_link_libraries(NormalSpinning_Model_pekf Ceres::ceres  ${OpenCV_LIBS})
rclcpp_components_register_node(NormalSpinning_Model_pekf
        PLUGIN rm::tracker::NormalSpinning_Model_pekf
        EXECUTABLE NormalSpinning_Model_pekf_module)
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
        launch
        config)
