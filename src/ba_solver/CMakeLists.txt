cmake_minimum_required(VERSION 3.8)
project(ba_solver)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(g2o REQUIRED)
find_package(Sophus REQUIRED)
find_package(autoaim_sys_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
ament_auto_find_build_dependencies()

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
  ${g2o_INCLUDE_DIRS}
  ${Sophus_INCLUDE_DIRS}
)

ament_auto_add_library(ba_solver SHARED
  DIRECTORY src
)

target_link_libraries(ba_solver
  ${OpenCV_LIBS}
  ${g2o_LIBRARIES}
  ${Sophus_LIBRARIES}
)

rclcpp_components_register_node(ba_solver
  PLUGIN rm::basolver::BaSolver
  EXECUTABLE ba_solver_module
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY include/
  DESTINATION include
)

ament_auto_package(
  INSTALL_TO_SHARE
)