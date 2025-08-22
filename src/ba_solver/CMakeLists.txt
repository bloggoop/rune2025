cmake_minimum_required(VERSION 3.10)
project(ba_solver)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-O3)
add_definitions(-Werror)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR}/cmake_modules)

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)
find_package(G2O REQUIRED)
find_package(Sophus REQUIRED)
ament_auto_find_build_dependencies()

message(STATUS "G2O_INCLUDE_DIR: ${G2O_INCLUDE_DIR}")
message(STATUS "G2O_LIBRARIES: ${G2O_LIBRARIES}")

# 强制添加g2o头文件路径（解决include出错核心）
 include_directories(/usr/local/g2o/include)

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_include_directories(${PROJECT_NAME} PUBLIC
  ${OpenCV_INCLUDE_DIRS}
  ${G2O_INCLUDE_DIR}
  ${Sophus_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  ${OpenCV_LIBS}
  /usr/local/g2o/lib/libg2o_core.so
  /usr/local/g2o/lib/libg2o_stuff.so
  /usr/local/g2o/lib/libg2o_types_slam3d.so
  /usr/local/g2o/lib/libg2o_types_sba.so
  /usr/local/g2o/lib/libg2o_types_sim3.so
  /usr/local/g2o/lib/libg2o_solver_dense.so
  /usr/local/g2o/lib/libg2o_solver_eigen.so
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
  launch
)