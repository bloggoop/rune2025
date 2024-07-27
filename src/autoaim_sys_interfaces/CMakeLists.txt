cmake_minimum_required(VERSION 3.8)
project(autoaim_sys_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
ament_auto_find_build_dependencies()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetState.msg"
  "msg/Armor.msg"
  "msg/DebugExpense.msg"
  "msg/SerialData.msg"
  "msg/Unit.msg"
  "msg/Units.msg"
  "msg/TrackedArmor.msg"
  "msg/SpinningState.msg"
  "msg/TrackedUnit.msg"
  "msg/TrackedUnits.msg"
  "msg/TrackedSpinningUnit.msg"
  "msg/TrackedSpinningUnits.msg"
  "msg/TrackedRune.msg"
  "msg/FireControlDebug.msg"
  "msg/InformationDebug.msg"
  "msg/CvTrackerDebug.msg"
  "msg/NormalSpinningTrackerDebug.msg"
  "msg/BalanceSpinningTrackerDebug.msg"
  "msg/OutpostSpinningTrackerDebug.msg"
  "msg/TransformDebug.msg"
  "msg/InvincibleState.msg"
  DEPENDENCIES geometry_msgs # Add packages that above messages depend on, in this case geometry_msgs for Sphere.msg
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

ament_package()
