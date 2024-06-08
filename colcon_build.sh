source /opt/ros/humble/setup.bash
colcon build --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source ./install/local_setup.sh
