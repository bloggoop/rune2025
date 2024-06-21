source /opt/ros/humble/setup.sh
./colcon_build.sh
source ./install/local_setup.sh
ros2 launch ./launch/sentry_autoaim.launch.py 