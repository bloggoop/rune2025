source /opt/ros/humble/setup.sh
source install/local_setup.sh
ros2 launch foxglove_bridge foxglove_bridge_launch.xml \
  address:=0.0.0.0 port:=8765 \
