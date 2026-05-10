import os
from ament_index_python.packages import get_package_share_directory

serial_bridge_config = os.path.join(
    get_package_share_directory('drivers'), 'config', 'serial_config.yaml')