import os
from ament_index_python.packages import get_package_share_directory

information_camera_config = os.path.join(
    get_package_share_directory('information_package'), 'config', 'camera_params.yaml')