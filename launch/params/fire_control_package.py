import os
from ament_index_python.packages import get_package_share_directory

fire_control_config = os.path.join(
    get_package_share_directory('fire_control_package'), 'config', 'fire_params.yaml')

bullet_solve_config = os.path.join(
    get_package_share_directory('fire_control_package'), 'config', 'bullet_params.yaml')