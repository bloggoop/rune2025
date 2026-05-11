import os
from ament_index_python.packages import get_package_share_directory

# 比赛使用参数
# rune_reco_config = os.path.join(
#     get_package_share_directory('rune'),
#     'config',
#     'reco_config.yaml'
# )
# # 家里测试使用参数
# rune_reco_hometest_config = os.path.join(
#     get_package_share_directory('rune'),
#     'config',
#     'reco_home_test.yaml'
# )
# rune_control_config = os.path.join(
#     get_package_share_directory('rune'), 'config', 'control_node.yaml'
# )
rune_tracker_config = os.path.join(
    get_package_share_directory('rune'), 'config', 'tracker_node.yaml'
)
openvino_config = os.path.join(
    get_package_share_directory('rune'), 'config', 'OpenVINO_rune.yaml')
rune_predict_config= os.path.join(
    get_package_share_directory('rune'), 'config', 'predict_config.yaml')