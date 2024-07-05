import launch
import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

# ------------------------------------------ rune config ----------------------------------------- #
rune_recognition_config = os.path.join(
    get_package_share_directory('rune'),
    'config',
    'recognition_node.yaml'
)
rune_hometest_reco_config = os.path.join(
    get_package_share_directory('rune'),
    'config',
    'hometest_reco_node.yaml'
)
rune_control_config = os.path.join(
    get_package_share_directory('rune'),
    'config',
    'control_node.yaml'
)

def generate_launch_description():
    rune_container = ComposableNodeContainer(
            name='rune_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                # ComposableNode(
                #     package='rune',
                #     plugin='rune::ControlNode',
                #     name='control_node',
                #     namespace='rune',
                #     parameters=[rune_control_config],
                #     extra_arguments=[{'use_intra_process_comms': True}]
                # ),

                # ComposableNode(
                #     package='rune',
                #     plugin='rune::TransformNode',
                #     name='transform_node',
                #     namespace='rune',
                #     extra_arguments=[{'use_intra_process_comms': True}]
                # ),

                ComposableNode(
                    package='rune',
                    plugin='rune::RecognitionNode',
                    name='recognition_node',
                    namespace='rune',
                    parameters=[rune_recognition_config],
                    extra_arguments=[{'use_intra_process_comms': True}]
                ),

                # ComposableNode(
                #     package='rune',
                #     plugin='rune::PredictionNode',
                #     name='prediction_node',
                #     namespace='rune',
                #     extra_arguments=[{'use_intra_process_comms': True}]
                # ),

                ComposableNode(
                    package='rune',
                    plugin='rune::TestNode',
                    name='test_node',
                    namespace='rune'
                )
            ],
            output='both',
    )

    return launch.LaunchDescription([rune_container])