from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os


def generate_launch_description():
    config = os.path.join(get_package_share_directory('scara_chess_game'), 'config', 'arm.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('can_interface', default_value='can0', description='SocketCAN FD interface'),
        DeclareLaunchArgument('arm_config', default_value=config, description='Calibrated joint positions and contact depths'),
        DeclareLaunchArgument('preview_port', default_value='8765', description='Loopback inference viewer, 0 disables'),
        DeclareLaunchArgument('model_manifest', default_value=os.path.join(get_package_share_directory('scara_chess_vision'), 'models', 'v6-team-rotation', 'model.json'), description='JSON metadata for the trained ONNX classifier'),
        Node(package='scara_chess_io', executable='pcb_node', output='screen',
             parameters=[{'can_interface': LaunchConfiguration('can_interface')}]),
        Node(package='scara_chess_vision', executable='vision_node', output='screen',
             parameters=[{'preview_port': ParameterValue(LaunchConfiguration('preview_port'), value_type=int),
                          'model_manifest': ParameterValue(LaunchConfiguration('model_manifest'), value_type=str)}]),
        Node(package='scara_chess_rules', executable='illegal_move_node', output='screen'),
        Node(package='scara_chess_rules', executable='stockfish_node', output='screen'),
        Node(package='scara_chess_game', executable='orchestrator_node', output='screen',
             parameters=[{'arm_config': LaunchConfiguration('arm_config')}]),
    ])
