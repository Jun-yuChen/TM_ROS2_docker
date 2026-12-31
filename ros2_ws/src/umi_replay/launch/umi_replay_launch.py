"""Start stream_control_node configured for UMI replay.

The replay node itself needs a keyboard (it waits for Enter), and `ros2 launch`
does not forward stdin, so by default it is NOT started here. Run it in a second
terminal:
    ros2 run umi_replay umi_replay
or pass with_replay:=true to open it in an xterm (needs xterm in the container).

The limits below must match config/replay.yaml -> stream.
NOTE: stream_control's own launch files set 'rotation_speed_limit_dp', but the node
declares 'rotation_speed_limit_dps', so there the value is ignored and the node's
default of 2.0 deg/s is used. Here the correct name is used.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory('umi_replay'), 'config', 'replay.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=default_cfg),
        DeclareLaunchArgument('with_replay', default_value='false'),

        Node(
            package='stream_control',
            executable='stream_control_node',
            name='pvt_stream_control',
            output='screen',
            parameters=[{
                'command_service': 'pvt_command',
                'obs_hz': 1000.0,
                'obs_log_period_s': 0.2,
                'settle_vz_thr': 0.002,
                'settle_hold_s': 0.6,
                'settle_timeout_s': 12.0,
                'max_inflight': 5,
                'ack_over_period_ratio': 1.0,
                'overload_consecutive': 3,
                'output_dir': 'pvt_out',
                'output_prefix': 'umi_replay',
                'cmd_history_window_s': 2.0,
                # Safety limits (keep in sync with replay.yaml stream.*)
                'translation_speed_limit_mps': 0.2,
                'rotation_speed_limit_dps': 40.0,
                'translation_step_limit_m': 0.002,   # Effectively 0.2 m/s (100 Hz control frequency so *100)
                'rotation_step_limit_deg': 0.4,
                'stall_timeout_s': 0.5,
            }],
        ),

        Node(
            package='umi_replay',
            executable='umi_replay',
            name='umi_replay',
            output='screen',
            prefix='xterm -hold -e',
            condition=IfCondition(LaunchConfiguration('with_replay')),
            parameters=[{'config_file': LaunchConfiguration('config_file')}],
        ),
    ])
