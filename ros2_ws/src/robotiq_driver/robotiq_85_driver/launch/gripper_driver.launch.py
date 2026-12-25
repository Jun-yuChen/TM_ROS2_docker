from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    num_grippers_arg = DeclareLaunchArgument("num_grippers", default_value="1")
    comport_arg = DeclareLaunchArgument("comport", default_value="/dev/ttyUSB0")
    baud_arg = DeclareLaunchArgument("baud", default_value="115200")
    sim_mode_arg = DeclareLaunchArgument(
        "sim_mode",
        default_value="false",
        description="Enable simulation mode (fake gripper, no hardware required)",
    )

    gripper_driver_node = Node(
        package="robotiq_85_driver",
        executable="robotiq_85_driver",
        name="robotiq_85_driver",
        parameters=[
            {"num_grippers": LaunchConfiguration("num_grippers")},
            {"comport": LaunchConfiguration("comport")},
            {"baud": ParameterValue(LaunchConfiguration("baud"), value_type=str)},
            {"sim_mode": LaunchConfiguration("sim_mode")},
        ],
        output="screen",
    )

    return LaunchDescription([num_grippers_arg, comport_arg, baud_arg, sim_mode_arg, gripper_driver_node])
