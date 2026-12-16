"""Run in place of robot_vision.launch.py for the pitch/roll experiment."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera = PathJoinSubstitution(
        [FindPackageShare("insta360_usb_cam"), "config", "camera_info_config.yaml"]
    )
    vision = PathJoinSubstitution(
        [FindPackageShare("robot_vision"), "config", "vision.yaml"]
    )
    zeros = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name in ("pitch_zero_deg", "roll_zero_deg")
    }
    return LaunchDescription([
        DeclareLaunchArgument("pitch_zero_deg", default_value="0.0"),
        DeclareLaunchArgument("roll_zero_deg", default_value="0.0"),
        Node(
            package="localization",
            executable="corrected_camera.py",
            name="camera_node",
            parameters=[camera, vision, zeros],
            output="screen",
        ),
        Node(
            package="robot_vision",
            executable="pan_tilt_node",
            name="pan_tilt_node",
            parameters=[vision],
            output="screen",
        ),
    ])
