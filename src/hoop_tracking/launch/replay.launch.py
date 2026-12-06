from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "root": ".",
        "case": "all",
        "raw_root": "",
        "rate": "1.0",
        "headless": "true",
        "record": "",
    }
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]
        + [
            Node(
                package="hoop_tracking",
                executable="replay",
                name="hoop_replay",
                output="screen",
                parameters=[
                    {
                        name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                        for name, kind in (
                            ("root", str), ("case", str), ("raw_root", str),
                            ("rate", float), ("headless", bool), ("record", str),
                        )
                    }
                ],
            )
        ]
    )
