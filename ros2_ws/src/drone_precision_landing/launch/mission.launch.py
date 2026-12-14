import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("drone_precision_landing")
    sim_params = os.path.join(pkg_share, "config", "mission_params.yaml")
    real_params = os.path.join(pkg_share, "config", "mission_params_real.yaml")

    use_real_arg = DeclareLaunchArgument(
        "use_real",
        default_value="false",
        description="Set true to use mission_params_real.yaml for F450 + Pi 5 hardware",
    )
    use_real = LaunchConfiguration("use_real")

    def make_nodes(params_file: str, condition):
        return [
            Node(
                package="drone_precision_landing",
                executable="vision_node",
                name="vision_node",
                parameters=[params_file],
                condition=condition,
                output="screen",
            ),
            Node(
                package="drone_precision_landing",
                executable="landmark_map_node",
                name="landmark_map_node",
                parameters=[params_file],
                condition=condition,
                output="screen",
            ),
            Node(
                package="drone_precision_landing",
                executable="mission_state_machine",
                name="mission_state_machine",
                parameters=[params_file, {"params_file_path": params_file}],
                condition=condition,
                output="screen",
            ),
        ]

    return LaunchDescription([
        use_real_arg,
        *make_nodes(sim_params, UnlessCondition(use_real)),
        Node(
            package="camera_ros",
            executable="camera_node",
            name="camera",
            parameters=[{
                "width": 640,
                "height": 480,
                "format": "BGR888",
                "AeEnable": False,
                "ExposureTime": 1500,
            }],
            condition=IfCondition(use_real),
            output="screen",
        ),
        *make_nodes(real_params, IfCondition(use_real)),
    ])
