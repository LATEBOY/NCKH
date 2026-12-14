from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    gz_world_arg = DeclareLaunchArgument(
        "world_name",
        default_value="landing_arena",
        description="Gazebo Harmonic world name",
    )
    model_name_arg = DeclareLaunchArgument(
        "model_name",
        default_value="x500_mono_cam_down_0",
        description="PX4 Gazebo drone model instance name",
    )

    world_name = LaunchConfiguration("world_name")
    model_name = LaunchConfiguration("model_name")

    # Gazebo Harmonic camera topic for x500_mono_cam_down
    gz_cam_info = [
        "/world/",
        world_name,
        "/model/",
        model_name,
        "/link/camera_link/sensor/imager/camera_info",
    ]
    gz_cam_image = [
        "/world/",
        world_name,
        "/model/",
        model_name,
        "/link/camera_link/sensor/imager/image",
    ]

    camera_info_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_camera_info_bridge",
        arguments=[
            [
                gz_cam_info[0], world_name, gz_cam_info[2], model_name, gz_cam_info[4],
                "@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            ]
        ],
        remappings=[
            (
                [gz_cam_info[0], world_name, gz_cam_info[2], model_name, gz_cam_info[4]],
                "/camera/camera_info",
            )
        ],
        output="screen",
    )

    image_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        name="gz_camera_image_bridge",
        arguments=[
            [gz_cam_image[0], world_name, gz_cam_image[2], model_name, gz_cam_image[4]]
        ],
        remappings=[
            (
                [gz_cam_image[0], world_name, gz_cam_image[2], model_name, gz_cam_image[4]],
                "/camera/image_raw",
            )
        ],
        output="screen",
    )

    return LaunchDescription([
        gz_world_arg,
        model_name_arg,
        camera_info_bridge,
        image_bridge,
    ])
