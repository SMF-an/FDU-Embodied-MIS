from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "device",
                default_value="/dev/v4l/by-id/usb-HES-251107-K_Medsurg_20200727_110-video-index0",
            ),
            DeclareLaunchArgument("width", default_value="800"),
            DeclareLaunchArgument("height", default_value="600"),
            DeclareLaunchArgument("fps", default_value="30.0"),
            DeclareLaunchArgument("image_topic", default_value="/camera/camera/color/image_raw"),
            DeclareLaunchArgument("camera_info_topic", default_value="/camera/camera/color/camera_info"),
            Node(
                package="rm_rcm_web_teleop",
                executable="endoscope_camera",
                name="endoscope_camera",
                output="screen",
                parameters=[{
                    "device": LaunchConfiguration("device"),
                    "width": LaunchConfiguration("width"),
                    "height": LaunchConfiguration("height"),
                    "fps": LaunchConfiguration("fps"),
                    "image_topic": LaunchConfiguration("image_topic"),
                    "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                }],
            ),
        ]
    )
