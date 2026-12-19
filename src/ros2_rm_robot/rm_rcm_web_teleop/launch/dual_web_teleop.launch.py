import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    package_share = get_package_share_directory("rm_rcm_web_teleop")
    workspace_root = os.path.dirname(
        os.path.dirname(os.path.dirname(os.path.dirname(package_share)))
    )
    default_data_directory = os.path.join(workspace_root, "data")
    return LaunchDescription(
        [
            DeclareLaunchArgument("host", default_value="127.0.0.1"),
            DeclareLaunchArgument("port", default_value="8765"),
            DeclareLaunchArgument("agent_enabled", default_value="false"),
            DeclareLaunchArgument("agent_max_action_hz", default_value="2.0"),
            DeclareLaunchArgument("data_directory", default_value=default_data_directory),
            DeclareLaunchArgument(
                "camera_topic", default_value="/camera/camera/color/image_raw"
            ),
            DeclareLaunchArgument(
                "camera_overlay_topic", default_value="/perception/overlay"
            ),
            DeclareLaunchArgument("camera_overlay_enabled", default_value="true"),
            DeclareLaunchArgument(
                "start_perception", default_value=LaunchConfiguration("camera_overlay_enabled")
            ),
            DeclareLaunchArgument("perception_rgb_only", default_value="true"),
            DeclareLaunchArgument("material_profile", default_value="painted"),
            DeclareLaunchArgument("lesion_profile", default_value="material"),
            DeclareLaunchArgument("segmenter_backend", default_value="material"),
            DeclareLaunchArgument("use_depth_refine", default_value="false"),
            DeclareLaunchArgument("lesion_frame_enable", default_value="true"),
            Node(
                package="mis_perception",
                executable="d405_perception",
                name="d405_perception",
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_perception")),
                parameters=[
                    {
                        "use_sim_time": False,
                        "color_topic": LaunchConfiguration("camera_topic"),
                        "rgb_only": LaunchConfiguration("perception_rgb_only"),
                        "material_profile": LaunchConfiguration("material_profile"),
                        "lesion_profile": LaunchConfiguration("lesion_profile"),
                        "segmenter_backend": LaunchConfiguration("segmenter_backend"),
                        "use_depth_refine": LaunchConfiguration("use_depth_refine"),
                        "lesion_frame_enable": LaunchConfiguration("lesion_frame_enable"),
                    }
                ],
                remappings=[("/perception/overlay", LaunchConfiguration("camera_overlay_topic"))],
            ),
            Node(
                package="rm_rcm_web_teleop",
                executable="dual_rcm_web_teleop",
                name="dual_rcm_web_teleop",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": False,
                        "host": LaunchConfiguration("host"),
                        "port": LaunchConfiguration("port"),
                        "agent_enabled": LaunchConfiguration("agent_enabled"),
                        "agent_max_action_hz": LaunchConfiguration("agent_max_action_hz"),
                        "camera_topic": LaunchConfiguration("camera_topic"),
                        "camera_overlay_topic": LaunchConfiguration("camera_overlay_topic"),
                        "camera_overlay_enabled": LaunchConfiguration("camera_overlay_enabled"),
                        "data_directory": LaunchConfiguration("data_directory"),
                        "step_angle_deg": 2.0,
                        "step_roll_deg": 2.0,
                        "step_insertion_m": 0.005,
                        "large_step_multiplier": 2.0,
                    }
                ],
            ),
        ]
    )
