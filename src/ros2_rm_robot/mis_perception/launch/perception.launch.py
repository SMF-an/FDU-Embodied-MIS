from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("color_topic", default_value="/camera/camera/color/image_raw"),
        DeclareLaunchArgument(
            "depth_topic", default_value="/camera/camera/aligned_depth_to_color/image_raw"
        ),
        DeclareLaunchArgument(
            "camera_info_topic", default_value="/camera/camera/color/camera_info"
        ),
        DeclareLaunchArgument("target_frame", default_value="world"),
        DeclareLaunchArgument("camera_extrinsics_file", default_value=""),
        DeclareLaunchArgument("camera_extrinsics_arm", default_value="left"),
        DeclareLaunchArgument("material_profile", default_value="painted"),
        DeclareLaunchArgument("lesion_profile", default_value="material"),
        DeclareLaunchArgument("rgb_only", default_value="false"),
        DeclareLaunchArgument("obstacle_margin_m", default_value="0.015"),
        DeclareLaunchArgument("obstacle_min_extent_m", default_value="0.04"),
        DeclareLaunchArgument("min_valid_depth_ratio", default_value="0.15"),
        # Depth refinement and temporal fusion.
        DeclareLaunchArgument("use_depth_refine", default_value="false"),
        DeclareLaunchArgument("depth_fusion_frames", default_value="1"),
        DeclareLaunchArgument("depth_fusion_min_valid_ratio", default_value="0.35"),
        DeclareLaunchArgument("depth_fusion_max_mad_m", default_value="0.015"),
        DeclareLaunchArgument("depth_smooth_sigma_mm", default_value="0.0"),
        DeclareLaunchArgument("depth_smooth_sigma_space_px", default_value="5.0"),
        # Segmentation backend.
        DeclareLaunchArgument("segmenter_backend", default_value="material"),
        DeclareLaunchArgument("yolo_weights", default_value=""),
        DeclareLaunchArgument("yolo_conf", default_value="0.25"),
        DeclareLaunchArgument("yolo_imgsz", default_value="640"),
        DeclareLaunchArgument("yolo_device", default_value="cpu"),
        # Lesion local frame and cut plan.
        DeclareLaunchArgument("lesion_frame_enable", default_value="true"),
        DeclareLaunchArgument("lesion_frame_hz", default_value="2.0"),
        DeclareLaunchArgument("lesion_ransac_threshold_m", default_value="0.0025"),
        DeclareLaunchArgument("lesion_ransac_iterations", default_value="250"),
        DeclareLaunchArgument("lesion_apex_percentile", default_value="97.0"),
        DeclareLaunchArgument("lesion_approach_height_m", default_value="0.015"),
        DeclareLaunchArgument("lesion_cut_depth_m", default_value="0.001"),
        DeclareLaunchArgument("lesion_voxel_size_m", default_value="0.0015"),
        DeclareLaunchArgument("lesion_min_points", default_value="200"),
        # STL geometry prior: both files must be set for it to apply.
        DeclareLaunchArgument("stl_file", default_value=""),
        DeclareLaunchArgument("stl_pose_file", default_value=""),
        DeclareLaunchArgument("stl_scale", default_value="0.001"),
    ]
    node = Node(
        package="mis_perception",
        executable="d405_perception",
        name="d405_perception",
        output="screen",
        parameters=[
            {
                "color_topic": LaunchConfiguration("color_topic"),
                "depth_topic": LaunchConfiguration("depth_topic"),
                "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                "target_frame": LaunchConfiguration("target_frame"),
                "camera_extrinsics_file": LaunchConfiguration("camera_extrinsics_file"),
                "camera_extrinsics_arm": LaunchConfiguration("camera_extrinsics_arm"),
                "material_profile": LaunchConfiguration("material_profile"),
                "lesion_profile": LaunchConfiguration("lesion_profile"),
                "rgb_only": LaunchConfiguration("rgb_only"),
                "obstacle_margin_m": LaunchConfiguration("obstacle_margin_m"),
                "obstacle_min_extent_m": LaunchConfiguration("obstacle_min_extent_m"),
                "min_valid_depth_ratio": LaunchConfiguration("min_valid_depth_ratio"),
                "use_depth_refine": LaunchConfiguration("use_depth_refine"),
                "depth_fusion_frames": LaunchConfiguration("depth_fusion_frames"),
                "depth_fusion_min_valid_ratio": LaunchConfiguration("depth_fusion_min_valid_ratio"),
                "depth_fusion_max_mad_m": LaunchConfiguration("depth_fusion_max_mad_m"),
                "depth_smooth_sigma_mm": LaunchConfiguration("depth_smooth_sigma_mm"),
                "depth_smooth_sigma_space_px": LaunchConfiguration(
                    "depth_smooth_sigma_space_px"
                ),
                "segmenter_backend": LaunchConfiguration("segmenter_backend"),
                "yolo_weights": LaunchConfiguration("yolo_weights"),
                "yolo_conf": LaunchConfiguration("yolo_conf"),
                "yolo_imgsz": LaunchConfiguration("yolo_imgsz"),
                "yolo_device": LaunchConfiguration("yolo_device"),
                "lesion_frame_enable": LaunchConfiguration("lesion_frame_enable"),
                "lesion_frame_hz": LaunchConfiguration("lesion_frame_hz"),
                "lesion_ransac_threshold_m": LaunchConfiguration("lesion_ransac_threshold_m"),
                "lesion_ransac_iterations": LaunchConfiguration("lesion_ransac_iterations"),
                "lesion_apex_percentile": LaunchConfiguration("lesion_apex_percentile"),
                "lesion_approach_height_m": LaunchConfiguration("lesion_approach_height_m"),
                "lesion_cut_depth_m": LaunchConfiguration("lesion_cut_depth_m"),
                "lesion_voxel_size_m": LaunchConfiguration("lesion_voxel_size_m"),
                "lesion_min_points": LaunchConfiguration("lesion_min_points"),
                "stl_file": LaunchConfiguration("stl_file"),
                "stl_pose_file": LaunchConfiguration("stl_pose_file"),
                "stl_scale": LaunchConfiguration("stl_scale"),
            }
        ],
    )
    return LaunchDescription(arguments + [node])
