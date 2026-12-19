string class_name
bool detected
bool position_valid
bool world_position_valid
float32 quality_score
uint32 mask_pixels
uint32 valid_depth_pixels
float32 valid_depth_ratio
float32 depth_median_m
float32 depth_mad_m
geometry_msgs/Point position_camera
geometry_msgs/Point position_world
bool obstacle_geometry_valid
geometry_msgs/Point obstacle_bounds_min_world
geometry_msgs/Point obstacle_bounds_max_world

# --- appended: lesion local frame and cut plan (only meaningful when class_name == "lesion") ---
# All of these stay zeroed and lesion_frame_valid stays false when the node runs
# without depth, or when there were too few valid points to fit a frame.
bool lesion_frame_valid
geometry_msgs/Point lesion_plane_normal_camera
geometry_msgs/Point lesion_plane_origin_camera
geometry_msgs/Point lesion_apex_camera
geometry_msgs/Point lesion_cut_target_camera
geometry_msgs/Point lesion_approach_camera
geometry_msgs/Quaternion lesion_local_orientation_camera
float32 lesion_height_m
float32 lesion_size_x_m
float32 lesion_size_y_m
float32 lesion_size_z_m
float32 lesion_plane_inlier_ratio
float32 lesion_yaw_local_xy_deg
uint32 lesion_voxel_count

# --- appended: extra geometry statistics ---
# The centroid of the same depth-valid pixels position_camera takes its median
# from. The two diverge on a curved or depth-straddling mask, so the gap is a
# cheap signal that the mask is not measuring one surface.
geometry_msgs/Point position_centroid_camera
float32 depth_refined_ratio
