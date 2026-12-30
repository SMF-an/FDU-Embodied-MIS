# MIS Perception

`d405_perception` subscribes to synchronized RGB, aligned depth, and `CameraInfo`,
then runs the material segmentation implementation included in this package. It
publishes one scene message, per-class binary masks, and a debug overlay. It does
not command the robot.

The segmentation implementation is included in this package under the MIT
license; its copyright and license notice are in `LICENSE`.

## Build and run

From the `FDU-Embodied-MIS` workspace, with ROS 2 Humble sourced:

```bash
ros2 launch realsense2_camera rs_launch.py enable_depth:=true align_depth.enable:=true
```

In another terminal:

```bash
colcon build --packages-up-to mis_perception
source install/setup.bash
ros2 launch mis_perception perception.launch.py
```

The default inputs are `/camera/camera/color/image_raw`,
`/camera/camera/aligned_depth_to_color/image_raw`, and
`/camera/camera/color/camera_info`. The depth image must be aligned to RGB. Use
launch arguments to override topics or the target frame:

```bash
ros2 launch mis_perception perception.launch.py \
  target_frame:=world \
  material_profile:=painted \
  lesion_profile:=material
```

The USB endoscope can run the same segmentation node in RGB-only mode. This
mode subscribes only to the color image, so it does not wait for a RealSense
depth stream:

```bash
ros2 launch mis_perception perception.launch.py \
  rgb_only:=true \
  color_topic:=/camera/camera/color/image_raw \
  material_profile:=painted \
  lesion_profile:=material
```

RGB-only mode publishes the usual masks, overlay, and `PerceptionScene`, with
2D mask pixels and lesion image coordinates. It marks depth, world positions,
and obstacle geometry as unavailable. The existing RGB-D mode remains the
default and is unchanged.

`material_profile` selects the whole phantom mask set. The available values are
`legacy`, `painted`, and the endoscope family `endoscope`, `endoscope-bright`,
`endoscope-dark`, `endoscope-deep`. The endoscope profiles are tuned for the
USB endoscope's darker, harsher illumination and add a lesion dome-centre
detector for each exposure variant; the `painted` profile separates liver and
bowel using connected component shape, which helps when bright exposure makes
their red hues overlap. All profiles apply morphological smoothing, enclosed-hole
filling, and an elongated-blob rejection pass before publishing.

`lesion_profile` selects the lesion detector independently: `material` uses the
lesion mask from the selected material profile; `painted`, `official`, `pink`,
`pink-real`, and `auto` run a standalone lesion detector. For example, to test
a pink practice target while retaining painted material masks:

```bash
ros2 launch mis_perception perception.launch.py \
  material_profile:=painted \
  lesion_profile:=pink-real
```

Inspect `/perception/overlay` and `/perception/masks/lesion` on the actual
phantom before enabling robot motion; profile names do not guarantee correct
segmentation under different lighting or materials.

For the RM65-6FB MoveIt configuration in this workspace, `world` is the planning
frame used by the RCM controller. The camera optical frame must have a valid TF
transform to `target_frame` at the image timestamp. When this transform is
unavailable, masks and camera-frame positions are still published, while
`transform_valid` and each object's `world_position_valid` remain false unless
a matching camera extrinsics file is configured. Run the checkerboard
calibration with `--base-frame world`, then pass its output as
`camera_extrinsics_file`; the node uses TF when available and falls back to that
file only when its source and target frame IDs match. Keep `target_frame` equal
to the planning frame expected by the selected arm. Existing calibration files
tagged `base_link` do not match `world` and must be regenerated with
`--base-frame world`.

```bash
cd /absolute/path/to/FDU-Embodied-MIS
ros2 launch mis_perception perception.launch.py \
  target_frame:=world \
  camera_extrinsics_file:="$PWD/data/calibration/robot_checkerboard.json"
```

For the right-arm transform, set `camera_extrinsics_arm:=right`. The dual-arm checkerboard calibration file stores transforms under `arms.left.matrix` and `arms.right.matrix`; the launch argument defaults to `left`.

## Outputs

- `/perception/scene` (`rm_ros_interfaces/PerceptionScene`): timestamped entity
  positions, depth validity, transform status, and frame ID.
- `/perception/masks/{liver,kidney,gallbladder,bowel,omentum,vessel,lesion}`
  (`sensor_msgs/Image`, `mono8`).
- `/perception/overlay` (`sensor_msgs/Image`, `bgr8`): visualization of masks.

An object's `position_camera` is the median of valid 3D points inside its mask;
`position_world` is populated only when the TF transform succeeds. `quality_score`
is a contour/depth quality heuristic, not a calibrated class probability. The
current segmenter is a color-rule phantom baseline, so its class masks must be
validated against the actual competition phantom and lighting. In particular,
some supplied material profiles may not reliably distinguish the kidney.

`position_centroid_camera` is the centroid of the same point set `position_camera`
takes its median from. The two agree on a flat surface and on two-layer masks
where one layer holds a clear majority, and diverge when the mask straddles depth
layers asymmetrically or wraps a curved surface. A large gap is a cheap signal
that the mask is not measuring one surface. `valid_depth_pixels` and
`valid_depth_ratio` count every depth-valid pixel in the mask and are not limited
by the internal sampling cap used for the 3D statistics.

The lesion object also carries the local frame and cut plan described below.
Every appended `PerceptionObject` field reads as zero and `lesion_frame_valid`
stays false when the node runs without depth, or when there were too few valid
points to fit a frame.

The overlay draws a white/red lesion contour, an equivalent-area circle, a
center cross, and the center pixel `(u, v)`. When valid depth is available, the
center is the projection of the median 3D lesion point and the label also shows
its camera-frame XYZ in millimeters. Without valid 3D depth, it falls back to
the 2D mask centroid and omits XYZ. The circle radius is derived from mask area;
it is a visual size cue, not a fitted anatomical boundary.

## Depth refinement and temporal fusion

Two optional stages run between segmentation and the geometry statistics. Both
default to off, so the single-frame behaviour is unchanged unless you ask for
them.

`use_depth_refine:=true` drops mask pixels that sit on a different depth layer
than the mask's own median, then removes a dominant flat layer from the bowel,
vessel, and gallbladder masks. This is what separates a structure from the tray
or table behind it when the two are connected in the color image. `kidney` is
left untouched, since its depth is unreliable under the supplied profiles.
`depth_refined_ratio` on each object reports the surviving fraction of the mask,
so a value well below 1.0 means the stage removed a lot; it stays 0 when the
stage is off.

`depth_fusion_frames:=N` (N > 1) keeps the last N depth frames and publishes the
per-pixel temporal median instead of the newest frame. A pixel is kept only if
at least `depth_fusion_min_valid_ratio` of the buffered frames saw it and its
temporal MAD stays under `depth_fusion_max_mad_m`; pixels that fail become
invalid rather than contributing a guessed value. This suppresses speckle and
single-frame dropouts, and a transient outlier on one frame no longer moves the
reported position.

> **The fused depth lags the color frame by up to N frames.** Measurements are
> taken against a depth frame that is up to N frames older than the image they
> are attributed to. Keep the phantom and the camera still while a fused
> measurement is being consumed, or leave `depth_fusion_frames` at 1. The node
> logs a warning at startup whenever the window is larger than one frame.

`depth_smooth_sigma_mm` (default 0, off) additionally runs a bilateral filter
over the fused depth; `depth_smooth_sigma_space_px` sets its spatial extent.

## Lesion local frame and cut plan

When depth is available and a lesion mask is detected, the node fits a local
coordinate frame to the lesion and derives a cut plan. It fits a RANSAC plane to
the ring of tissue *around* the lesion, so the ring's plane is the reference the
protrusion is measured against, then orients the frame's +Z outward along the
surface normal. From there it reports the apex, the cut target below it, a
pre-cut approach point, and the tool orientation, all in the camera frame.

The results appear on the lesion object: `lesion_cut_target_camera` and
`lesion_approach_camera` are the two points a motion planner needs,
`lesion_apex_camera` is the measured summit, `lesion_local_orientation_camera` is
the suggested tool orientation as a quaternion whose +Z aims into the tissue, and
`lesion_height_m`, `lesion_size_*_m`, `lesion_plane_inlier_ratio`, and
`lesion_voxel_count` describe the lesion's shape and the fit's quality. The
overlay marks the cut target with a yellow cross and reports the apex height and
footprint.

This stage is the most expensive in the pipeline, so `lesion_frame_hz` (default
2.0) rate-limits it independently of the frame rate. When the fit fails — too few
points, no valid depth, or no lesion mask — the node logs one line per distinct
reason and leaves `lesion_frame_valid` false; it never drops the frame. Tune
`lesion_ransac_threshold_m`, `lesion_apex_percentile`, `lesion_min_points`, and
`lesion_voxel_size_m` if the fit is unstable, and set
`lesion_frame_enable:=false` to switch the stage off entirely.

These fields are published but nothing in this workspace consumes them yet; the
lesion task still plans from its own dragged-teach calibration.

## YOLO detection backend

`segmenter_backend:=yolo` swaps the color-rule segmenter for the trained
detector at `models/best.pt`, which recognises `liver`, `gallbladder`,
`omentum`, `bowel`, `lesion`, and `vessel`. It does not know `kidney`, so that
class is simply never detected in this mode. Boxes are rasterised into the same
per-class masks the rule segmenter produces, so everything downstream — depth
statistics, obstacle boxes, the lesion frame — works unchanged. For the lesion,
the node fits concentric rings inside the detected box to recover the dome's
centre and radius and publishes a round disk instead of a rectangle, falling back
to the box when the fit fails.

The default weights at `models/best.pt` are included in the repository; custom
weights can be selected with `yolo_weights`. This backend also needs the
`ultralytics` package, which is **not** a ROS dependency and is not installed in
the interpreter the node runs on. Install it only if you want this backend:

```bash
/usr/bin/python3 -m pip install ultralytics
```

Without it the node still starts and `segmenter_backend:=material` works
normally; selecting `yolo` fails at startup with a message naming the missing
package. `yolo_weights` overrides the weights path, and `yolo_conf`, `yolo_imgsz`,
and `yolo_device` control inference. Larger `yolo_imgsz` values are more accurate
and slower.

## STL geometry prior

Setting both `stl_file` and `stl_pose_file` projects a CAD model of the phantom
into the image once at startup and intersects every class mask with it, so
segmentation cannot claim pixels outside the known phantom geometry. `stl_file`
is a binary or ASCII STL; `stl_pose_file` is JSON giving the STL-to-camera
transform and the intrinsics to project with:

```json
{
  "matrix": [[1,0,0,0],[0,1,0,0],[0,0,1,0.5],[0,0,0,1]],
  "units": "meters",
  "width": 640, "height": 480,
  "fx": 600.0, "fy": 600.0, "cx": 320.0, "cy": 240.0
}
```

`stl_scale` (default 0.001) converts STL units to meters, for STLs authored in
millimeters. Setting only one of the two files logs an error and ignores the
prior: an STL without a measured pose cannot be projected, and guessing one would
silently constrain masks to the wrong region. A prior that projects to an empty
mask is also ignored. With neither file set the stage is inert.

## Obstacle geometry

For every detected non-liver, non-lesion class, the node computes a world-frame
AABB from the 5th/95th percentiles of stable mask depth points, expands it by
`obstacle_margin_m` (default 15 mm), and enforces a minimum extent of
`obstacle_min_extent_m` (default 40 mm). The liver is the surface the instruments
work at, so it is intentionally not inserted as a collision box.

`PerceptionScene.obstacles_valid` is false when a detected obstacle has too few
valid depth points or lacks a world transform. Nothing acts on that flag: the
lesion task plans from its own calibration and does not consume this scene, and
the dashboard only displays it. `obstacle_geometry_revision` changes when an
obstacle appears, disappears, or its bounds move by at least 5 mm; each arm's
MoveIt node reports the revision it has applied. Masks and AABBs are single-view
estimates: inspect them with the phantom in its actual pose, camera angle, and
lighting before using real motion.

After changing the interface or MoveIt package, rebuild the dependent packages:

```bash
colcon build --packages-up-to rm_moveit2 mis_perception
source install/setup.bash
```

## Tests

The modules carry unit tests that need neither ROS nor hardware, using
`unittest` from the system interpreter:

```bash
cd src/ros2_rm_robot/mis_perception
/usr/bin/python3 test/test_lesion_frame.py
/usr/bin/python3 test/test_depth_pipeline.py
/usr/bin/python3 test/test_segmenter_profiles.py
/usr/bin/python3 test/test_yolo_and_stl.py
```

They cover the plane fit and local frame on synthetic sloped and domed depth
maps, the depth-band and dominant-plane refinement, temporal fusion, the robust
mask statistics, the YOLO box rasterisation and STL projection, and the
segmenter's profile and morphology contracts. The YOLO tests exercise the
geometry helpers only, so they run without `ultralytics`.

`test_segmenter_profiles.py` deliberately does not assert that any profile
segments correctly. The colour thresholds are tuned for one phantom under one
light, and asserting on synthetic colours would pin down the tunings rather than
their correctness. What it does check is the interface the node depends on: that
every profile is constructible, that no profile invents a class name the node
does not publish, and that a missing class comes back as a missing key rather
than an empty mask.
