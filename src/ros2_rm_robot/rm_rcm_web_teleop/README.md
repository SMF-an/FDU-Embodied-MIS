# RM65 RCM Web Teleoperation

Browser-based controls for a running `rm65_rcm_demo`. This package does not start the robot, MoveIt, or Gazebo. The RCM demo handles planning, constraint checks, and execution.

## Single-Arm Setup

Start the RCM demo first. For simulation:

```bash
ros2 launch rm_bringup rm_65_6fb_rcm_gazebo.launch.py
ros2 launch rm_rcm_web_teleop web_teleop.launch.py
```

Open <http://127.0.0.1:8765>. Hold and move the joystick to tilt the tool in 2-degree steps. Hold **Insert** or **Retract** for 2 mm axial steps. A new step is sent after the current motion completes. **Stop** requests that MoveIt stop its current trajectory.

The server defaults to `127.0.0.1:8765` and simulation time. For hardware, start and verify the real-robot RCM stack, then run:

```bash
ros2 launch rm_rcm_web_teleop web_teleop.launch.py use_sim_time:=false
```

For access from another computer, set `host:=0.0.0.0` and browse to the robot host's LAN address. Only expose the server on a trusted network. The stop button is not an emergency stop.

Real-robot RCM must use a calibrated fixed point in the MoveIt planning frame (`world`):

```bash
ros2 launch rm_bringup rm_65_6fb_rcm_real.launch.py \
  derive_rcm_from_current:=false rcm_x:=<x_m> rcm_y:=<y_m> rcm_z:=<z_m> \
  velocity_scaling:=0.02 acceleration_scaling:=0.02 \
  max_rcm_rotation_deg:=20.0 max_rcm_insertion_m:=0.025
```

Replace the coordinates with measured calibration values. Verify feedback and small motions at low speed in a clear workspace.

## Dual-Arm Setup

The dual-arm launch starts both real-robot RCM chains. It loads calibrated points from `data/calibration/dual_rcm_points.json` when available; otherwise, each point is derived from the initial tool axis using `rcm_distance_from_tip_m`.

```bash
ros2 launch rm_bringup rm_65_dual_6fb_rcm_real.launch.py
ros2 launch rm_rcm_web_teleop dual_web_teleop.launch.py
```

Open <http://127.0.0.1:8765>. The page provides left and right controls, a camera view, axial roll, insertion/retraction, and fine/large step modes. Fine steps are 2 degrees for tilt and roll and 5 mm for insertion; large steps are twice those values. The default camera topic is `/camera/camera/color/image_raw` and can be changed with `camera_topic:=...`.

The dual-arm launch automatically starts `mis_perception` in RGB-only mode using
`camera_topic`, and the camera view prefers its `/perception/overlay`, including
segmentation masks and lesion annotations. RGB-only mode works with the USB
endoscope without waiting for depth or camera calibration messages. It does not
provide 3D positions. Use `perception_rgb_only:=false` for the default D405 depth
and camera-info topics, or `start_perception:=false` if perception is already
running separately. `material_profile` defaults to `painted` and `lesion_profile`
to `material`; both can be overridden in this launch.
Before perception starts, or after no overlay has been received for one second,
the next raw camera frame restores the original view. Recording and Agent image
observations use the same displayed frames. The page labels the current view as
an overlay or raw image and shows the actual displayed topic.
Set `camera_overlay_topic:=...` to change the overlay output and subscription,
or disable both the overlay and automatic perception startup with:

```bash
ros2 launch rm_rcm_web_teleop dual_web_teleop.launch.py camera_overlay_enabled:=false
```

Camera streaming requires `cv_bridge` and `sensor_msgs`. The two arms plan independently; there is no dual-arm collision checking. Keep their workspaces clear and separated, and avoid commands from other controllers while teleoperating.

## USB Endoscope Camera

On the current machine, `/dev/video0` is the laptop's built-in camera. The USB
endoscope is `/dev/v4l/by-id/usb-HES-251107-K_Medsurg_20200727_110-video-index0`
(currently `/dev/video2`) and can publish a ROS color stream at `800x600`,
`30 FPS`, and `MJPG`:

```bash
ros2 launch rm_rcm_web_teleop endoscope_camera.launch.py
```

The node publishes `sensor_msgs/Image` on the existing default topic
`/camera/camera/color/image_raw`, so the web teleoperator and browser camera
view can use it without changing their `camera_topic` parameter. It also
publishes `CameraInfo` on `/camera/camera/color/camera_info`; intrinsic values
remain unset until this camera is calibrated. Override the device or topics
when needed:

```bash
ros2 launch rm_rcm_web_teleop endoscope_camera.launch.py \
  device:=/dev/v4l/by-id/usb-HES-251107-K_Medsurg_20200727_110-video-index0 \
  width:=800 height:=600 fps:=30
```

On another machine, check `/dev/v4l/by-id/` and pass the endoscope's actual
device path through `device`.

This camera provides color only. It does not publish a depth image, so
`mis_perception` and task execution paths that require aligned depth, 3D
positions, obstacle geometry, or depth-based camera calibration cannot be
replaced unchanged. The image-only web view, image recording, and 2D mask
visualization can use the endoscope stream.

The optional SCS215 grippers are controlled directly over USB using `config/scs215.yaml` for port, servo ID, and open/close positions. Install the SDK with `/usr/bin/python3 -m pip install --user ftservo-python-sdk`. Check port assignments and clear the grippers before use. Gripper control is position-based and has no ROS state feedback.

The dual-arm page also provides a **Base Translation** mode. In this mode the existing joystick moves the tool tip left/right and forward/backward along the selected arm's `base_link` X/Y axes, while the existing insertion/retract buttons move it up/down along Z. Each arm has its own namespaced TF tree, so the same `base_link` name is unambiguous. The server uses TF to express these increments in the planning frame and keeps the tool axis aimed through the calibrated RCM point. Synchronized recording requires a current camera image and refuses to start
without one; trajectory-only recording is not supported.

## RCM Calibration

Build and source the workspace, then start the dual-arm drivers, MoveIt, and RCM nodes. Stop the web teleoperator and other motion controllers before calibration:

```bash
colcon build --packages-select rm_rcm_web_teleop rm_bringup
source install/setup.bash
ros2 run rm_rcm_web_teleop dual_rcm_calibrate
```

Use `s left` or `s right` to enable hand-guiding, align that tool tip with the trocar center, then enter `r left` or `r right` to record the point. Keep the tip at the target and enter `a left` or `a right` to validate and save. The tool-axis error must be under 2 mm. Enter `x left` or `x right` to cancel without changing that point, or `q` to exit.

Points are saved in meters in the `world` frame to `data/calibration/dual_rcm_points.json`. Restart the dual-arm launch to verify that it loads the saved points. Keep the workspace clear and the hardware emergency stop within reach.

## Teaching and Playback

**同步录制** in the dual-arm page records the camera video and the action trajectory together, on one time base, so that each recorded action can be matched to the frame that was on screen when it was issued. It records accepted target poses, joint states, timing, and the raw joystick input is not recorded. The button toggles between `同步录制` and `停止并保存`; the panel beside it is a read-only readout of frames, actions, elapsed time, dropped frames, and the previous take path.

A take is refused while the camera has no picture (`相机无图像，无法开始同步录制`): a take without video is not useful for training. Trajectory-only recording is therefore no longer available.

### Take contents

Each take gets its own directory under `<data_directory>/sessions/`, named `take_<UTC>Z` with millisecond resolution. An existing take is never overwritten.

```
data/sessions/take_20261015T075619024Z/
├── manifest.json      always — camera geometry, counts, statuses, timebase note
├── frames.csv         always, when at least one frame was captured
├── trajectory.json    format rm_rcm_teaching_v2, when at least one action was accepted
├── video.mp4          only after a successful encode
├── frames/            only when video.mp4 is absent (kept so the take can be recovered)
├── frames.txt         only during encoding or after a failure
└── encode.log         only after a failure
```

`frames.csv` is the crosswalk between the two streams:

```
index,time_sec,duration_sec,pts_sec,sequence
0,0.033012,0.200000,0.000000,1141
1,0.233012,0.183400,0.200000,1142
```

`time_sec` is measured from the start of the take with the same `time.monotonic()` base used for `actions[].time_sec` in `trajectory.json`, so the two are aligned by construction — there is no clock offset to correct. `duration_sec` is how long that frame stayed on screen, so a dropped frame leaves a real gap. `pts_sec` is the timestamp the encoder actually wrote into `video.mp4`, relative to its first frame; it is read back with `ffprobe` after encoding.

To place an action on a frame, take `actions[i].time_sec` and look it up in the `time_sec` column (a `bisect` is enough). To place a frame in the video, the video's PTS start at the first frame, so a frame's position in the file is `pts_sec`.

The video is variable frame rate: frames are written at the times they were actually captured rather than being resampled to a fixed rate, which is what keeps actions and frames from drifting apart within a take. Some players and decoders assume a constant frame rate and will report a nominal frame rate that does not describe the file; use `frames.csv` or `ffprobe` for timing. `ffmpeg` 4.4's concat demuxer rounds each frame's PTS onto a 1/25 s grid, so a `pts_sec` can differ from its `time_sec` by up to 1/50 s; the error is bounded and does not accumulate over a take. `manifest.json` reports the worst case as `video.pts_max_error_sec`.

- `ffmpeg` must be on the server's `PATH` (`sudo apt-get install -y ffmpeg`). Without it the take is still saved — the frames are kept in `frames/` and `video.status` is `ffmpeg_missing`. Encoding is then possible later with the recovery command below, so the recording is never lost.
- If encoding fails or times out, the frames are likewise kept and `video.status` is `ffmpeg_failed`, with the reason in `encode.log` and in `video.stderr`. If the node exits mid-take, `video.status` is `interrupted`.
- After a successful encode the file is checked: if the frame count and the number of packet timestamps disagree, the video is discarded, the frames are kept, `video.status` is `frame_count_mismatch`, and the take is left for the recovery command below rather than shipped with a frame-to-action mapping that does not hold.

### Recovering a take without a video

`rcm_encode_session` rebuilds `frames.txt` from `frames.csv`, runs the same encoder, updates `manifest.json`, and removes `frames/` once it succeeds:

```bash
ros2 run rm_rcm_web_teleop rcm_encode_session /path/to/data/sessions/take_<UTC>Z
```

It prints `encoded <path>` and exits 0 on success; otherwise it prints the status and exits 1. It reports `already_encoded` and exits 1 if `video.mp4` already exists, so it is safe to re-run. It needs `frames.csv` and `frames/` to still be there — if `frames/` is gone and there is no `video.mp4`, that take cannot be recovered and has to be recorded again.

### Playback

To restore the recorded RCM starting joint poses without solving Cartesian IK:

```bash
ros2 run rm_rcm_web_teleop rcm_return_to_start --ros-args \
  -p file:=/path/to/data/sessions/take_<UTC>Z/trajectory.json \
  -p arm:=both
```

Set `arm` to `left` or `right` to restore only one arm. The command uses the
`start_joints` saved in the teaching file, so it returns to the same joint-space
configuration recorded at the start of that take. It does not read the
Cartesian RCM point from `dual_rcm_points.json` and does not use inverse IK.

Before playback, place both arms in the same safe starting state used for recording, clear the workspace, and keep the hardware emergency stop ready. Running without a `file` parameter selects the newest `data/sessions/*/trajectory.json` automatically:

```bash
ros2 run rm_rcm_web_teleop rcm_teaching_playback --ros-args \
  -p file:=/path/to/data/sessions/take_<UTC>Z/trajectory.json
```

To replay a specific take, pass `-p file:=/path/to/data/sessions/take_<UTC>Z/trajectory.json` after `--ros-args`. Takes recorded before this change live in `data/teachings/dual_rcm_<timestamp>.json` and still play back from there; new takes are written only into their take directory. Only the trajectory is replayed — playback does not use `video.mp4` or `frames.csv`.

Playback sends one target at a time and waits for completion. `speed` changes only the delays between actions; it does not change robot motion speed. Available parameters include `speed` (default `1.0`), `busy_timeout_sec` (default `30.0`), `start_pose_timeout_sec` (default `120.0`), and `pause_limit_sec` (default `10.0`). Playback still uses the RCM planner and checks. The web stop button is a software request, not an emergency stop.

Teaching files use format `rm_rcm_teaching_v2`. They must contain `start_joints`; default absolute playback first restores both arms using the recorded joint angles, preserving the original inverse-kinematics branch. Files from the retired `v1` pose-only format are rejected and must be recorded again. All recorded actions after initialization still use the RCM planner and trajectory validation.

#### Relative RCM playback

New recordings also save each arm's `rcm_points` (`frame_id` and `position`) at the start and a `rcm_points_stable` flag. Recording requires fresh RCM state for both arms. If either RCM changes during recording, that take cannot be used for relative playback.

After calibrating the current left and right RCM points, enable relative playback explicitly:

```bash
ros2 run rm_rcm_web_teleop rcm_teaching_playback --ros-args \
  -p file:=/path/to/data/sessions/take_<UTC>Z/trajectory.json \
  -p relative_rcm:=true
```

For each arm, every motion target is translated using `new_position = recorded_position - recorded_rcm + current_rcm`. Relative mode skips ordinary starting-pose recovery, performs axial preparation, then begins at each arm's first recorded motion target with insertion depth greater than 20 mm. Only leading shallow motion targets are skipped; gripper actions, remaining orientations, global ordering and original timestamps are preserved. Later shallow targets are not filtered. A moving arm without an eligible starting target causes an error before preparation. The two arms can have different translations. Coordinates must use the same frame for each arm's recorded pose, recorded RCM and current RCM; this mode does not rotate coordinate axes or perform TF conversion. Independent translations do not preserve the distance between the arms. Default absolute playback still restores the recorded starting joint angles.

Axial preparation runs sequentially, left then right, for arms with recorded motion. It preserves current orientation and sends RCM targets in increments of at most 5 mm toward a 21 mm insertion depth, completing once measured depth reaches 20.5 mm. This establishes depth relative to the RCM; it does not add 20 mm to an already inserted instrument. Arms already deep enough do not move during preparation. Each step requires fresh pose feedback after motion finishes and measurable insertion progress. Stale feedback, no progress or the per-arm `start_pose_timeout_sec` deadline aborts playback. Ensure the additional axial insertion is permitted before starting this mode.

Relative mode waits up to `rcm_timeout_sec` (default `5.0`) for fresh RCM states, idle arms and controller subscriptions, then validates all translated poses before sending motion. It snapshots the current points for the entire replay. A changed RCM, RCM state older than `rcm_stale_timeout_sec` (default `3.0`), or unacknowledged motion aborts playback; the longer state grace period tolerates a short DDS callback delay from the idle arm while the other arm is moving. After motion has been requested, an error sends software stop requests to both arms. Older files without the recorded RCM metadata remain usable in default absolute mode but must be recorded again for relative mode.

All relative playback motion targets, including axial preparation and the first recorded target, use the existing RCM planner and validation. Begin with both arms in states compatible with their current RCM constraints. Axial preparation resolves the initialization depth requirement; it does not guarantee that the first recorded target is reachable. There is no fallback to ordinary starting-pose recovery if planning fails. Keep the workspace clear and the hardware emergency stop ready.

Playback uses `/left_arm/rcm_demo/playback_target` and its right-arm equivalent, with matched results on `playback_result`. Each `PoseStamped` timestamp identifies a request. The result is a `std_msgs/String` containing `request_id|status|detail`, where `request_id = (stamp.sec << 32) | stamp.nanosec`. Status is `accepted`, `succeeded`, `rejected`, `planning_failed`, `execution_failed`, `cancelled`, or `exception`. The player ignores other request IDs, aborts on failure, and only treats a matching `succeeded` as completion; busy/idle alone never implies success. Both updated controller processes must be restarted before using the updated player. Missing interfaces cause a timeout before sending targets, without falling back to the old web interface.
For action-level continuity, a rejected/planning-failed/execution-failed motion, a gripper command failure, or a post-replay step failure is logged and skipped. The other arm continues with its queued actions. System-level failures such as ROS shutdown, changed/stale RCM state, unavailable controller interfaces, or an explicit stop still terminate the whole run. Later recorded targets are sent from the actual state after the skipped action, so skipping can make the physical motion diverge from the recording; use this mode only when that behavior is acceptable.

The dedicated playback interface requires complete planned paths and rejects insertion targets exceeding the configured single-motion limit instead of executing a clipped target or an axial prefix. Ordinary web jogging retains its existing behavior. After all path attempts fail, controller logs diagnose an estimated waypoint near the direct-path interruption and the final waypoint. Diagnostic IK uses the last reachable joint state as its seed, checks joint bounds, and queries the namespaced `check_state_validity` service for collision contacts. These checks never execute motion or modify the scene. The waypoint index is an estimate from the Cartesian completion fraction; successful single-pose IK/validity does not establish continuous-path reachability, and unsuccessful IK does not prove absolute unreachability. An unavailable validity service is reported explicitly.

During axial preparation, each completed motion allows up to one second (bounded by the overall preparation deadline) for fresh idle pose feedback to show insertion progress. An unchanged first feedback sample does not immediately abort or resend the target. Reaching the preparation depth takes precedence over the 0.1 mm progress threshold. Logs include the depth before motion, the requested step depth, and measured depth/progress; sustained lack of progress or missing feedback still aborts.

#### Optional post-replay sequence

For an approach recording ending near the target, explicitly enable:

```bash
ros2 run rm_rcm_web_teleop rcm_teaching_playback --ros-args \
  -p file:=/path/to/approach/trajectory.json \
  -p relative_rcm:=true -p post_replay_sequence:=true
```

`post_replay_sequence` defaults to `false` and supports both absolute and relative playback. It requires connected grippers, motion targets for both arms, and ending targets consistent with the current RCM at depths greater than 20 mm. With this option, every recorded motion requires fresh post-motion pose feedback within 1 mm and 0.5 degrees of its target before advancing. Once both ending targets are confirmed, their measured poses become the return positions.

For absolute playback, set `relative_rcm:=false` or omit it, keeping `post_replay_sequence:=true`. Absolute mode retains recorded starting-joint restoration and unmodified absolute targets, without relative-mode axial preparation or leading-target filtering. It snapshots the current controller RCM points and validates ending targets before starting-joint recovery. It does not preflight gripper connection; it sends each open/close command and stops later actions only if the command or its feedback fails. Recorded RCM metadata is not required, but the absolute ending targets must agree with the current RCM points. RCM changes are monitored throughout playback and the post-replay sequence.

The left arm opens, advances 5 mm along its tool axis and closes once. It then holds position and grip while the right arm opens, advances 5 mm and closes a total of three times (15 mm cumulative advance). The left arm retracts to its saved ending pose, followed by the right arm in increments of at most 5 mm. Both grippers remain closed throughout retraction. Targets are computed from the saved ending poses to avoid accumulating nominal step offsets; all motion goes through RCM planning and pose confirmation.

Gripper commands also wait for feedback: position within five encoder units of the configured target and a stopped moving flag. `gripper_timeout_sec` defaults to 10 seconds. This confirms actuator position, not gripping force or tissue state. A motion/feedback failure or web stop request cancels subsequent actions and requests arm stops, without automatic opening or recovery retraction. With this option enabled, process cleanup closes serial ports but leaves servo torque enabled on success and failure, preserving the current grip state. The operator remains responsible for subsequent release and torque management. Ordinary playback keeps its existing cleanup behavior.
