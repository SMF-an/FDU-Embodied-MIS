# FDU-Embodied-MIS

ROS 2 Humble workspace for RealMan RM65-6FB arms, RealSense cameras, RCM-constrained motion, and embodied minimally invasive surgery (MIS) task experiments. The project is developed on Ubuntu 22.04. See the [Chinese version](README_CN.md).

Original project code in `rm_rcm_web_teleop` and `mis_lesion_task` is licensed under [PolyForm Noncommercial 1.0.0](LICENSE). Commercial use of those contributions requires separate permission from the relevant copyright holder. The license permits specified noncommercial uses by educational and public research institutions regardless of funding source. Third-party components and packages with their own license declarations are excluded and remain under their respective terms; in particular, `mis_perception` retains its MIT license, and RealMan/MoveIt components retain their upstream notices and package licenses. The root license does not relicense those works.

> **Reproduction scope:** This repository includes ROS 2 drivers, Gazebo/MoveIt simulation, dual-arm RCM teleoperation, RGB-D perception, and a task state machine. Simulation, perception, and the web interface can be explored without the physical robot, camera, or grippers. Real-robot experiments require the hardware, device-specific calibration, the relevant phantom/material, and an accessible hardware emergency stop. The repository does not provide downloadable trained models or a complete experimental dataset.

## 0. Prerequisites

- Ubuntu 22.04. Native Ubuntu is the most straightforward setup. WSL2 requires additional network and USB passthrough configuration; see the guides linked below.
- ROS 2 Humble, MoveIt 2, the ROS Gazebo/Harmonic packages, `colcon`, and `rosdep`.
- Real runs require at least one RealMan RM65-6FB arm; dual-arm workflows require two. The camera is an Intel RealSense D405/D4xx-compatible device. Feetech SCS215 grippers are optional.
- Use the system Python installation used by ROS 2. Do not run ROS nodes from a Conda environment. Install the gripper SDK with `/usr/bin/python3`.
- Replace `/absolute/path/to/FDU-Embodied-MIS` in commands with the absolute path to your clone. Workspace commands assume the current directory is the repository root unless stated otherwise.

Simulation can skip real-arm, network, USB, and SCS215 setup, but still requires ROS 2, MoveIt, Gazebo, and a successful workspace build.

## 1. Get the Source

```bash
git clone https://github.com/SMF-an/FDU-Embodied-MIS.git
cd FDU-Embodied-MIS
```

## 2. Configure the Environment

Install and source ROS 2 Humble before installing dependencies. The bundled RealMan installer changes apt sources, configures a pip mirror, and attempts to enable passwordless sudo for the `%sudo` group. This is unsuitable for existing or shared machines. We recommend installing ROS using the [official ROS 2 Humble instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), then reviewing which RealMan installation steps are needed. If you choose to run the bundled scripts, inspect their system changes first and confirm that the system is Ubuntu 22.04:

```bash
source /opt/ros/humble/setup.bash
sudo bash src/ros2_rm_robot/rm_install/scripts/ros2_install.sh
sudo bash src/ros2_rm_robot/rm_install/scripts/moveit2_install.sh
```

Install the RealMan C/C++ libraries from the script directory. The script uses relative paths to locate the bundled `.so` files:

```bash
cd src/ros2_rm_robot/rm_driver/lib
sudo bash ./lib_install.sh
cd /absolute/path/to/FDU-Embodied-MIS
```

Install additional ROS packages used by this project:

```bash
sudo apt update
sudo apt install \
  ros-humble-realsense2-camera \
  ros-humble-realsense2-description \
  ros-humble-cv-bridge \
  ros-humble-tf2-ros \
  python3-colcon-common-extensions \
  python3-rosdep
```

Resolve repository dependencies before the first build. If your system uses `rosdepc`, substitute it for `rosdep` below:

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

Build the ROS interfaces first, then the workspace:

```bash
colcon build --packages-select rm_ros_interfaces
source install/setup.bash
colcon build
```

To build only perception, the lesion task, or teleoperation and bringup packages:

```bash
colcon build --packages-up-to mis_perception
colcon build --packages-up-to mis_lesion_task
colcon build --packages-up-to rm_rcm_web_teleop rm_bringup
```

In every new terminal, source both ROS and the workspace (replace the example path with your clone location):

```bash
cd /absolute/path/to/FDU-Embodied-MIS
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Rebuild after source changes with `colcon build`, or build one package with `colcon build --packages-select <package>`. For WSL2 hardware setup, see [robot network setup](docs/机械臂与电脑网络通信配置说明.md), [RealSense USB setup](docs/深度相机与电脑通信配置说明.md), and [SCS215 serial setup](docs/SCS215舵机与电脑连接配置说明.md).

### Configuration and Runtime Files

Review these files before first use:

| File | Purpose | Must be changed? |
| --- | --- | --- |
| `src/ros2_rm_robot/rm_driver/config/rm_65_config.yaml` | Single-arm IP, UDP reporting address, TCP, and tool parameters | Set for the real network |
| `src/ros2_rm_robot/rm_driver/config/rm_65_left_config.yaml`, `rm_65_right_config.yaml` | Dual-arm IP addresses, joint names, and UDP parameters | Verify for both real arms |
| `src/ros2_rm_robot/rm_rcm_web_teleop/config/scs215.yaml` | Gripper serial port, ID, baud rate, and open/close positions | Required when using grippers |
| `data/calibration/dual_rcm_points.json` | Dual-arm RCM points in meters in the `world` frame | Measure or verify for real arms |
| `data/calibration/robot_checkerboard.json` | Camera-to-`world` extrinsics | Required for world-frame perception without a valid TF |

The `data/calibration/`, `data/teachings/`, and video output directories may not exist initially; programs create them when needed. You can also create the calibration and teaching directories with `mkdir -p data/calibration data/teachings`. Calibration and teaching files are device-specific and should not be copied from another setup without validation.

## 3. Start the Hardware

Run each component in its own terminal after sourcing ROS and the workspace. Before connecting real arms, check the IP, `udp_ip`, and `udp_port` values in `src/ros2_rm_robot/rm_driver/config/`, and confirm that the robot is in a safe state for enabling.

### Robot Drivers

For one real RM65-6FB arm with MoveIt and RViz:

```bash
ros2 launch rm_bringup rm_65_6fb_bringup.launch.py
```

For single-arm RCM teleoperation, supply a calibrated fixed point in the MoveIt `world` frame:

```bash
ros2 launch rm_bringup rm_65_6fb_rcm_real.launch.py \
  derive_rcm_from_current:=false rcm_x:=<x_m> rcm_y:=<y_m> rcm_z:=<z_m>
```

For both arms with drivers, MoveIt, and RCM nodes:

```bash
ros2 launch rm_bringup rm_65_dual_6fb_rcm_real.launch.py
```

When available, the dual-arm RCM launch loads `world`-frame calibration from `data/calibration/dual_rcm_points.json`. Without a valid file, it derives each point from the initial tool axis. This is a software setup value, not a measured trocar location.

For simulation, see the [Gazebo and MoveIt guide](src/ros2_rm_robot/rm_gazebo/README_CN.md). The RM65 RCM simulation entry point is:

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch rm_bringup rm_65_6fb_rcm_gazebo.launch.py
```

### RealSense Camera

Install the ROS package above, connect the camera, then start RGB and depth streams:

```bash
ros2 launch realsense2_camera rs_launch.py \
  enable_depth:=true \
  align_depth.enable:=true \
  depth_module.color_profile:=480x270x5 \
  depth_module.depth_profile:=480x270x5
```

Dual-arm teleoperation and task execution use `/camera/camera/color/image_raw` by default. Adjust camera profiles or topic arguments for your device. For WSL2 USB passthrough and tested low-bandwidth profiles, see the [camera setup guide](docs/深度相机与电脑通信配置说明.md).

Verify the camera topics from another terminal:

```bash
ros2 topic list | grep -E 'camera/camera/(color|aligned_depth_to_color)|joint_states'
ros2 topic hz /camera/camera/color/image_raw
ros2 topic echo --once /camera/camera/color/camera_info
```

If there is no image stream, do not start perception or enable robot motion. Check that the device is visible to the current system using the WSL2/USB guide.

### USB Endoscope Camera

On the current machine, `/dev/video0` is the laptop's built-in camera. The USB
endoscope is `/dev/v4l/by-id/usb-HES-251107-K_Medsurg_20200727_110-video-index0`
(currently `/dev/video2`) and runs reliably at `800x600`, `30 FPS`, and `MJPG`.
It provides color only; it does not provide a depth stream. On another machine,
check `/dev/v4l/by-id/` and pass the actual endoscope path through `device`.
Build and source the workspace first:

```bash
colcon build --packages-up-to rm_rcm_web_teleop mis_perception
source install/setup.bash
```

Start the endoscope ROS node:

```bash
ros2 launch rm_rcm_web_teleop endoscope_camera.launch.py
```

The node uses the same topics as the RealSense color stream:

```text
/camera/camera/color/image_raw
/camera/camera/color/camera_info
```

The web teleoperator and image viewers can therefore keep their default
interfaces. Start RGB-only perception with:

```bash
ros2 launch mis_perception perception.launch.py \
  rgb_only:=true \
  color_topic:=/camera/camera/color/image_raw \
  material_profile:=painted \
  lesion_profile:=material
```

RGB-only perception publishes masks, the overlay, detected classes, and lesion
pixel coordinates. It does not provide depth, camera XYZ, world coordinates,
or 3D obstacle geometry. The lesion task does not consume perception output for
planning or safety checks; it uses its own calibration and motion preflight.
The endoscope therefore cannot provide the depth-dependent outputs available
from a D405. Verify the streams with:

```bash
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /perception/overlay
ros2 topic echo --once /perception/scene
```

The endoscope's darker, harsher illumination is served by dedicated material
profiles. Set `material_profile` to one of `endoscope`, `endoscope-bright`,
`endoscope-dark`, or `endoscope-deep`; each profile has a lesion dome-centre
detector tuned for its exposure. Under a D405 with valid depth, the node can
additionally refine masks against depth layers, median-fuse several depth
frames, fit a lesion local frame with a cut plan, use the YOLO detector, and
constrain segmentation to a projected STL. YOLO requires the optional
`ultralytics` package and weights at `models/best.pt` (or a path supplied
through `yolo_weights`). The default `models/best.pt` weights are included in
the repository. These
stages default to off except the lesion frame, which is rate-limited and
skipped without depth; see
[`src/ros2_rm_robot/mis_perception/README.md`](src/ros2_rm_robot/mis_perception/README.md)
for the parameters and their trade-offs. Temporal depth fusion in particular
makes measurements lag the color frame, so keep the phantom still while a fused
value is being consumed.

### SCS215 Grippers

The dual-arm web teleoperator controls SCS215 servos directly over USB. It does not start a servo ROS node or publish servo topics. Install the SDK:

```bash
/usr/bin/python3 -m pip install --user ftservo-python-sdk
```

Set each port, servo ID, baud rate, and open/close position in `src/ros2_rm_robot/rm_rcm_web_teleop/config/scs215.yaml`. Verify port mapping and clear the gripper area before enabling torque. Control is position-based and has no force feedback or ROS state topic.

## 4. Calibrate

### Tool TCP

When tool length changes, update the driver TCP offset, `SurgicalToolTip`, and tool geometry in both `rm_65.urdf.xacro` and `rm_65_gazebo.urdf.xacro`, as well as payload values when needed. Values use meters. Rebuild `rm_driver`, `rm_description`, `rm_65_config`, and `rm_gazebo`, then verify the tip in RViz or Gazebo. TCP length is separate from the RCM distance. The current model assumes the tool extends along local `+Z`; other offsets require a full TCP calibration.

### Dual-Arm RCM Points

Start both real-arm RCM chains. Stop the web teleoperator and ensure no other controller is moving the arms. Build and run:

```bash
ros2 run rm_rcm_web_teleop dual_rcm_calibrate
```

Use `s left` or `s right` to enable hand-guiding. Align the tool tip with the trocar center and enter `r left` or `r right`; keep the tip at the point and enter `a left` or `a right` to validate and save. Tool-axis error must be below 2 mm. Use `x left` or `x right` to cancel a side, or `q` to exit.

Results are saved in meters in the MoveIt `world` frame to `data/calibration/dual_rcm_points.json`. The file must use the current `rm_dual_rcm_points_v2` format. Restart the dual-arm RCM launch to load and verify the points. See the [web teleoperation guide](src/ros2_rm_robot/rm_rcm_web_teleop/README.md) for details.

### Camera-to-World Extrinsics

For eye-to-hand calibration, start the camera and dual-arm RCM launch. Keep the camera and checkerboard fixed, then run:

```bash
ros2 run rm_rcm_web_teleop robot_checkerboard_calibrate \
  --image-topic /camera/camera/color/image_raw \
  --camera-info-topic /camera/camera/color/camera_info \
  --base-frame world \
  --tool-frame SurgicalToolTip \
  --square-size-mm 20 \
  --output data/calibration/robot_checkerboard.json
```

Select the arm with `1` (left) or `2` (right). Click an inner checkerboard corner, gently touch it with the tool tip, and press `c` while the arm is still. Collect at least 8 well-distributed points per arm, then press `s` to fit. Review residuals and RMS error before using the result. The calibration is saved to `data/calibration/robot_checkerboard.json`.

## 5. Use the Robot Functions

### RCM Teleoperation

Start the RCM robot launch first, then start the web interface in another sourced terminal.

Single-arm simulation:

```bash
ros2 launch rm_rcm_web_teleop web_teleop.launch.py
```

Single-arm hardware:

```bash
ros2 launch rm_rcm_web_teleop web_teleop.launch.py use_sim_time:=false
```

Dual-arm hardware, with the camera and SCS215 configuration ready:

```bash
ros2 launch rm_rcm_web_teleop dual_web_teleop.launch.py
```

Open `http://127.0.0.1:8765`. The interface provides tilt, insertion/retraction, axial roll in dual-arm mode, gripper controls, and teaching recording. Dual-arm mode also streams RGB video and supports video recording. Use `host:=0.0.0.0` for LAN access only on a trusted network. Web stop buttons request software stops and do not replace the controller emergency stop. See the [teleoperation guide](src/ros2_rm_robot/rm_rcm_web_teleop/README.md) for step sizes, calibration, teaching, and playback.

### Codex Agent Mode

The repository-root `AGENTS.md` is the single source of instructions for this
mode, including its observation loop, action schema, limits, and stop
conditions. In the current checkout its task definition is explicitly
unconfigured: the target, success condition, allowed sequence, and recovery
behavior are not defined, and cutting or retrieval is not authorized. **Do not
enable Agent motion or start a real task until the owner has completed and
reviewed that definition and explicitly authorizes the run.**

The dual teleoperator's Agent API is disabled by default
(`agent_enabled:=false`). Once the task definition and authorization are in
place, the operator can enable the interface at launch:

```bash
ros2 launch rm_rcm_web_teleop dual_web_teleop.launch.py \
  agent_enabled:=true agent_max_action_hz:=2.0
```

The local API provides `GET /api/agent/observe`, `POST /api/agent/action`, and
`POST /api/stop` on `127.0.0.1:8765`. Follow `AGENTS.md` for the request schema
and operating procedure; do not expose this API to an untrusted network.
Repository instructions are behavioral guidance, not an operating-system
security boundary. Use a restricted workspace or container if the Agent must
be prevented from reading other files.

At task startup, the instrument tip may not be visible because insertion is
insufficient. When the selected arm reports `rcm_initializing: true`, use only
small axial insertion/retraction actions; avoid tilt, roll, and base-frame
translation during initialization. The RCM control mode rejects tilt and roll
in this state, but do not rely on that guard for other control modes. The
current controller defines initialization as the tip being within 20 mm of the
RCM point. This differs from the RCM calibration requirement of less than 2 mm
tool-axis error.

### Dual-Arm Motion Examples

The basic dual-arm bringup is available separately:

```bash
ros2 launch rm_bringup rm_65_dual_bringup.launch.py
```

`rm_example` provides `rm_65_dual_movej` for joint targets and `rm_65_dual_pose` for Cartesian pose targets. Confirm target values, units, and collision clearance before sending motion commands. These commands issue separate arm goals and do not guarantee synchronized motion.

### Perception and the Lesion Task

Perception and the lesion task are separate programs with separate launch files; neither starts the other. Start the camera and dual-arm RCM launch first, then perception:

```bash
ros2 launch mis_perception perception.launch.py
```

Perception publishes `/perception/overlay` and `/perception/scene`. The task
executor does not use either topic for planning or safety checks; the dashboard
subscribes to them for display only.

The scripted lesion task lives in `mis_lesion_task`: hand-guided marking of the
lesion, then a fixed grasp-and-cut sequence, planned from that calibration
rather than from vision. Before launching it, stop `dual_web_teleop` so the task
executor can own the SCS215 serial ports; leave the RCM chains running. Read the
[lesion task guide](src/ros2_rm_robot/mis_lesion_task/README.md) before running
it.

```bash
ros2 run mis_lesion_task lesion_calibrate                  # mark the lesion
ros2 run mis_lesion_task lesion_autocut                    # dry run: prints the waypoint table, moves nothing
ros2 launch mis_lesion_task lesion_task.launch.py          # one command to run the task, once calibrated
```

The last command starts the task program and the dashboard together (http://127.0.0.1:8780): the task program prints the waypoint table, preflights the live arms, and then waits, and the page's **Start** button releases it. The two stay separate processes on purpose — the dashboard is an HTTP server, and a surgical sequence must not live inside one, or a browser disconnect would take the motion with it.

The dashboard shows the perception overlay, both arms' RCM state, the gripper ports, and the task progress. **Start** asks the already-running task program to begin; that program re-checks the robot and refuses with its reasons if anything is off, which is what the page displays. **Emergency Stop** latches locally and sends the RCM stop, the driver stop and the driver emergency-stop command for both arms. That stops software motion, not servo enable: keep a hand on the hardware emergency stop.

The dashboard never opens the gripper serial ports. The task program is their only owner and reports the gripper state the page shows; a second process reading the same tty could silently swallow a `WritePos` command.

### Troubleshooting

- `Package 'rm_bringup' not found`: the current terminal may not have sourced the workspace, or the build may have failed. From the repository root, run `source /opt/ros/humble/setup.bash` and `source install/setup.bash`, then inspect the first `colcon build` error.
- The driver cannot connect to an arm: try `ping <arm_ip>`, then check `arm_ip`, the host network interface, `udp_ip`/`udp_port`, and the firewall. The IP settings are in YAML files, not only in launch arguments.
- `libapi_cpp.so` or `libRM_Service.so` is missing: verify that the library installation was run from `src/ros2_rm_robot/rm_driver/lib` and that `sudo ldconfig` completed. Check with `ldconfig -p | grep -E 'libapi_cpp|libRM_Service'`.
- The camera node starts but publishes no frames: check the USB 3 connection, `lsusb`/`rs-enumerate-devices`, and whether another program is using the camera. Try a lower resolution or frame rate.
- Perception publishes masks but no world coordinates: check `target_frame:=world`, the TF from the camera optical frame, or provide checkerboard extrinsics calibrated with `--base-frame world`.
- The lesion dashboard's Start button is disabled: the task program is either not running or not ready, and the page names the reason. The usual ones are a missing `data/calibration/lesion_target.json`, RCM points that have drifted from the ones recorded at calibration, and waypoints that fall outside the arm's reach. The same list is printed by `lesion_autocut` at startup.
- The web page opens but the grippers do not move: check `/dev/serial/by-id/`, the port/ID/baud rate/power in `scs215.yaml`, and that the SDK is installed for `/usr/bin/python3`. The grippers have no force feedback.

### Recommended Reproduction Order

1. Start the RM65 Gazebo RCM simulation and confirm that RViz, MoveIt, and web teleoperation work.
2. Start RealSense (or an equivalent recorded/replayed image source), run `mis_perception`, and inspect `/perception/overlay`, the masks, and `/perception/scene`.
3. Create or verify `data/calibration/lesion_target.json` with `lesion_calibrate`, as described in the [lesion task guide](src/ros2_rm_robot/mis_lesion_task/README.md). Then run `lesion_autocut` without `--run` to print and check the waypoint table, and start `lesion_task.launch.py` to confirm the page reports the preflight result. Keep `dual_web_teleop` stopped so the task executor can own the gripper ports; do not press **Start** unless motion is intended and all hardware checks are complete.
4. Connect the real arms last. At low speed, check single-arm RCM, dual-arm RCM, camera extrinsics, and grippers. Keep the hardware emergency stop accessible before any real motion.

### Simulation and TCP Reference

For supported robot models and general Gazebo/MoveIt operation, see the [Gazebo documentation](src/ros2_rm_robot/rm_gazebo/README_CN.md). RM65 TCP model files and update steps are described in the calibration section above.
