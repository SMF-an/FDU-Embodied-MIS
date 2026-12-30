# FDU-Embodied-MIS

面向 RealMan RM65-6FB 机械臂、RealSense 相机、RCM 约束运动和具身微创手术（MIS）任务实验的 ROS 2 Humble 工作空间。项目基于 Ubuntu 22.04 开发。英文版请见 [README.md](README.md).

`rm_rcm_web_teleop` 和 `mis_lesion_task` 中的项目原创代码采用 [PolyForm Noncommercial 1.0.0](LICENSE) 许可。商业使用这些原创贡献前，须向相应版权持有人另行取得许可。该许可证允许其列明的教育机构和公共研究机构等非商业用途，且不因资金来源而改变。带有独立许可声明的第三方组件和软件包不在根目录许可证范围内，继续遵循各自条款；例如 `mis_perception` 保留 MIT 许可，RealMan/MoveIt 组件保留上游声明和软件包许可。根目录许可证不会重新授权这些作品。

> **复现范围：** 本仓库包含 ROS 2 驱动、Gazebo/MoveIt 仿真、双臂 RCM 遥操作、RGB-D 感知和任务状态机。没有实体机械臂、相机或夹爪时，可以先体验仿真、感知和网页界面。实机实验需要相应硬件、设备专属标定、对应的 phantom/材料，并确保硬件急停触手可及。仓库未提供可直接下载的训练模型或完整实验数据集。

## 0. 环境要求

- Ubuntu 22.04。原生 Ubuntu 环境最容易复现；WSL2 需要额外配置网络和 USB 透传，见下方链接的说明文档。
- ROS 2 Humble、MoveIt 2、ROS Gazebo/Harmonic 相关软件包、`colcon` 和 `rosdep`。
- 实机实验至少需要一台 RealMan RM65-6FB；双臂流程需要两台。相机为 Intel RealSense D405/D4xx 兼容设备。Feetech SCS215 夹爪为可选设备。
- ROS 2 节点应使用系统 Python。不要在 Conda 环境中运行 ROS 节点。安装夹爪 SDK 时使用 `/usr/bin/python3`。
- 命令中的 `/absolute/path/to/FDU-Embodied-MIS` 要替换为克隆仓库后的绝对路径。除非特别说明，工作空间命令均从仓库根目录执行。

仿真可以跳过实体机械臂、网络、USB 和 SCS215 配置，但仍需正确安装 ROS 2、MoveIt、Gazebo 并成功编译工作空间。

## 1. 获取源码

```bash
git clone https://github.com/SMF-an/FDU-Embodied-MIS.git
cd FDU-Embodied-MIS
```

## 2. 配置环境

先安装并加载 ROS 2 Humble，再安装项目依赖。仓库内的 RealMan 安装脚本会修改 apt 软件源、配置 pip 镜像，并尝试为 `%sudo` 组设置免密 sudo，不适合直接用于已有或共享机器。建议按照 [ROS 2 Humble 官方安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 安装 ROS，再确认实际需要哪些 RealMan 安装步骤。如果决定运行仓库脚本，请先检查其系统修改，并确认系统为 Ubuntu 22.04：

```bash
source /opt/ros/humble/setup.bash
sudo bash src/ros2_rm_robot/rm_install/scripts/ros2_install.sh
sudo bash src/ros2_rm_robot/rm_install/scripts/moveit2_install.sh
```

安装 RealMan C/C++ 库时，必须从脚本所在目录执行。脚本通过相对路径查找附带的 `.so` 文件：

```bash
cd src/ros2_rm_robot/rm_driver/lib
sudo bash ./lib_install.sh
cd /absolute/path/to/FDU-Embodied-MIS
```

安装项目使用的其他 ROS 软件包：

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

首次编译前安装仓库依赖。如果系统使用 `rosdepc`，将下面命令中的 `rosdep` 替换为 `rosdepc`：

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

先编译 ROS 接口，再编译整个工作空间：

```bash
colcon build --packages-select rm_ros_interfaces
source install/setup.bash
colcon build
```

如果只想编译感知、病灶任务或遥操作与 bringup 相关包：

```bash
colcon build --packages-up-to mis_perception
colcon build --packages-up-to mis_lesion_task
colcon build --packages-select rm_rcm_web_teleop rm_bringup
```

每个新终端都要加载 ROS 和工作空间环境（将示例路径替换为仓库实际位置）：

```bash
cd /absolute/path/to/FDU-Embodied-MIS
source /opt/ros/humble/setup.bash
source install/setup.bash
```

修改源码后使用 `colcon build` 重新编译，也可以使用 `colcon build --packages-select <package>` 单独编译指定包。WSL2 硬件配置请参考[机械臂网络配置](docs/机械臂与电脑网络通信配置说明.md)、[RealSense USB 配置](docs/深度相机与电脑通信配置说明.md)和 [SCS215 串口配置](docs/SCS215舵机与电脑连接配置说明.md)。

### 配置文件与运行时文件

首次使用前请检查以下文件：

| 文件 | 用途 | 是否需要修改 |
| --- | --- | --- |
| `src/ros2_rm_robot/rm_driver/config/rm_65_config.yaml` | 单臂 IP、UDP 回报地址、TCP 和工具参数 | 实机使用时按当前网络配置 |
| `src/ros2_rm_robot/rm_driver/config/rm_65_left_config.yaml`、`rm_65_right_config.yaml` | 双臂 IP、关节名和 UDP 参数 | 使用双臂实机前核对 |
| `src/ros2_rm_robot/rm_rcm_web_teleop/config/scs215.yaml` | 夹爪串口、ID、波特率、开合位置 | 使用夹爪时需要配置 |
| `data/calibration/dual_rcm_points.json` | `world` 坐标系下的双臂 RCM 点，单位为米 | 实机需要重新测量或验证 |
| `data/calibration/robot_checkerboard.json` | 相机到 `world` 坐标系的外参 | 没有有效 TF 且感知需要世界坐标时需要 |

`data/calibration/`、`data/teachings/` 和视频输出目录初始时可能不存在，程序需要时会创建。也可以用 `mkdir -p data/calibration data/teachings` 创建标定和教学目录。标定文件和教学文件都与具体设备有关；未经验证不要直接使用其他设备的文件。

## 3. 启动硬件

每个组件在独立终端中运行，并确保已经加载 ROS 和工作空间环境。连接实机前，检查 `src/ros2_rm_robot/rm_driver/config/` 中的 IP、`udp_ip`、`udp_port`，并确认机械臂处于可安全使能的状态。

### 机械臂驱动

单台 RM65-6FB 实机，启动 MoveIt 和 RViz：

```bash
ros2 launch rm_bringup rm_65_6fb_bringup.launch.py
```

单臂 RCM 遥操作需要在 MoveIt 的 `world` 坐标系中提供经过标定的固定点：

```bash
ros2 launch rm_bringup rm_65_6fb_rcm_real.launch.py \
  derive_rcm_from_current:=false rcm_x:=<x_m> rcm_y:=<y_m> rcm_z:=<z_m>
```

启动双臂驱动、MoveIt 和 RCM 节点：

```bash
ros2 launch rm_bringup rm_65_dual_6fb_rcm_real.launch.py
```

双臂 RCM 启动文件会在可用时从 `data/calibration/dual_rcm_points.json` 加载 `world` 坐标系下的标定点。没有有效文件时，它会根据初始工具轴推算 RCM 点；此值仅用于软件启动，并非实测的 trocar 位置。

仿真请参阅 [Gazebo 和 MoveIt 文档](src/ros2_rm_robot/rm_gazebo/README_CN.md)。RM65 RCM 仿真的入口命令为：

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch rm_bringup rm_65_6fb_rcm_gazebo.launch.py
```

### RealSense 相机

安装前文所述 ROS 软件包并连接相机，然后启动 RGB 和深度图像流：

```bash
ros2 launch realsense2_camera rs_launch.py \
  enable_depth:=true \
  align_depth.enable:=true \
  depth_module.color_profile:=480x270x5 \
  depth_module.depth_profile:=480x270x5
```

双臂遥操作和任务执行默认使用 `/camera/camera/color/image_raw`。根据设备调整相机 profile 或 topic 参数。WSL2 USB 透传和已测试的低带宽 profile 见[相机配置说明](docs/深度相机与电脑通信配置说明.md)。

在另一个终端检查相机话题：

```bash
ros2 topic list | grep -E 'camera/camera/(color|aligned_depth_to_color)|joint_states'
ros2 topic hz /camera/camera/color/image_raw
ros2 topic echo --once /camera/camera/color/camera_info
```

如果没有图像流，不要启动感知或启用机械臂运动。先按 WSL2/USB 说明检查当前系统能否识别设备。

### USB 内窥镜相机

当前机器的笔记本内置摄像头是 `/dev/video0`，USB 内窥镜使用稳定设备路径 `/dev/v4l/by-id/usb-HES-251107-K_Medsurg_20200727_110-video-index0`（当前对应 `/dev/video2`），可稳定运行在 `800x600`、`30 FPS`、`MJPG`。它只提供彩色图像，不提供深度图像。其他机器请先检查 `/dev/v4l/by-id/` 并将实际内窥镜设备路径传给 `device` 参数。先编译并加载工作空间：

```bash
colcon build --packages-select rm_rcm_web_teleop mis_perception
source install/setup.bash
```

启动内窥镜 ROS 节点：

```bash
ros2 launch rm_rcm_web_teleop endoscope_camera.launch.py
```

节点使用与 RealSense 彩色流相同的话题：

```text
/camera/camera/color/image_raw
/camera/camera/color/camera_info
```

因此网页遥操作和图像显示可以继续使用默认接口。启动纯 RGB 感知：

```bash
ros2 launch mis_perception perception.launch.py \
  rgb_only:=true \
  color_topic:=/camera/camera/color/image_raw \
  material_profile:=painted \
  lesion_profile:=material
```

纯 RGB 感知可以发布 mask、overlay、类别和病灶像素坐标，但不会提供深度、相机 XYZ、世界坐标或障碍物三维几何。因此依赖深度的三维定位、障碍物几何和任务执行安全检查不能直接使用内窥镜替代 D405。启动节点后可检查：

```bash
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /perception/overlay
ros2 topic echo --once /perception/scene
```

针对内窥镜较暗、较硬的光照，另外提供了 `material_profile:=endoscope`、`endoscope-bright`、`endoscope-dark`、`endoscope-deep` 四个材质 profile，各自带有独立的病灶穹顶圆心检测。在 D405 且有有效深度时，节点还可以按深度层精修 mask、对多帧深度做中值融合、拟合病灶局部坐标系并给出切割规划、改用仓库提供的 `models/best.pt` YOLO 权重，以及用投影的 STL 约束分割范围。YOLO 还需单独安装 `ultralytics`。除病灶局部坐标系外这些默认关闭；病灶局部坐标系无深度时会自动跳过，且有独立限频。参数与取舍见 [`src/ros2_rm_robot/mis_perception/README.md`](src/ros2_rm_robot/mis_perception/README.md)。特别注意多帧深度融合会让测量结果滞后于彩色帧，在消费融合值时请保持模体静止。

### SCS215 夹爪

双臂网页遥操作程序通过 USB 直接控制 SCS215 舵机，不会启动舵机 ROS 节点，也不会发布舵机 topic。安装 SDK：

```bash
/usr/bin/python3 -m pip install --user ftservo-python-sdk
```

在 `src/ros2_rm_robot/rm_rcm_web_teleop/config/scs215.yaml` 中设置各舵机的端口、ID、波特率和开合位置。启用扭矩前确认端口对应关系并清空夹爪周围区域。夹爪使用位置控制，没有力反馈或 ROS 状态话题。

## 4. 标定

### 工具 TCP

工具长度变化时，需要更新驱动 TCP 偏移、`SurgicalToolTip`，以及 `rm_65.urdf.xacro` 和 `rm_65_gazebo.urdf.xacro` 中的工具几何；必要时还要更新负载参数。单位为米。重新编译 `rm_driver`、`rm_description`、`rm_65_config` 和 `rm_gazebo`，然后在 RViz 或 Gazebo 中验证工具尖端。TCP 长度与 RCM 距离是不同的参数。当前模型假设工具沿工具坐标系局部 `+Z` 方向延伸；其他偏移需要完整 TCP 标定。

### 双臂 RCM 点

启动两侧实机 RCM 链。标定前停止网页遥操作，并确认没有其他控制器正在移动机械臂。编译后运行：

```bash
ros2 run rm_rcm_web_teleop dual_rcm_calibrate
```

输入 `s left` 或 `s right` 启用手动拖动。将工具尖端对准 trocar 中心，输入 `r left` 或 `r right` 记录；保持尖端在该位置，再输入 `a left` 或 `a right` 验证并保存。工具轴误差必须小于 2 mm。输入 `x left` 或 `x right` 取消对应侧，输入 `q` 退出。

标定结果以米为单位，保存在 MoveIt 的 `world` 坐标系中，路径为 `data/calibration/dual_rcm_points.json`。文件必须采用当前的 `rm_dual_rcm_points_v2` 格式。重新启动双臂 RCM 后确认文件已加载且点位正确。详情见[网页遥操作指南](src/ros2_rm_robot/rm_rcm_web_teleop/README.md)。

### 相机到世界坐标系的外参

进行 eye-to-hand 标定时，启动相机和双臂 RCM。保持相机和棋盘格固定，然后运行：

```bash
ros2 run rm_rcm_web_teleop robot_checkerboard_calibrate \
  --image-topic /camera/camera/color/image_raw \
  --camera-info-topic /camera/camera/color/camera_info \
  --base-frame world \
  --tool-frame SurgicalToolTip \
  --square-size-mm 20 \
  --output data/calibration/robot_checkerboard.json
```

按 `1` 选择左臂，按 `2` 选择右臂。点击一个棋盘格内角点，用工具尖端轻触该点，机械臂静止时按 `c` 采样。每侧至少采集 8 个分布均匀的点，然后按 `s` 拟合。使用标定结果前检查输出的残差和 RMS 误差。结果保存到 `data/calibration/robot_checkerboard.json`。

## 5. 使用机器人功能

### RCM 遥操作

先启动 RCM 机械臂节点，再在另一个已加载环境的终端启动网页界面。

单臂仿真：

```bash
ros2 launch rm_rcm_web_teleop web_teleop.launch.py
```

单臂实机：

```bash
ros2 launch rm_rcm_web_teleop web_teleop.launch.py use_sim_time:=false
```

双臂实机（相机和 SCS215 配置已就绪）：

```bash
ros2 launch rm_rcm_web_teleop dual_web_teleop.launch.py
```

此命令默认同时启动感知节点，处理 `camera_topic` 指定的相机图像，并在网页显示识别叠加结果，无需另开感知终端。默认使用纯 RGB 模式，兼容 USB 内窥镜，不等待深度或相机内参；此模式不输出三维定位。页面会标明“感知叠加”或“原始画面”，感知断流超过 1 秒后收到原始帧时自动回退。相机驱动仍需提前启动。

若已单独运行感知，追加 `start_perception:=false`，避免重复启动；若使用 D405 默认深度和内参话题并需要三维感知，追加 `perception_rgb_only:=false`。识别配置可通过 `material_profile:=painted lesion_profile:=material` 调整。追加 `camera_overlay_enabled:=false` 可关闭叠加和默认的感知启动。

打开 `http://127.0.0.1:8765`。界面支持倾转、插入/回撤、双臂模式下的轴向旋转、夹爪控制和示教录制。双臂模式还支持 RGB 视频流和录制。只有在可信网络中才使用 `host:=0.0.0.0` 开放局域网访问。网页停止按钮发出的是软件停止请求，不能替代控制器急停。步长、标定、示教和回放细节见[遥操作指南](src/ros2_rm_robot/rm_rcm_web_teleop/README.md)。

新录制会保存左右臂各自的 RCM 点。调整 RCM 后，可按当前 RCM 回放相对轨迹：

```bash
ros2 run rm_rcm_web_teleop rcm_teaching_playback --ros-args \
  -p file:=/path/to/trajectory.json -p relative_rcm:=true
```

每只臂分别按“录制位置 − 录制 RCM + 当前 RCM”平移轨迹目标，保留姿态、夹爪动作和时间顺序。相对模式跳过普通起始位姿恢复，先完成轴向准备，再从每只臂首个插入深度超过 20 mm 的记录目标开始回放。默认仍为原有绝对回放，包括恢复录制起始关节角。旧文件缺少 RCM 元数据时需重新录制才能使用相对模式；录制期间和单次回放期间 RCM 必须固定，且位姿与 RCM 坐标系一致。双臂独立平移不会保持双臂之间的相对距离。

轴向准备按左臂、右臂顺序执行，仅处理轨迹中有运动目标的臂：保持当前器械姿态，每步最多插入 5 mm，通过现有 RCM 规划接口朝距 RCM 21 mm 的深度准备（留出边界余量，实际深度达到 20.5 mm 即可结束）。这不是在当前深度上额外插入 20 mm；已经满足准备深度的臂不再插入。每步等待运动结束后的新位姿，若状态过期、插入无进展或准备超时则中止；总准备超时沿用 `start_pose_timeout_sec`。准备动作会实际增加插入深度，启动前需确认该方向和深度允许运动。

每臂仅跳过开头深度不超过 20 mm 的运动目标，保留夹爪动作及剩余动作的原始时间戳和全局顺序。没有合格运动起点时，在发送准备运动前报错。开始回放后出现的浅插入目标不会被自动跳过，仍由控制器约束检查决定是否执行。

相对回放的所有运动目标（包括轴向准备和第一个记录目标）均通过现有 RCM 规划与检查，不再调用普通 MoveIt 起始位姿恢复。开始前应让双臂处于满足当前 RCM 约束的状态；轴向准备仅解决初始化深度，不保证首个记录目标可达。若目标无法规划，不会回退到普通起始位姿恢复。回放期间发现 RCM 变化或状态过期会中止并请求软件停止。

回放运动通过独立的 `rcm_demo/playback_target` / `playback_result` 接口按请求编号确认结果；规划失败、执行失败或请求被拒绝时立即终止后续流程，不再只凭 busy/idle 判断成功。RCM 状态默认允许最多 3 秒的短暂 DDS 回调延迟，真正超过 `rcm_stale_timeout_sec` 才判定过期。该接口要求完整路径，不执行部分轴向路径，也不会裁剪超限的插入目标。单个轨迹目标、夹爪指令或续接动作失败时只记录错误并跳过该动作，另一只臂继续执行自己的后续动作；系统级故障仍会终止整体流程。更新后需要重新构建 `rm_moveit2` 和 `rm_rcm_web_teleop`，并手动重启左右臂的 `rm65_rcm_demo` 控制器；只重新启动回放程序不足以启用新接口。

路径全部规划失败时，控制器会对直达路径中断附近的估计路点及最终目标输出 IK、关节限位、状态有效性和碰撞对象诊断。这些诊断只计算、不执行运动。估计路点不等于精确失败点；单点 IK 成功也不表示整段路径可达。未能连接状态有效性服务时会明确报告，不会把未检查当作无碰撞。

可选的回放后夹取与回撤序列（默认关闭，绝对与相对模式均支持）：

```bash
ros2 run rm_rcm_web_teleop rcm_teaching_playback --ros-args \
  -p file:=/path/to/approach/trajectory.json \
  -p relative_rcm:=true -p post_replay_sequence:=true
```

绝对回放时改用 `-p relative_rcm:=false`（或省略该参数），仍设置 `-p post_replay_sequence:=true`。绝对模式保留起始关节恢复和原始绝对目标，不执行相对模式的轴向准备或起点筛选。续接动作使用当前控制器 RCM 和回放结束时的实测位置；不要求轨迹包含录制 RCM 元数据，但当前 RCM 必须与绝对轨迹结束目标一致。程序不会在启动前预检查舵机是否连接，只会按序发送打开、闭合指令；如果发送时发现舵机未连接或通信失败，当前动作会失败并停止后续动作。回放及续接期间监测 RCM 是否变化。

此模式适用于录制的“双臂接近目标”轨迹，文件必须包含双臂运动，且结束目标满足 RCM、插入深度超过 20 mm。回放中的每个运动目标都需通过新位姿反馈确认到达（位置 1 mm、姿态 0.5 度容差），完成后保存两臂的实测结束位姿，继续依次执行：

1. 左臂打开夹爪，沿器械轴向前进 5 mm，闭合；随后保持位姿和夹爪状态。
2. 右臂执行“打开、轴向前进 5 mm、闭合”，总共 3 次，累计前进 15 mm。
3. 左臂回撤到保存的结束位姿；右臂按最多 5 mm 一步回撤到保存的结束位姿。回撤期间两臂夹爪始终保持闭合。

所有机械臂运动仍使用 RCM 规划。启用此模式后，夹爪动作需要舵机位置到达配置目标的 ±5 编码单位且运动标志停止；`gripper_timeout_sec` 默认 10 秒。位置确认不代表夹持力或组织状态检测。运动、夹爪反馈失败或收到网页停止请求时，停止后续动作并请求机械臂停止，不自动继续回撤或打开夹爪。成功或异常退出时仅关闭串口连接，不关闭舵机力矩，以保留当时夹爪状态；操作人员需负责后续释放和力矩管理。默认普通回放仍保留原有退出清理方式。

### Codex Agent 模式

仓库根目录的 `AGENTS.md` 是 Codex 执行任务时使用的说明文件，定义观察循环、动作格式、任务限制和停止条件。Agent 模式使用在线图像伺服：Codex 读取最新 RGB 图像和机械臂状态，发送一个小幅归一化 RCM 动作，等待完成后再次观察。它不使用传统 `mis_perception` 任务流程，控制环也不需要相机到世界坐标系的外参；但仍需要已标定的 RCM 点。

先启动相机、两侧 RCM 节点和双臂遥操作程序。检查系统时保持 Agent 控制禁用：

```bash
ros2 launch rm_rcm_web_teleop dual_web_teleop.launch.py \
  agent_enabled:=false
```

检查工作空间、RCM 点、相机画面、夹爪映射和实体急停后，再显式启用 Agent 接口：

```bash
ros2 launch rm_rcm_web_teleop dual_web_teleop.launch.py \
  agent_enabled:=true agent_max_action_hz:=2.0
```

在同一 Codex 会话中输入：`开始任务，并严格遵循仓库根目录 AGENTS.md。`

Agent 使用以下本机 allowlist 接口：

```text
GET  http://127.0.0.1:8765/api/agent/observe
POST http://127.0.0.1:8765/api/agent/action
POST http://127.0.0.1:8765/api/stop
```

每个动作只包含一侧机械臂和一个小幅增量。运动和夹爪命令需要分别发送：

```json
{
  "arm": "left",
  "tilt_x": 0.0,
  "tilt_y": -0.25,
  "insertion": 0.0,
  "roll": 0.0,
  "gripper": "hold",
  "confidence": 0.86
}
```

运动值是 `[-1, 1]` 范围内的归一化增量，由本地控制器进行频率限制和检查。如果图像、目标、工具尖端、RCM 状态或动作结果不明确，应停止任务。软件停止不能代替实体急停。仓库说明仅提供行为约束，不是操作系统安全边界；如果需要限制 Agent 读取其他文件，应使用受限工作空间或容器。

任务开始时可能因插入不足而看不到器械尖端。如果所选机械臂状态报告 `rcm_initializing: true`，先用小幅轴向插入/回撤动作；初始化期间倾转和旋转会被拒绝。当前控制器把“尖端距 RCM 点 20 mm 以内”定义为初始化状态。这与 RCM 标定时工具轴误差小于 2 mm 的要求不同。

### 双臂运动示例

也可以单独启动双臂驱动：

```bash
ros2 launch rm_bringup rm_65_dual_bringup.launch.py
```

`rm_example` 提供 `rm_65_dual_movej` 关节目标示例和 `rm_65_dual_pose` 笛卡尔位姿示例。发送运动命令前确认目标值、单位和碰撞间隙。这些命令分别向两侧发送目标，不保证同步运动。

### 感知和病灶任务

感知和病灶任务是两个独立程序，各自有 launch 文件。双臂网页遥控器默认已启动纯 RGB 感知，不要重复启动。若需要单独启动下面的 RGB-D 感知，应为遥控器设置 `start_perception:=false`；先启动相机和双臂 RCM，再启动感知：

```bash
ros2 launch mis_perception perception.launch.py
```

感知发布 `/perception/overlay` 和 `/perception/scene`。病灶任务**不消费**这两路数据，监控页面把它们显示出来，是当作术野的实时画面。

病灶任务在 `mis_lesion_task` 里：先手扶标定病灶位置，再按标定结果执行固定的夹取剪除序列——位置来自标定，不来自视觉。运行前请读[病灶任务说明](src/ros2_rm_robot/mis_lesion_task/README.md)。

```bash
ros2 run mis_lesion_task lesion_calibrate                  # 标定病灶
ros2 run mis_lesion_task lesion_autocut                    # dry run：打印航点表，不动机器人
ros2 launch mis_lesion_task lesion_task.launch.py          # 标定之后，执行任务就这一条
```

最后一个命令同时起任务程序和监控页面（http://127.0.0.1:8780）：任务程序打印航点表、预检一遍活动臂，然后停在「等开始」，由页面上的 **开始任务** 按钮触发。两个进程分开是故意的——页面是 HTTP 服务，手术序列不能住在里面，否则浏览器断连或页面崩溃会把运动一起带走。

监控页面显示感知叠加画面、两臂 RCM 状态、夹爪端口和任务进度。**开始任务** 只是请求已经在跑的任务程序开始执行：该程序会重新检查一遍机器人，不满足条件就带着原因拒绝，页面显示的就是它给出的原因。**急停** 会本地锁存，并向两臂下发 RCM 停止、驱动停止和硬件急停命令。它停的是软件运动，不是伺服使能：实跑时必须有人守在实体急停按钮旁。

监控页面**从不打开夹爪串口**。串口只有任务程序一个主人，页面显示的舵机状态是任务程序上报的——第二个进程去读同一个 tty，可能把一条 `WritePos` 悄悄吞掉。

### 故障排查

- `Package 'rm_bringup' not found`：当前终端可能没有加载工作空间，或编译失败。在仓库根目录运行 `source /opt/ros/humble/setup.bash` 和 `source install/setup.bash`，然后检查 `colcon build` 的第一个错误。
- 驱动无法连接机械臂：先执行 `ping <arm_ip>`，然后检查 `arm_ip`、主机网卡、`udp_ip`/`udp_port` 和防火墙。IP 配置在 YAML 文件中，不仅由 launch 参数控制。
- 找不到 `libapi_cpp.so` 或 `libRM_Service.so`：确认从 `src/ros2_rm_robot/rm_driver/lib` 目录执行了库安装，并且 `sudo ldconfig` 已完成。可用 `ldconfig -p | grep -E 'libapi_cpp|libRM_Service'` 检查。
- 相机节点已启动但没有图像：检查 USB 3 连接、`lsusb`/`rs-enumerate-devices` 结果，以及是否有其他程序正在占用相机。尝试降低分辨率或帧率。
- 感知发布了 mask 但没有世界坐标：检查 `target_frame:=world`、相机光学坐标系的 TF，或提供通过 `--base-frame world` 标定的棋盘格外参。
- 病灶监控页面的「开始任务」按钮不可用：任务是没在跑、还是没准备好，页面上会写明原因。常见的是 `data/calibration/lesion_target.json` 不存在、实测 RCM 点与标定时记录的相差过大、或者航点超出了机械臂可达范围。同一份原因 `lesion_autocut` 启动时也会打印一遍。
- `lesion_task.launch.py` 起来之后页面显示「任务程序未运行」：任务程序在启动阶段就退出了，原因打在它的终端输出里。最常见的是还没跑 `lesion_calibrate`，读不到标定文件。
- 网页可以打开但夹爪不动：检查 `/dev/serial/by-id/`、`scs215.yaml` 中的端口/ID/波特率/电源，并确认 SDK 安装在 `/usr/bin/python3` 对应的 Python 环境中。夹爪没有力反馈。

### 推荐复现顺序

1. 启动 RM65 Gazebo RCM 仿真，确认 RViz、MoveIt 和网页遥操作可用。
2. 启动 RealSense（或等效的录制/回放图像源），运行 `mis_perception`，检查 `/perception/overlay`、mask 和 `/perception/scene`。
3. 先跑不带 `--run` 的 `lesion_autocut` 打印航点表并人工核对，再用 `lesion_task.launch.py` 启动任务程序和页面，确认页面给出的预检结果与命令行一致。
4. 最后连接实体机械臂。低速检查单臂 RCM、双臂 RCM、相机外参和夹爪。进行任何实机运动前，确保实体急停触手可及。

### 仿真和 TCP 参考

支持的机械臂型号和 Gazebo/MoveIt 通用操作见 [Gazebo 文档](src/ros2_rm_robot/rm_gazebo/README_CN.md)。RM65 TCP 模型文件及其更新步骤见上方标定章节。
