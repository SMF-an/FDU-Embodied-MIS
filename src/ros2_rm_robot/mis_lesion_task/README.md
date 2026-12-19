# mis_lesion_task —— 病灶标定 + 自动剪除

双臂 RCM 系统上的两个程序：先用左臂标出病灶位置，再让两条臂按固定脚本
把它夹住、剪下、取出来。

- `lesion_calibrate` —— 手扶左臂把尖端对到病灶上，记录位姿，算出病灶点。
- `lesion_autocut` —— 读标定结果，左臂夹住病灶、右臂剪刀逐刀剪除、左臂带病灶退出。

> **软件停止不是急停。** `stop` 话题和本程序的所有错误处理都只是让
> `move_group` 停手，没有任何一层会切断伺服使能。实跑时必须有人站在急停按钮旁边。

---

## 一、这套东西在讲什么几何

标定时左臂的器具轴线定义了整个任务用的**病灶局部坐标系**，所有偏移都在这个坐标系
里说，与机械臂当时的姿态无关：

| 方向 | 定义 | 谁在用 |
|---|---|---|
| `axis` | "更深"，由左臂 RCM 点指向尖端 | 分层加深、后退、拔出 |
| `u` | "下方"，`down_reference` 投影到 ⟂axis 平面后归一化 | 第一刀往下偏多少 |
| `v` | "旁边"，`axis × u` | 同一层里并列几刀 |

**真实病灶点 = 标定记录到的尖端 + 5 mm × axis。** 也就是说，"往里 5 mm" 在几何上
就是"半径 +5 mm"，`geometry.lesion_from_tip` 做的就是这一件事。

`down_reference` 默认取 world **-Y**（水平），不是 -Z。因为器具轴线通常近似竖直，
拿 -Z 当参考会退化成一个几乎随机的方向；本代码遇到这种退化会**直接报错**而不是
随便挑一个。这个方向按实际摆位改是**最可能需要现场调的一项**。

---

## 二、两臂各做各的

两条臂**各自独立规划**，各自在自己的坐标系里算，不做联合规划。左臂只管接近/夹取/
退出，右臂只管逐刀剪除，任一时刻只有一条臂在动。

RCM 点和病灶点都由标定阶段实测并落盘，运行阶段直接使用，不再重新推导。唯一还做
的交叉校验是：实测 RCM 点与标定时记录的值相差超过 `rcm_consistency_tolerance_m`
时拒绝运行——那说明 RCM 被重新标定过，病灶点已经失效了。

> 仓库里两条臂各自加载**同一份 URDF**，那份 URDF 的 `world_to_base` 是没有 origin 的
> 恒等固定关节，每条臂又有自己的 TF 话题。所以严格说，左臂的 `world` 和右臂的
> `world` 只在两个底座实际重合时才是同一个坐标系。

这一层现在按"两者重合"处理，这也是项目里既有的隐含假设。**如果哪天真需要换算**，
`config/lesion_task.yaml` 里留了 `left_frame_in_right_frame`（默认单位变换），
填实测的刚体变换即可：

```yaml
left_frame_in_right_frame:
  translation_m: [x, y, z]              # 左臂 base 在右臂 base 下的平移
  quaternion_xyzw: [x, y, z, w]
```

判断需不需要的信号：dry run 里某个右臂航点的半径远大于 492 mm。那种情况下预检会
报「需要从该臂 RCM 点插入 xxx mm，超过 max_insertion_m」并拒绝执行。

---

## 三、参数怎么调

全部参数在 `config/lesion_task.yaml`，改完重跑即可，不用重新编译。

### 切点偏移和间隙下限是同一个约束

这是最容易调错的一处。两把器械**各 Ø10 mm**（URDF 里的器具是一根 Ø10 mm 直杆，
`rm_65.urdf.xacro:542-568`），所以两条杆的中心距低于 10 mm 就是金属碰金属。

实测间隙大致等于**切点到左臂轴线的距离**，也就是 `hypot(first_offset_u_m, 横向偏移)`。
两者不能分别调：

```yaml
cut:
  first_offset_u_m: 0.015      # 径向 15 mm
  lateral_offsets_v_m: [0.0, 0.010]
min_arm_clearance_m: 0.015     # 与上面同量级
```

- **5 mm 的偏移是不够的**：那样实测间隙只有约 7.7 mm，两把 10 mm 的器械会撞。
  原始流程说的"下方 5 mm、旁边 ±5 mm"就是这个量级。现在默认取 15 mm，是被器械
  外径逼出来的，不是术式偏好。实机若比 Ø10 mm 细，按同样比例调小即可。
- **横向偏移要只取一侧**：对称的 `[+x, -x]` 会把一半切点放到左臂轴线的另一侧，
  右臂要绕过去就会把杆身横扫过抓钳的杆。请让偏移指向**右臂端口所在的那一侧**。

### 其他关键项

- `working_zone_m: 0.015` —— 以病灶点为心的工作区。左夹爪夹着病灶、右剪刀贴着它剪，
  在这个球里两者本来就该在一起，所以间隙检查**把球内的部分挖掉**，只比较球外的杆身。
  必须大于器械半径，否则会把工作区本身报成碰撞。
- `max_insertion_m: 0.35` —— 器械只有 492 mm 长，需要插入超过这个值一定是算错了位置，
  通常是病灶点和 RCM 点来自不同次标定，而不是坐标系统一的问题。
- `gripper_settle_sec` / `blade_settle_sec` —— SCS215 是位置舵机，
  `set_grip` 只写目标值就返回，**没有到位反馈**（`dual_server.py:90-115`）。
  不等行程走完就发下一条指令，剪刀那一下会变成"没剪到"。参考行程：左侧 88 步、
  右侧 220 步，`speed=50`，即约 1.8 s / 4.4 s。
- `roll_deg: 0.0` —— 注意 0 **不代表"合适"**，只是不给额外滚转。刀片平面由最短旋转
  决定，实际朝向是任意的。真正剪除时需要按刀片朝向显式设一个值。
- `park_offset_m` —— 最后一刀剪完后右臂先退这么多，给左臂让出拔出通道。

---

## 四、依赖

除 ROS 2 Humble 外：

```bash
# 夹爪舵机 SDK（不随 ROS 发布，需自行安装）
pip install ftservo-python-sdk
```

`package.xml` 里已经声明了 `rcl_interfaces`（用来读每臂的限幅参数）、
`rm_rcm_web_teleop`（复用 `ServoController` 和四元数工具），以及监控页面需要的
`cv_bridge` / `sensor_msgs` / `rm_ros_interfaces` / `std_srvs`。

编译与测试：

```bash
colcon build --packages-select mis_lesion_task

# 测试不是 pytest / colcon test，是独立的 unittest 脚本
/usr/bin/python3 src/ros2_rm_robot/mis_lesion_task/test/test_geometry.py
/usr/bin/python3 src/ros2_rm_robot/mis_lesion_task/test/test_cut_plan.py
/usr/bin/python3 src/ros2_rm_robot/mis_lesion_task/test/test_dashboard_state.py
```

三个脚本都是无 ROS、无硬件的纯逻辑测试（几何、规划、状态字典与 RCM 分级），
改完代码先跑它们。

---

## 五、操作流程

### 第 1 步：起双臂

```bash
ros2 launch rm_bringup rm_65_dual_6fb_rcm_real.launch.py
```

确认两臂的 `current_tool_pose` / `rcm_point` 都有数据、`motion_busy` 为 false：

```bash
ros2 topic echo --once /left_arm/rcm_demo/current_tool_pose
ros2 topic echo --once /right_arm/rcm_demo/rcm_point
```

### 第 2 步：标定

```bash
ros2 run mis_lesion_task lesion_calibrate
```

| 命令 | 行为 |
|---|---|
| `s [臂]` | 该臂进入手扶拖动，提示你把尖端对到病灶上 |
| `r [臂]` | 记录当前尖端位姿，算出病灶点并打印 |
| `d 6` | 微调深度（mm，默认 5.0），重算病灶点 |
| `a` | 停止拖动，校验后写入 JSON |
| `x` | 取消拖动，不改动文件 |
| `q` | 退出（保证停止拖动） |

写入的是 `data/calibration/lesion_target.json`（原子写：临时文件 + `os.replace`）。
里面记了两臂的 RCM 点，运行阶段拿它交叉校验：如果 RCM 被重新标定过、与记录值相差
超过 `rcm_consistency_tolerance_m`，运行会**直接拒绝**，因为病灶点已经失效了。

### 第 3 步：dry run（不动机器人）

```bash
ros2 run mis_lesion_task lesion_autocut
```

打印完整航点表：序号、臂、目标点、半径，以及每一刀的**杆间间隙**。人眼核对：

- 每个切点的半径是否都在 `[0.02, max_insertion_m]` 内；
- 切点是否真的落在病灶"下方/旁边"（可以另开 RViz 用 Marker 画出来看）；
- 杆间间隙那一列是否都 ≥ `min_arm_clearance_m`。

有任何一条不过，预检会直接拒绝执行，并把原因逐条列出来。

### 第 4 步：实跑

**先关掉 `dual_web_teleop`** —— 它会和本程序抢夹爪串口，也可能同时往 `web_target` 发指令。

```bash
# 冒烟：只剪一刀。先用一份改过的配置
cp config/lesion_task.yaml /tmp/single_cut.yaml
# 把 /tmp/single_cut.yaml 改成 depth_levels: 1、lateral_offsets_v_m: [0.0, 0.010]
ros2 run mis_lesion_task lesion_autocut --config /tmp/single_cut.yaml --run

# 完整流程（用装好的默认配置）
ros2 run mis_lesion_task lesion_autocut --run
```

注意 `--config` 不传时读的是**装到 share 目录里的那一份**，不是源码目录里的。
改源码的 `config/lesion_task.yaml` 后要重新 `colcon build` 才会生效；想临时试参数
就用 `--config` 指一份副本。

加 `--run` 之后还会要求输入 `y` 确认（`--yes` 跳过）。建议按
**「dry run → 单刀 → 完整流程」** 三步走，每一步都先确认上一步的日志里没有出现"目标被拒"。

### 第 5 步：用监控页面执行（一条命令，推荐）

标定写完 `lesion_target.json` 之后，执行任务只剩这一条命令：

```bash
ros2 launch mis_lesion_task lesion_task.launch.py     # http://127.0.0.1:8780
```

它起两个进程：任务程序和监控页面。
**分开两个进程是故意的**——页面是个 HTTP 服务，手术序列不能住在里面，否则浏览器断连
或页面崩溃会把运动一起带走。任务程序仍然独占机械臂和夹爪串口，页面只负责看。

流程是：任务程序打印航点表 → 对活动臂跑一遍预检 → 停在「等开始」；你在页面点
**开始任务**，它才动。跑完（成功或失败）页面都留着，方便看最终状态；要再跑一次就重新
启动本 launch。第 4 步里"先关掉 `dual_web_teleop`"那条同样适用。

可选参数：`host`、`port`、`target_file`、`config_file`、`camera_topic`、`scene_topic`、
`servo_config_file`。`target_file` / `config_file` 会**同时**传给两个进程——任务程序靠它
规划，页面靠它给每条臂的 RCM 漂移分级。

**开始任务**按钮会调用执行器的 `std_srvs/Trigger` 服务 `/lesion/start`，执行器
**在那一刻重跑一遍预检**，不通过就把原因返回给页面，页面上显示的就是它给的原因——
所以按钮点不动时，读页面上的第一条 blocker 即可，不用回终端翻日志。用 Trigger 而不是
发一个 `Bool`：`Bool` 发出去没人在听和成功是同一个样子。`/lesion/start` 和
`/lesion/status` 这两个把两个进程绑在一起的名字写死在 launch 里：执行器用 argparse 收
参数，launch 传不进 ROS 参数，只传给一边会静默把两者断开，不如不给改。

页面的四个面板：感知叠加画面（`/perception/overlay`，**只做展示**，本任务不消费它）、
当前任务（`/lesion/status`，含步骤与进度）、机械臂连接（每臂 RCM 分级 + 尖端半径 +
与标定的漂移）、末端舵机（**执行器上报**的连接状态与端口名）。急停按钮锁存后需重启
页面才能清除。

---

## 六、出错时看什么

| 现象 | 含义 |
|---|---|
| `2 s 内 motion_busy 没抬起` → 目标被拒 | 倾转超过 `max_rcm_rotation_deg`（**直接拒绝，不裁剪**）、半径越界，或手臂处于初始化状态。程序会把可能原因一起打出来 |
| `需要从该臂 RCM 点插入 xxx mm` | 目标点超出了器械长度，算错了。确认病灶点和 RCM 点来自同一次标定 |
| `处于初始化状态，倾转被锁死` | 尖端距 RCM < 20 mm。先把器械插深一点再重跑 |
| `实际到位偏差 xxx mm` | 目标点算对了但臂没走到。注意 < 0.5° 的横向目标会被 demo 归类成纯进给，横向分量被丢弃 —— 程序遇到这种阈下横向移动会放宽容差并告警，而不是一直重试 |
| 页面点了急停，日志出现 `收到取消请求` | 这是设计如此。`rcm_demo/stop` 只是让 `move_group` 停手，**不锁存**、也不阻止下一条 `web_target`；所以执行器自己维护取消标志，在每条指令前检查并抛错，交给 `finally: node.stop_all()`。没有这一步，急停之后程序还会继续对已经停住的臂发目标，直到每步 60 s 超时 |
| 舵机面板显示「未连接」 | 该状态由执行器上报，不是页面测的。执行器只有走到夹爪连接那一步才会开串口（dry run 和等待启动阶段都还没开），所以这里显示「尚未连接」是正常的；真的连不上时消息里会带原因 |

**系统没有双臂碰撞检查**：`rcm_demo` 规划每条臂时，场景里都没有另一条臂。
所以：

- 任何时刻只允许一条臂在动，动之前显式确认另一条 idle；
- 唯一的碰撞防护是预检里的杆间间隙检查，它是**静态几何计算**，不知道实际摆位；
- 实跑前仍需人眼确认摆位，并让手保持在急停按钮旁。
