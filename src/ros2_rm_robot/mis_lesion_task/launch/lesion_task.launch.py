"""Start the task program and its dashboard together -- the one-command path.

After lesion_calibrate has written the target, this is all that is left:

    ros2 launch mis_lesion_task lesion_task.launch.py

Two processes, deliberately. The dashboard is an HTTP server, and a surgical
sequence must not live inside one: a browser disconnect or a page crash would
then take the motion with it. The launch file supervises the two side by side
instead -- the task program owns the arms and the gripper serial ports, the
dashboard only watches.

The task program does not start moving on its own. It prints the waypoint
table, preflights the live arms, then waits for the page's "开始任务" button,
which re-runs that preflight at click time. When it exits -- completed or
aborted -- the dashboard stays up so the final state can still be read;
re-run this launch to run the task again.

The two topic names that tie the pair together, /lesion/status and
/lesion/start, are fixed rather than exposed, because lesion_autocut takes its
arguments through argparse and cannot be given ROS parameters from a launch
file: an override that reached only one of the two processes would silently
disconnect them. If they ever do need to move, both programs can still be
started by hand -- `ros2 run mis_lesion_task lesion_dashboard --ros-args -p
status_topic:=...` and `ros2 run mis_lesion_task lesion_autocut
--wait-for-start` -- and the names kept in step there.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage

# Empty means "resolve it the same way lesion_autocut does": the target from the
# workspace's data/calibration, the task config from the installed share.
EMPTY = ""


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("host", default_value="127.0.0.1",
                              description="监控页面的监听地址"),
        DeclareLaunchArgument("port", default_value="8780",
                              description="监控页面的端口"),
        DeclareLaunchArgument("camera_topic", default_value="/perception/overlay",
                              description="页面显示的图像话题（仅展示）"),
        DeclareLaunchArgument("scene_topic", default_value="/perception/scene",
                              description="页面显示的感知场景话题（仅展示）"),
        DeclareLaunchArgument("target_file", default_value=EMPTY,
                              description="标定结果；留空用 data/calibration 下的默认文件"),
        DeclareLaunchArgument("config_file", default_value=EMPTY,
                              description="任务参数；留空用装到 share 里的那一份"),
        DeclareLaunchArgument("servo_config_file", default_value=EMPTY,
                              description="只读端口名用的舵机配置；留空用 scs215.yaml"),
    ]

    # Both processes read the same target and config: the task program plans
    # from them, the dashboard grades each arm's RCM drift against them.
    dashboard = Node(
        package="mis_lesion_task",
        executable="lesion_dashboard",
        name="lesion_dashboard",
        output="screen",
        parameters=[{
            "host": LaunchConfiguration("host"),
            "port": LaunchConfiguration("port"),
            "camera_topic": LaunchConfiguration("camera_topic"),
            "scene_topic": LaunchConfiguration("scene_topic"),
            "target_file": LaunchConfiguration("target_file"),
            "config_file": LaunchConfiguration("config_file"),
            "servo_config_file": LaunchConfiguration("servo_config_file"),
        }],
    )

    # ExecuteProcess rather than Node: launch_ros always appends a bare
    # `--ros-args` to a Node's command line (node.py:209), and lesion_autocut
    # parses its own argv strictly, so it would refuse to start.
    # ExecutableInPackage is the same install/lib/<pkg>/<executable> lookup
    # Node does underneath, and unlike FindExecutable it does not need the
    # workspace's lib dir to be on PATH -- it never is for a Python package.
    task = ExecuteProcess(
        cmd=[
            ExecutableInPackage(
                package="mis_lesion_task", executable="lesion_autocut"),
            "--wait-for-start",
            "--target", LaunchConfiguration("target_file"),
            "--config", LaunchConfiguration("config_file"),
        ],
        name="lesion_autocut",
        output="screen",
        # No Shutdown() on exit: a task that ends is not a launch failure, and
        # the operator still needs the page to read the final state off.
        on_exit=[LogInfo(msg="lesion_autocut 已退出；页面仍在运行，重新启动本 launch 可再次执行任务")],
    )

    return LaunchDescription(arguments + [dashboard, task])
