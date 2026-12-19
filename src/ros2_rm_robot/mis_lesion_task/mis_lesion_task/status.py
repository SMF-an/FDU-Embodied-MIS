"""Logic the task executor and the dashboard must agree on, without ROS.

``lesion_autocut`` and ``lesion_dashboard`` are separate processes, but they
share two things that need no robot to work out: the payload published on
``/lesion/status``, and how one arm's RCM state is graded. Keeping both here
means they can be tested with plain ``unittest`` -- no rclpy, no cv2, no serial
port, no arms.

The dashboard renders the Chinese strings this module returns. That is
deliberate: there is exactly one place that decides what a condition is called,
so the page cannot drift from what the executor would refuse to run on.
"""

from __future__ import annotations

import threading

from . import geometry

# Task states, published on /lesion/status. The page maps these to Chinese.
IDLE = "IDLE"            # nothing loaded yet, or still reading the calibration
READY = "READY"          # preflight passed; waiting for /lesion/start
EXECUTING = "EXECUTING"
COMPLETED = "COMPLETED"
ABORTED = "ABORTED"

# Rungs of the arm panel, in the order they are checked. Each is a condition the
# operator has to be able to tell apart, because the fix is different for each.
LEVEL_OFFLINE = "offline"
LEVEL_FRAME = "frame_mismatch"
LEVEL_QUATERNION = "quaternion_invalid"
LEVEL_RADIUS = "radius_out_of_range"
LEVEL_INITIALIZING = "rcm_initializing"
LEVEL_AXIS = "axis_error"
LEVEL_DRIFT = "calibration_drift"
LEVEL_OK = "ok"


class CancellationFlag:
    """One-way cancel flag shared by the cancel topic and the run loop.

    A stop requested from the dashboard cannot be a bare ``rcm_demo/stop``
    publish: that call only stops the current ``move_group`` motion, it does not
    latch, and it does not stop the next target from being sent. The scripted
    sequence therefore has to check something of its own between instructions,
    which is what this is.
    """

    def __init__(self) -> None:
        self._event = threading.Event()

    def request(self) -> None:
        self._event.set()

    def reset(self) -> None:
        """Clear the flag before a fresh run; a cancel is sticky within one run."""
        self._event.clear()

    def __bool__(self) -> bool:
        return self._event.is_set()


def progress_fraction(completed: int, total: int) -> float:
    """Fraction of the scripted sequence finished, clamped to [0, 1]."""
    if total <= 0:
        return 0.0
    return max(0.0, min(1.0, float(completed) / float(total)))


def calibration_blockers(target, config, rcm_points, missing_message=None):
    """Reasons the saved calibration cannot be trusted right now.

    Pure: ``rcm_points`` is a plain ``{side: (x, y, z)}`` mapping, so this can be
    evaluated without a robot. The caller adds its own live checks (fresh pose,
    usable radius) on top.
    """
    problems = []
    if target is None:
        problems.append(
            missing_message or "未找到病灶标定文件，请先运行 lesion_calibrate"
        )
        return problems
    recorded_points = getattr(target, "rcm_at_calibration", None) or {}
    if not recorded_points:
        problems.append("标定文件里没有记录 RCM 点，请重新运行 lesion_calibrate")
    for side, recorded in sorted(recorded_points.items()):
        current = rcm_points.get(side)
        if current is None:
            problems.append(f"{side} 臂没有收到 RCM 点，请确认双臂 rcm_demo 已启动")
            continue
        drift = geometry.distance(current, recorded)
        if drift > config.rcm_consistency_tolerance_m:
            problems.append(
                f"{side} 臂 RCM 点与标定时相差 {drift * 1000.0:.1f} mm，"
                f"超过 {config.rcm_consistency_tolerance_m * 1000.0:.1f} mm；"
                "RCM 可能被重新标定过，病灶点已失效，请重新运行 lesion_calibrate"
            )
    return problems


def build_task_status(state, step="", step_index=0, total_steps=0, message="",
                      blockers=(), grippers=None, target_loaded=False):
    """Build the payload published on ``/lesion/status``.

    One topic carries everything the page needs about the task, because the two
    alternatives are worse: ``rm_ros_interfaces/TaskStatus`` has no room for the
    start blockers or the gripper state, so using it would mean a second topic
    whose fields could disagree with this one.
    """
    return {
        "state": state,
        "step": step,
        "step_index": int(step_index),
        "total_steps": int(total_steps),
        "progress": progress_fraction(step_index, total_steps),
        "message": message,
        "blockers": [str(item) for item in blockers],
        "grippers": dict(grippers or {}),
        "target_loaded": bool(target_loaded),
    }


def rcm_health(pose_online, frame_match, geometry_error, tip_radius_m,
               axis_error_m, drift_m, tolerance_m, frame=""):
    """Grade one arm the way the dashboard's arm panel does.

    Returns ``(level, text)``. The order matters and is not arbitrary: the
    initializing and drift rungs are the two conditions this task will actually
    refuse to run on, so they must not be masked by a vaguer message above them.
    """
    if not pose_online:
        return LEVEL_OFFLINE, "等待位姿/RCM 点话题"
    if not frame_match:
        return LEVEL_FRAME, "坐标系不一致"
    if geometry_error:
        return LEVEL_QUATERNION, "尖端姿态无效"
    if tip_radius_m is None or axis_error_m is None:
        return LEVEL_OFFLINE, "等待位姿/RCM 点话题"
    if tip_radius_m > geometry.MAX_TOOL_RADIUS_M:
        return LEVEL_RADIUS, f"尖端距 RCM {tip_radius_m:.3f} m，超出范围"
    if tip_radius_m < geometry.INITIALIZING_RADIUS_M:
        return (
            LEVEL_INITIALIZING,
            f"尖端距 RCM {tip_radius_m * 1000.0:.0f} mm · 初始化中，倾转锁定",
        )
    if axis_error_m > geometry.RCM_TOLERANCE_M:
        return (
            LEVEL_AXIS,
            f"器具轴线偏差 {axis_error_m * 1000.0:.1f} mm，"
            f"限值 {geometry.RCM_TOLERANCE_M * 1000.0:.0f} mm",
        )
    if drift_m is not None and drift_m > tolerance_m:
        return (
            LEVEL_DRIFT,
            f"RCM 与标定相差 {drift_m * 1000.0:.1f} mm，病灶点已失效",
        )
    return LEVEL_OK, f"有效 · {frame}"
