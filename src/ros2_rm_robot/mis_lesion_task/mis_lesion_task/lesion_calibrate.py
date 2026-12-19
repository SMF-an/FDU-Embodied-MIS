#!/usr/bin/env python3
"""Mark the lesion with the left arm and save the target for the cut program.

Hand-guide the left arm until the tool tip is on the lesion, record it, and the
real lesion point is taken to be ``depth_m`` further along the tool axis. The
recorded pose also fixes the lesion-local frame every cut offset is expressed
in, so this is the step that decides where the scissors go.
"""

import argparse
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from . import geometry, plan
from .rcm_client import LesionTaskNode, MotionError

DEFAULT_DEPTH_MM = 5.0
SIDES = ("left", "right")


class LesionCalibrator:
    """Interactive state for the calibration; the node does all the ROS work."""

    def __init__(self, node: LesionTaskNode, output_path: str, depth_m: float,
                 config: plan.TaskConfig = None):
        self.node = node
        self.output_path = output_path
        self.depth_m = depth_m
        # The cut program's own config, so the checks here test the settings that
        # will actually be used rather than the dataclass defaults. Falls back to
        # the defaults if the file cannot be read, and says so.
        self.config = config or plan.TaskConfig()
        self.dragging = None
        self.recorded = None

    def start(self, side: str) -> None:
        if side != "left":
            raise ValueError("病灶用左臂点出；右臂只用于剪除")
        if self.dragging is not None:
            raise ValueError(f"请先结束 {self.dragging} 臂的手扶拖动")
        self.node.wait_until_idle(side)
        self.node.set_drag_teach(side, True)
        self.dragging = side
        print(
            f"{side} 臂已进入手扶拖动。轻扶器械把尖端对准病灶的大概位置后输入 r 记录；"
            "注意拖动不受 RCM 约束，记录时会检查轴线是否穿过 RCM 点"
        )

    def record(self, side: str) -> None:
        if self.dragging != side:
            raise ValueError(f"请先对 {side} 臂执行 s")
        tip, quaternion, _ = self.node.snapshot(side)
        axis = geometry.tool_axis_from_quaternion(quaternion)
        lesion = geometry.lesion_from_tip(tip, axis, self.depth_m)
        self.recorded = plan.LesionTarget(
            frame_id=plan.PLANNING_FRAME,
            depth_from_tip_m=self.depth_m,
            tip_position=tip,
            tip_quaternion=quaternion,
            tool_axis=axis,
            lesion_position=lesion,
            rcm_at_calibration={},
        )
        self.report()

    def report(self) -> None:
        target = self.recorded
        if target is None:
            return
        tip, lesion, axis = target.tip_position, target.lesion_position, target.tool_axis
        print(f"  尖端     ({tip[0]:.4f}, {tip[1]:.4f}, {tip[2]:.4f}) m")
        print(f"  器具轴线 ({axis[0]:.4f}, {axis[1]:.4f}, {axis[2]:.4f})")
        print(f"  病灶点   ({lesion[0]:.4f}, {lesion[1]:.4f}, {lesion[2]:.4f}) m"
              f"  = 尖端沿轴线再进 {self.depth_m * 1000.0:.1f} mm")
        for side, rcm in sorted(self.node.rcm_points().items()):
            print(f"  {side} 臂 RCM ({rcm[0]:.4f}, {rcm[1]:.4f}, {rcm[2]:.4f}) m"
                  f"，病灶点半径 {geometry.distance(lesion, rcm) * 1000.0:.1f} mm")
    def set_depth(self, depth_mm: float) -> None:
        if not math.isfinite(depth_mm) or depth_mm <= 0.0:
            raise ValueError("深度必须是正的毫米数")
        self.depth_m = depth_mm / 1000.0
        if self.recorded is None:
            print(f"病灶深度已设为 {depth_mm:.1f} mm；还没记录尖端位姿")
            return
        # Recomputed from the recorded tip and axis rather than a fresh pose: the
        # depth must stay relative to what was actually recorded.
        recorded = self.recorded
        self.recorded = plan.LesionTarget(
            frame_id=recorded.frame_id,
            depth_from_tip_m=self.depth_m,
            tip_position=recorded.tip_position,
            tip_quaternion=recorded.tip_quaternion,
            tool_axis=recorded.tool_axis,
            lesion_position=geometry.lesion_from_tip(
                recorded.tip_position, recorded.tool_axis, self.depth_m
            ),
            rcm_at_calibration=recorded.rcm_at_calibration,
        )
        self.report()

    def _validated_target(self) -> plan.LesionTarget:
        if self.dragging != "left" or self.recorded is None:
            raise ValueError("左臂需要先 s 手扶拖动、再 r 记录尖端位姿")
        tip, quaternion, rcm_left = self.node.snapshot("left")
        recorded = self.recorded
        moved = geometry.distance(tip, recorded.tip_position)
        if moved > 0.002:
            raise ValueError(
                f"记录后尖端又移动了 {moved * 1000.0:.1f} mm；"
                "请保持不动重新 r 记录，否则病灶点与器具轴线不再对应"
            )
        axis = geometry.tool_axis_from_quaternion(quaternion)
        if geometry.norm(geometry.subtract(axis, recorded.tool_axis)) > 1e-6:
            raise ValueError("记录后器械朝向变了，请重新 r 记录")

        radius = geometry.distance(recorded.lesion_position, rcm_left)
        if not geometry.MIN_TOOL_RADIUS_M <= radius <= geometry.MAX_TOOL_RADIUS_M:
            raise ValueError(
                f"病灶点到左臂 RCM 的距离是 {radius * 1000.0:.1f} mm，"
                f"超出 [{geometry.MIN_TOOL_RADIUS_M * 1000.0:.0f}, "
                f"{geometry.MAX_TOOL_RADIUS_M * 1000.0:.0f}] mm；"
                "尖端离 RCM 太近时 rcm_demo 会锁死倾转，请把器械插深一点再标定"
            )
        # The down reference decides where the first cut goes, and a tool axis
        # near-parallel to it makes "below the lesion" meaningless. Refuse here,
        # at the one moment a human is standing at the robot and can change it.
        sine = geometry.reference_sine(axis, self.config.down_reference)
        if sine < geometry.MIN_REFERENCE_SINE:
            raise ValueError(
                f"器具轴线与 down_reference {self.config.down_reference} 只差 "
                f"{math.degrees(math.asin(min(1.0, sine))):.1f} 度，"
                "'下方'无法确定。请改 lesion_task.yaml 的 down_reference 为与器具轴线"
                f"夹角大于 {math.degrees(math.asin(geometry.MIN_REFERENCE_SINE)):.0f} 度的方向"
            )
        return plan.LesionTarget(
            frame_id=recorded.frame_id,
            depth_from_tip_m=recorded.depth_from_tip_m,
            tip_position=recorded.tip_position,
            tip_quaternion=recorded.tip_quaternion,
            tool_axis=axis,
            lesion_position=recorded.lesion_position,
            rcm_at_calibration=self.node.rcm_points(),
        )

    def finish(self) -> None:
        target = self._validated_target()
        self.node.set_drag_teach("left", False)
        self.dragging = None
        if not target.rcm_at_calibration:
            raise ValueError("还没有收到双臂的 RCM 点，无法写入标定文件")
        plan.write_lesion_target(self.output_path, target)
        print(f"已写入 {self.output_path}")
        print("运行 cut 程序前请确认：双臂都已启动、RCM 未重新标定、"
              "且 lesion_task.yaml 里的 down_reference 指向你想要的'下方'")

    def cancel(self) -> None:
        if self.dragging is None:
            print("当前不在手扶拖动模式")
            return
        self.node.set_drag_teach(self.dragging, False)
        self.dragging = None
        print("手扶拖动已停止；未写入文件")


def parse_depth(words) -> float:
    if len(words) == 1:
        return DEFAULT_DEPTH_MM
    if len(words) != 2:
        raise ValueError("用法：d [毫米]，例如 d 5.5")
    return float(words[1])


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        default=None,
        help=f"标定结果路径；默认 {plan.TARGET_FILENAME} 放在工作区 data/calibration/ 下",
    )
    parser.add_argument("--depth-mm", type=float, default=DEFAULT_DEPTH_MM)
    parser.add_argument(
        "--config",
        default=None,
        help=f"任务配置，用于校验 '下方' 是否可确定；默认 {plan.CONFIG_FILENAME}",
    )
    parsed = parser.parse_args(args=args)

    try:
        config_path = parsed.config or plan.default_config_path()
        config = plan.load_task_config(config_path)
        print(f"已读取任务配置 {config_path}：down_reference={config.down_reference}")
    except Exception as error:
        config = plan.TaskConfig()
        print(f"警告：读取任务配置失败（{error}），改用默认值 "
              f"down_reference={config.down_reference} 做校验", file=sys.stderr)

    rclpy.init(args=None)
    node = LesionTaskNode("lesion_calibrator")
    output_path = parsed.output or plan.default_target_path()
    calibrator = LesionCalibrator(node, output_path, parsed.depth_mm / 1000.0, config)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    print("病灶标定命令：")
    print("  s left        左臂进入手扶拖动（先停止双臂 Web 遥控器）")
    print("  r left        记录当前尖端位姿，算出病灶点")
    print(f"  d [毫米]      调整病灶深度（当前 {parsed.depth_mm:.1f} mm）")
    print("  a             停止拖动、校验并写入标定文件")
    print("  x             停止拖动，不写文件")
    print("  q             退出")
    try:
        while True:
            try:
                words = input("lesion> ").strip().split()
            except EOFError:
                break
            if not words:
                continue
            action = words[0]
            try:
                if action in ("q", "quit"):
                    break
                elif action == "s":
                    side = words[1] if len(words) > 1 else "left"
                    calibrator.start(side)
                elif action == "r":
                    side = words[1] if len(words) > 1 else "left"
                    calibrator.record(side)
                elif action == "d":
                    calibrator.set_depth(parse_depth(words))
                elif action == "a":
                    calibrator.finish()
                elif action == "x":
                    calibrator.cancel()
                else:
                    print("输入 s|r|a|x [left] 、d [毫米] 或 q")
            except (MotionError, ValueError, RuntimeError) as error:
                print(f"操作失败：{error}")
    except KeyboardInterrupt:
        print()
    finally:
        if calibrator.dragging is not None:
            try:
                node.set_drag_teach(calibrator.dragging, False)
            except Exception as error:  # pragma: no cover - best effort at exit
                print(f"退出时停止手扶拖动失败：{error}", file=sys.stderr)
        node.stop_all()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
