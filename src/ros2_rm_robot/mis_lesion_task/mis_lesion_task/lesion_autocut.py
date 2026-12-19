#!/usr/bin/env python3
"""Run the scripted grasp-and-cut sequence from a saved lesion target.

Prints the full waypoint table first and waits for confirmation, then runs:
the left arm grasps the lesion, the right scissors cut once below it and again
deeper and to the side, and finally the left arm carries the lesion out.

Nothing here is an emergency stop. Keep a hand on the hardware stop whenever
this is running against real arms.
"""

import argparse
import json
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from . import geometry, plan, status
from .rcm_client import LesionTaskNode, MotionError

CONFIRM_WORD = "y"


class TaskReporter:
    """Publish ``/lesion/status`` so the dashboard can see what this is doing.

    The payload is built by ``status.build_task_status`` (a pure function, so it
    is unit tested) and published on a timer rather than on every change: the
    publisher is then only ever touched from the executor thread, and half a
    second of latency is invisible on a status page.

    The gripper state comes from this process because this process owns the
    serial ports. The dashboard must not probe them itself -- see the note in
    ``rcm_client.gripper_status``.
    """

    def __init__(self, node, topic="/lesion/status", period_sec=0.5):
        self._node = node
        self._publisher = node.create_publisher(String, topic, 10)
        self._lock = threading.Lock()
        self._fields = {
            "state": status.IDLE,
            "step": "",
            "step_index": 0,
            "total_steps": 0,
            "message": "正在初始化",
            "blockers": [],
            "target_loaded": False,
        }
        node.create_timer(period_sec, self._publish)

    def update(self, **fields):
        unknown = set(fields) - set(self._fields)
        if unknown:
            raise ValueError(f"unknown status field(s): {sorted(unknown)}")
        with self._lock:
            self._fields.update(fields)

    def snapshot(self):
        with self._lock:
            return dict(self._fields)

    def publish_now(self):
        """Publish without waiting for the next tick.

        Terminal states need this: the process destroys the node -- and with it
        the timer -- as soon as the run is over.
        """
        self._publish()

    def _publish(self):
        fields = self.snapshot()
        fields["grippers"] = self._node.gripper_status()
        message = String()
        message.data = json.dumps(
            status.build_task_status(**fields), ensure_ascii=False, allow_nan=False
        )
        self._publisher.publish(message)


def describe(target: plan.LesionTarget, config: plan.TaskConfig, rcm_points: dict,
             steps: list) -> None:
    print(f"病灶点 ({target.lesion_position[0]:+.4f}, {target.lesion_position[1]:+.4f}, "
          f"{target.lesion_position[2]:+.4f}) m，深度 {target.depth_from_tip_m * 1000.0:.1f} mm")
    print(f"器具轴线 ({target.tool_axis[0]:+.4f}, {target.tool_axis[1]:+.4f}, "
          f"{target.tool_axis[2]:+.4f})")
    u, v = plan.local_frame(target, config.down_reference)
    print(f"'下方' u ({u[0]:+.4f}, {u[1]:+.4f}, {u[2]:+.4f})，"
          f"'旁边' v ({v[0]:+.4f}, {v[1]:+.4f}, {v[2]:+.4f})")
    for side, rcm in sorted(rcm_points.items()):
        print(f"{side} 臂 RCM ({rcm[0]:+.4f}, {rcm[1]:+.4f}, {rcm[2]:+.4f}) m")
    print()
    print(f"  {'航点':<20} {'臂':<6} {'目标点 (m)':<28} {'半径':>9}  {'杆间间隙':>10}")
    for label, point, side, radius, clearance in plan.radius_report(target, config, rcm_points):
        if clearance is None:
            gap = "—"
        elif clearance == float("inf"):
            gap = "无比较段"
        else:
            gap = f"{clearance * 1000.0:.1f} mm"
        print(f"  {label:<20} {side:<6} "
              f"({point[0]:+.4f}, {point[1]:+.4f}, {point[2]:+.4f})  "
              f"{radius * 1000.0:6.1f} mm  {gap:>10}")
    print()
    print("  「杆间间隙」是两把器械在病灶工作区之外、杆身之间的最小中心距。")
    print("  两把器械各 Ø10 mm，所以这个数字低于 10 mm 就是金属碰金属；")
    print("  它大致等于切点到左臂轴线的距离，改切点偏移就会改它。")
    print()
    print(f"共 {len(steps)} 个步骤，其中 "
          f"{sum(1 for step in steps if step.action == 'move')} 次移动、"
          f"{sum(1 for step in steps if step.action == 'gripper')} 次夹爪动作")


def preflight(node: LesionTaskNode, target: plan.LesionTarget, config: plan.TaskConfig,
              rcm_points: dict) -> list:
    """Return the reasons not to run, checking the live robot against the plan."""
    problems = list(plan.waypoint_problems(target, config, rcm_points))
    problems.extend(status.calibration_blockers(target, config, rcm_points))

    for side in node.SIDES:
        try:
            tip, _, rcm = node.snapshot(side)
        except MotionError as error:
            problems.append(str(error))
            continue
        radius = geometry.distance(tip, rcm)
        if radius < geometry.INITIALIZING_RADIUS_M:
            problems.append(
                f"{side} 臂尖端距 RCM 只有 {radius * 1000.0:.1f} mm，"
                "处于初始化状态，倾转被锁死、只接受轴向进退；请先把器械插深一点"
            )
    return problems


def run(node: LesionTaskNode, steps: list, tolerance_m: float, reporter=None) -> None:
    total = len(steps)
    for index, step in enumerate(steps, start=1):
        # Checked every step as well as before every single instruction: a stop
        # requested from the page has to take effect even between two commands
        # of the same move.
        node.check_cancelled()
        print(f"[{index}/{total}] {step.describe()}")
        if reporter is not None:
            reporter.update(
                state=status.EXECUTING,
                step=step.label,
                step_index=index - 1,
                message=f"[{index}/{total}] {step.describe()}",
            )
        if step.action == "move":
            # Only one arm is ever commanded at a time: the demo plans each arm
            # without the other in its scene, so there is no collision checking
            # to fall back on.
            node.wait_until_idle(step.side)
            node.move_to_point(step.side, step.value, roll_rad=step.roll_rad,
                               tolerance_m=tolerance_m)
        else:
            node.gripper(step.side, step.value, settle_sec=step.settle_sec)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target", default=None,
                        help=f"标定结果；默认 {plan.TARGET_FILENAME}")
    parser.add_argument("--config", default=None,
                        help=f"任务参数；默认 {plan.CONFIG_FILENAME}")
    parser.add_argument("--run", action="store_true",
                        help="实际执行；不加这个参数只打印航点表")
    parser.add_argument("--wait-for-start", action="store_true",
                        help="不读 stdin，改为等监控页面点击「开始任务」（隐含 --run）。"
                             "每次收到启动请求都会重跑一次预检")
    parser.add_argument("--yes", action="store_true",
                        help="跳过最后的 y 确认（仍需 --run）")
    parser.add_argument("--tolerance-mm", type=float, default=None,
                        help="覆盖每个目标点的到位容差")
    parsed = parser.parse_args(args=args)

    try:
        target_path = parsed.target or plan.default_target_path()
        config_path = parsed.config or plan.default_config_path()
        target = plan.load_lesion_target(target_path)
        config = plan.load_task_config(config_path)
    except Exception as error:
        print(f"读取标定或配置失败：{error}", file=sys.stderr)
        return 1
    tolerance_m = (
        parsed.tolerance_mm / 1000.0 if parsed.tolerance_mm else config.position_tolerance_m
    )

    rclpy.init(args=None)
    node = LesionTaskNode("lesion_autocut")
    # Publisher, timer and service are all created before the executor starts
    # spinning, so nothing is added to a wait set while it is being waited on.
    reporter = TaskReporter(node, topic=node.status_topic_name)
    start_event = threading.Event()
    # Filled in once the waypoints exist. The service is up before that (the
    # page should be able to say "starting up" rather than "no such service"),
    # so the callback has to cope with being called too early.
    prepared = {"steps": []}

    def handle_start(_request, response):
        """Answer a start request from the dashboard, preflighting again first.

        A Trigger rather than a bare Bool subscribe: the dashboard has to learn
        whether this process accepted, and why not, and the only authoritative
        answer comes from re-checking the live robot at the moment of the click.
        """
        if start_event.is_set():
            response.success = False
            response.message = "任务已在执行中"
            return response
        if not prepared["steps"]:
            response.success = False
            response.message = "任务程序尚未准备完成（正在读取双臂状态）"
            return response
        problems = preflight(node, target, config, node.rcm_points())
        if problems:
            for problem in problems:
                print(f"  - {problem}", file=sys.stderr)
            response.success = False
            response.message = "；".join(problems[:3])
            if len(problems) > 3:
                response.message += f"（共 {len(problems)} 条）"
            reporter.update(state=status.READY, blockers=problems,
                            message=f"预检未通过：{problems[0]}")
            return response
        total = len(prepared["steps"])
        reporter.update(state=status.EXECUTING, blockers=[],
                        message=f"预检通过，开始执行 {total} 步")
        response.success = True
        response.message = f"预检通过，开始执行 {total} 步"
        start_event.set()
        return response

    node.create_service(Trigger, node.start_service_name, handle_start)

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    exit_code = 1
    try:
        print(f"标定文件 {target_path}")
        print(f"任务配置 {config_path}\n")
        node.wait_until_idle("left")
        node.wait_until_idle("right")
        rcm_points = node.rcm_points()
        for side in node.SIDES:
            if side not in rcm_points:
                raise MotionError(f"{side} 臂没有收到 RCM 点，请确认双臂 rcm_demo 已启动")

        steps = plan.build_steps(target, config, rcm_points)
        prepared["steps"] = steps
        describe(target, config, rcm_points, steps)
        node.read_step_limits("left")
        node.read_step_limits("right")
        reporter.update(total_steps=len(steps), target_loaded=True)

        problems = preflight(node, target, config, rcm_points)
        if problems:
            print("\n预检未通过：", file=sys.stderr)
            for problem in problems:
                print(f"  - {problem}", file=sys.stderr)
        reporter.update(
            state=status.READY,
            blockers=problems,
            message=(f"预检未通过，共 {len(problems)} 条" if problems
                     else "预检通过，等待开始"),
        )

        if not (parsed.run or parsed.wait_for_start):
            if problems:
                raise MotionError("预检未通过，未执行任何动作")
            print("\n这是 dry run，没有动作。确认无误后加 --run 实际执行。")
            return 0

        if problems and not parsed.wait_for_start:
            raise MotionError("预检未通过，未执行任何动作")

        if parsed.wait_for_start:
            print(f"\n预检完成，{len(steps)} 步已就绪。"
                  "请在监控页面点击「开始任务」（Ctrl-C 退出）。")
            while not start_event.wait(0.5):
                if node.cancel_requested:
                    print("收到取消请求，退出。", file=sys.stderr)
                    return 1
        elif not parsed.yes:
            answer = input(f"\n确认执行上述 {len(steps)} 步？输入 {CONFIRM_WORD} 开始：")
            if answer.strip().lower() != CONFIRM_WORD:
                print("已取消，未执行任何动作")
                return 0

        node.check_cancelled()
        if not node.connect_grippers():
            raise MotionError(
                f"夹爪串口打开失败：{node.gripper_error}；"
                "请关闭 dual_web_teleop 等占用串口的程序后重试"
            )
        start = time.monotonic()
        run(node, steps, tolerance_m, reporter)
        elapsed = time.monotonic() - start
        print(f"\n全部 {len(steps)} 步完成，用时 {elapsed:.1f} s")
        reporter.update(state=status.COMPLETED, step_index=len(steps),
                        message=f"全部 {len(steps)} 步完成，用时 {elapsed:.1f} s")
        reporter.publish_now()
        exit_code = 0
    except (MotionError, ValueError, RuntimeError) as error:
        print(f"\n执行失败：{error}", file=sys.stderr)
        print("已请求停止双臂；软件停止不是急停，必要时请按硬件急停。", file=sys.stderr)
        reporter.update(state=status.ABORTED, message=f"执行失败：{error}")
        reporter.publish_now()
    except KeyboardInterrupt:
        print("\n收到中断，正在停止双臂", file=sys.stderr)
        reporter.update(state=status.ABORTED, message="收到中断，已停止双臂")
        reporter.publish_now()
    finally:
        node.stop_all()
        time.sleep(0.5)
        node.release_grippers()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
