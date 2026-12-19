"""Validate and translate teaching poses without ROS or hardware access."""

import copy
import math


MIN_REPLAY_RADIUS = 0.020
PREPARATION_RADIUS = 0.021
INSERTION_STEP = 0.005


def pose_geometry(pose, pivot):
    validated = translate_pose(pose, pivot, pivot)
    position = vector(validated["position"], "xyz", "pose position")
    center = rcm_point(pivot)
    quat_x, quat_y, quat_z, quat_w = vector(validated["orientation"], "xyzw", "orientation")
    norm = math.sqrt(quat_x**2 + quat_y**2 + quat_z**2 + quat_w**2)
    quat_x, quat_y, quat_z, quat_w = (
        value / norm for value in (quat_x, quat_y, quat_z, quat_w)
    )
    axis = (
        2 * (quat_x * quat_z + quat_w * quat_y),
        2 * (quat_y * quat_z - quat_w * quat_x),
        1 - 2 * (quat_x**2 + quat_y**2),
    )
    offset = tuple(value - origin for value, origin in zip(position, center))
    depth = sum(value * direction for value, direction in zip(offset, axis))
    error = math.sqrt(sum((value - depth * direction)**2 for value, direction in zip(offset, axis)))
    return axis, depth, error


def axial_preparation_target(pose, pivot):
    axis, depth, error = pose_geometry(pose, pivot)
    if error > 0.002 or depth < -0.002:
        raise ValueError("当前器械轴线不满足 RCM 或尖端位于 RCM 后方，无法自动轴向准备")
    if depth >= PREPARATION_RADIUS - 0.0005:
        return None
    target = copy.deepcopy(pose)
    next_depth = min(PREPARATION_RADIUS, depth + INSERTION_STEP)
    target["position"] = dict(zip("xyz", (
        origin + next_depth * direction for origin, direction in zip(rcm_point(pivot), axis)
    )))
    return target


def trim_initial_motion(actions, pivots):
    motion_sides = {action["arm"] for action in actions if action.get("type") != "gripper"}
    started = set()
    retained = []
    skipped = dict.fromkeys(motion_sides, 0)
    for action in actions:
        side = action["arm"]
        if action.get("type") != "gripper" and side not in started:
            _, depth, error = pose_geometry(action, pivots[side])
            if depth <= MIN_REPLAY_RADIUS:
                skipped[side] += 1
                continue
            if error > 0.002:
                raise ValueError(f"{side} 首个回放目标不满足 RCM 轴线约束")
            started.add(side)
        retained.append(action)
    if started != motion_sides:
        raise ValueError(f"没有超过 20 mm 的回放目标：{sorted(motion_sides - started)}")
    return retained, skipped, motion_sides


def vector(document, keys, label):
    if not isinstance(document, dict):
        raise ValueError(f"{label} must be an object")
    try:
        values = tuple(float(document[key]) for key in keys)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"invalid {label}") from error
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{label} must be finite")
    return values


def rcm_point(document):
    if not isinstance(document, dict) or not document.get("frame_id"):
        raise ValueError("RCM point requires a frame_id")
    return vector(document.get("position"), "xyz", "RCM position")


def translate_pose(pose, recorded_rcm, current_rcm):
    recorded = rcm_point(recorded_rcm)
    current = rcm_point(current_rcm)
    if not isinstance(pose, dict):
        raise ValueError("missing recorded pose")
    if not (pose.get("frame_id") == recorded_rcm["frame_id"] == current_rcm["frame_id"]):
        raise ValueError("pose and RCM frames must match; implicit TF conversion is unsupported")
    position = vector(pose.get("position"), "xyz", "pose position")
    orientation = vector(pose.get("orientation"), "xyzw", "pose orientation")
    if not math.isclose(sum(value * value for value in orientation), 1.0, abs_tol=1e-3):
        raise ValueError("pose orientation must be a unit quaternion")
    translated = copy.deepcopy(pose)
    translated["position"] = dict(zip("xyz", (
        value - old + new for value, old, new in zip(position, recorded, current)
    )))
    vector(translated["position"], "xyz", "translated position")
    return translated


def translate_teaching(start_poses, actions, recorded_rcms, current_rcms):
    if not isinstance(recorded_rcms, dict):
        raise ValueError("relative playback requires recorded rcm_points; record a new take")
    if not isinstance(start_poses, dict):
        raise ValueError("relative playback requires start_poses")
    starts = {}
    for side in ("left", "right"):
        starts[side] = translate_pose(
            start_poses.get(side), recorded_rcms.get(side), current_rcms.get(side)
        )
    translated = []
    for action in actions:
        side = action["arm"]
        translated.append(
            copy.deepcopy(action) if action.get("type") == "gripper" else
            translate_pose(action, recorded_rcms[side], current_rcms[side])
        )
    return starts, translated
