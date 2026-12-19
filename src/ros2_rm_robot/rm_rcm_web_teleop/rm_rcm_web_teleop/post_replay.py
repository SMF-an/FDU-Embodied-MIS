"""Geometry and ordered steps for the optional post-replay sequence."""

import copy
import math

from .relative_playback import pose_geometry, vector


def axial_target(anchor, pivot, distance):
    axis, depth, error = pose_geometry(anchor, pivot)
    if error > 0.002 or depth <= 0.020:
        raise ValueError("续接动作的结束位姿必须满足 RCM 且插入深度超过 20 mm")
    if depth + distance > 1.0:
        raise ValueError("续接动作超过允许插入范围")
    target = copy.deepcopy(anchor)
    target["position"] = {
        key: anchor["position"][key] + distance * direction
        for key, direction in zip("xyz", axis)
    }
    return target


def sequence_steps(anchors, pivots):
    steps = []
    for side, repetitions in (("left", 1), ("right", 3)):
        for cycle in range(1, repetitions + 1):
            steps.append((side, "open", None))
            steps.append((side, "move", axial_target(anchors[side], pivots[side], cycle * 0.005)))
            steps.append((side, "close", None))
    for side, distances in (("left", (0.0,)), ("right", (0.010, 0.005, 0.0))):
        for distance in distances:
            steps.append((side, "move", axial_target(anchors[side], pivots[side], distance)))
    return steps


def pose_errors(current, target):
    if current.get("frame_id") != target.get("frame_id"):
        return math.inf, math.inf
    position = vector(current.get("position"), "xyz", "current position")
    expected = vector(target.get("position"), "xyz", "target position")
    position_error = math.dist(position, expected)
    orientation = vector(current.get("orientation"), "xyzw", "current orientation")
    expected_orientation = vector(target.get("orientation"), "xyzw", "target orientation")
    norm = math.sqrt(sum(value * value for value in orientation))
    expected_norm = math.sqrt(sum(value * value for value in expected_orientation))
    if norm < 1e-9 or expected_norm < 1e-9:
        return position_error, math.inf
    dot = abs(sum(value * expected_value for value, expected_value in zip(orientation, expected_orientation)))
    angle = 2 * math.acos(min(1.0, dot / (norm * expected_norm)))
    return position_error, math.degrees(angle)


def pose_reached(current, target):
    position_error, angle_error = pose_errors(current, target)
    return position_error <= 0.001 and angle_error <= 0.5
