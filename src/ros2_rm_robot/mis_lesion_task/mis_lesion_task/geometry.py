"""Pure geometry for RCM-constrained lesion targeting.

Everything here is a plain function over tuples and standard library math, with
no ROS import, so the parts that are easiest to get wrong -- the tool axis, the
lesion-local frame, and the waypoint splitting that keeps every published
target inside the RCM demo's per-command limits -- can be tested without a
robot.

The quaternion helpers are the same implementations ``rm_rcm_web_teleop.server``
uses. This repository duplicates them per package rather than sharing a module.
"""

from __future__ import annotations

import math

# The demo's own floor is 0.02 m only inside its axial branch; a tilting goal
# only needs 1e-4 (rm65_rcm_demo.cpp:811, 835-836). This module deliberately
# keeps the stricter 0.02 m floor everywhere, so that every point this code
# produces is also valid as an axial move and never lands the tip in the
# "initializing" regime where tilt and roll are locked (rm65_rcm_demo.cpp:818-828).
MIN_TOOL_RADIUS_M = 0.02
MAX_TOOL_RADIUS_M = 1.0
INITIALIZING_RADIUS_M = 0.02

# How far the tip may sit off the RCM axis before the demo refuses to plan from
# the pose. Fixed by the demo and not configurable from the launch, so both the
# motion client and the dashboard grade an arm against this same number.
RCM_TOLERANCE_M = 0.002

# Below this angle the RCM demo reclassifies a target as pure axial motion and
# discards its lateral component (rm65_rcm_demo.cpp:829-842).
AXIAL_CLASSIFICATION_RAD = math.radians(0.5)

# How far off parallel the down reference must be before the "below the lesion"
# direction is well defined. sin(angle) below this means the projection leaves
# almost nothing to normalise, so the direction would be numerically arbitrary.
MIN_REFERENCE_SINE = 0.25

_EPS = 1e-9


def normalize_quaternion(q):
    norm = math.sqrt(sum(value * value for value in q))
    if norm < 1e-12:
        raise ValueError("invalid zero quaternion")
    return tuple(value / norm for value in q)


def multiply_quaternions(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def rotate_vector(q, vector):
    x, y, z, w = q
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def align_tool_axis(current_q, desired_axis):
    """Rotate ``current_q`` by the shortest rotation that aims its Z at ``desired_axis``."""
    current_axis = rotate_vector(current_q, (0.0, 0.0, 1.0))
    desired_axis = normalize_vector(desired_axis)
    dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(current_axis, desired_axis))))
    cross = (
        current_axis[1] * desired_axis[2] - current_axis[2] * desired_axis[1],
        current_axis[2] * desired_axis[0] - current_axis[0] * desired_axis[2],
        current_axis[0] * desired_axis[1] - current_axis[1] * desired_axis[0],
    )
    if dot < -0.999999:
        helper = (1.0, 0.0, 0.0) if abs(current_axis[0]) < 0.9 else (0.0, 1.0, 0.0)
        axis = (
            current_axis[1] * helper[2] - current_axis[2] * helper[1],
            current_axis[2] * helper[0] - current_axis[0] * helper[2],
            current_axis[0] * helper[1] - current_axis[1] * helper[0],
        )
        axis_norm = math.sqrt(sum(value * value for value in axis))
        delta = tuple(value / axis_norm for value in axis) + (0.0,)
    else:
        delta = normalize_quaternion((*cross, 1.0 + dot))
    return normalize_quaternion(multiply_quaternions(delta, current_q))


def normalize_vector(vector):
    norm = math.sqrt(sum(value * value for value in vector))
    if norm < _EPS:
        raise ValueError("cannot normalize a zero vector")
    return tuple(value / norm for value in vector)


def subtract(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def scale(vector, factor):
    return tuple(value * factor for value in vector)


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm(vector):
    return math.sqrt(sum(value * value for value in vector))


def distance(a, b):
    return norm(subtract(a, b))


def require_finite(values, label):
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{label} contains a non-finite coordinate")


def tool_axis_from_quaternion(quaternion):
    """Return the tool Z axis: a unit vector pointing from the RCM pivot to the tip."""
    return rotate_vector(normalize_quaternion(quaternion), (0.0, 0.0, 1.0))


def lesion_from_tip(tip_position, tip_axis, depth_m):
    """Return the lesion point ``depth_m`` beyond the marked tip along the tool axis.

    ``tip_axis`` points away from the RCM pivot toward the tip, so moving
    ``+depth_m`` along it goes deeper into the tissue -- which also increases the
    tip radius by exactly ``depth_m``.
    """
    require_finite(tip_position, "tip position")
    if not math.isfinite(depth_m):
        raise ValueError("lesion depth must be finite")
    axis = normalize_vector(tip_axis)
    return add(tip_position, scale(axis, depth_m))


def reference_sine(tip_axis, down_reference=(0.0, 0.0, -1.0)):
    """Return ``sin`` of the angle between the tool axis and the down reference.

    This is how much of the reference survives the projection that defines
    "below", so it measures how well conditioned that direction is.
    """
    axis = normalize_vector(tip_axis)
    reference = normalize_vector(down_reference)
    return math.sqrt(max(0.0, 1.0 - dot(axis, reference) ** 2))


def local_frame(tip_axis, down_reference=(0.0, 0.0, -1.0)):
    """Return ``(u, v)`` completing the right-handed lesion-local frame.

    ``u`` is ``down_reference`` projected perpendicular to the tool axis and
    normalised -- the calibration frame's "below the lesion" direction. ``v`` is
    ``axis x u``, the "beside the lesion" direction. With ``tip_axis`` as the
    "deeper" direction, ``(u, v, axis)`` is right-handed.

    A tool pointing roughly along ``down_reference`` leaves almost nothing after
    the projection, and near-parallel directions make ``u`` numerically
    arbitrary -- which would silently cut on an unintended side. That case is
    refused rather than resolved, because there is no way to guess which side
    "below" means.
    """
    axis = normalize_vector(tip_axis)
    reference = normalize_vector(down_reference)
    projected = subtract(reference, scale(axis, dot(reference, axis)))
    sine = norm(projected)
    if sine < MIN_REFERENCE_SINE:
        raise ValueError(
            f"down_reference is only {math.degrees(math.asin(min(1.0, sine))):.1f} deg "
            f"away from the tool axis, so 'below the lesion' is not well defined. "
            f"Set a down_reference at least {math.degrees(math.asin(MIN_REFERENCE_SINE)):.0f} deg "
            "off the tool axis -- with a near-vertical tool, that means a horizontal "
            "world direction"
        )
    u = normalize_vector(projected)
    return u, cross(axis, u)


def rcm_pose(rcm_point, target_point, current_quaternion, roll_rad=0.0):
    """Return ``(position, quaternion)`` for a tip at ``target_point`` under the RCM constraint.

    The RCM constraint forces the tool axis through the pivot, so the returned
    tip is placed on the ray from ``rcm_point`` through ``target_point``. When
    the target is exactly on that ray the tip lands exactly on the target; a
    laterally offset target is reached by re-aiming, which is why every cut
    point is expressible this way.

    The returned orientation aims the tool Z exactly along the ray. That is
    load-bearing: the demo rebuilds each waypoint from the goal orientation and
    rejects the whole trajectory if the tool axis leaves the ray
    (rm65_rcm_demo.cpp:914-967, 303-340), so an inexact aim here fails later and
    less legibly.
    """
    require_finite(rcm_point, "RCM point")
    require_finite(target_point, "target point")
    radial = subtract(target_point, rcm_point)
    radius = norm(radial)
    if not math.isfinite(radius) or radius < MIN_TOOL_RADIUS_M or radius > MAX_TOOL_RADIUS_M:
        raise ValueError(
            f"target radius {radius:.4f} m is outside the supported range "
            f"[{MIN_TOOL_RADIUS_M}, {MAX_TOOL_RADIUS_M}] m"
        )
    axis = scale(radial, 1.0 / radius)
    orientation = align_tool_axis(normalize_quaternion(current_quaternion), axis)
    if roll_rad:
        if not math.isfinite(roll_rad):
            raise ValueError("roll must be finite")
        half = roll_rad / 2.0
        roll_q = (0.0, 0.0, math.sin(half), math.cos(half))
        orientation = normalize_quaternion(multiply_quaternions(orientation, roll_q))

    aimed = tool_axis_from_quaternion(orientation)
    if norm(subtract(aimed, axis)) > 1e-9:
        raise ValueError("failed to aim the tool axis exactly at the target ray")
    return add(rcm_point, scale(axis, radius)), orientation


def slerp_axis(start_axis, goal_axis, fraction):
    """Interpolate between two unit vectors along the shorter great circle."""
    a = normalize_vector(start_axis)
    b = normalize_vector(goal_axis)
    dot_value = max(-1.0, min(1.0, dot(a, b)))
    angle = math.acos(dot_value)
    if angle < _EPS:
        return b
    sine = math.sin(angle)
    if sine < _EPS:
        # Nearly antiparallel; the path is ambiguous, so fall back to the goal.
        return b
    start_weight = math.sin((1.0 - fraction) * angle) / sine
    goal_weight = math.sin(fraction * angle) / sine
    blended = add(scale(a, start_weight), scale(b, goal_weight))
    return normalize_vector(blended)


def step_toward(current_axis, goal_axis, max_angle_rad):
    """Return the axis ``max_angle_rad`` from ``current_axis`` toward ``goal_axis``.

    Stops at the goal when it is nearer than that, so the caller can use this
    unconditionally as a "move at most this far in one command" step.
    """
    if max_angle_rad <= 0.0:
        raise ValueError("step angle must be positive")
    a = normalize_vector(current_axis)
    b = normalize_vector(goal_axis)
    angle = math.acos(max(-1.0, min(1.0, dot(a, b))))
    if angle <= max_angle_rad or angle < _EPS:
        return b
    return slerp_axis(a, b, max_angle_rad / angle)


def clamp_toward(value, goal, max_step):
    """Move ``value`` at most ``max_step`` toward ``goal``."""
    if max_step <= 0.0:
        raise ValueError("step size must be positive")
    delta = goal - value
    if abs(delta) <= max_step:
        return goal
    return value + math.copysign(max_step, delta)


def point_segment_distance(point, start, end):
    """Distance from ``point`` to the segment ``start``-``end``."""
    segment = subtract(end, start)
    length_squared = dot(segment, segment)
    if length_squared < _EPS:
        return distance(point, start)
    offset = subtract(point, start)
    fraction = max(0.0, min(1.0, dot(offset, segment) / length_squared))
    return distance(point, add(start, scale(segment, fraction)))


def segment_segment_distance(a_start, a_end, b_start, b_end):
    """Shortest distance between two line segments.

    Used to compare two instrument shafts, which is the check a point-to-shaft
    distance cannot make: two long tools can cross far from either tip.

    The interior minimum is solved in closed form and then combined with the
    four endpoint-to-segment distances. The endpoints are needed because the
    closed form is only valid in the interior -- when the minimum is at an end
    of either segment (parallel or near-parallel shafts, the common case for two
    instruments), the clamped interior solution is not the optimum.
    """
    for point in (a_start, a_end, b_start, b_end):
        require_finite(point, "segment endpoint")
    u = subtract(a_end, a_start)
    v = subtract(b_end, b_start)
    w = subtract(a_start, b_start)
    a = dot(u, u)
    b = dot(u, v)
    c = dot(v, v)
    d = dot(u, w)
    e = dot(v, w)
    denominator = a * c - b * b

    candidates = [
        point_segment_distance(b_start, a_start, a_end),
        point_segment_distance(b_end, a_start, a_end),
        point_segment_distance(a_start, b_start, b_end),
        point_segment_distance(a_end, b_start, b_end),
    ]
    if denominator > _EPS and a > _EPS and c > _EPS:
        s = max(0.0, min(1.0, (b * e - c * d) / denominator))
        t = max(0.0, min(1.0, (a * e - b * d) / denominator))
        candidates.append(distance(add(a_start, scale(u, s)), add(b_start, scale(v, t))))
    return min(candidates)


def segment_outside_sphere(start, end, centre, radius):
    """Return the parts of a segment that lie at least ``radius`` from ``centre``.

    Returns a list of zero, one or two ``(start, end)`` sub-segments. This is for
    comparing two instrument shafts while ignoring the pocket around the point
    they are both working at: near the operative point they are supposed to
    converge, so only the shafts *away* from it can meaningfully collide.
    """
    for point in (start, end, centre):
        require_finite(point, "segment_outside_sphere argument")
    direction = subtract(end, start)
    offset = subtract(start, centre)
    a = dot(direction, direction)
    if a <= _EPS:
        # A degenerate segment is either wholly in or wholly out.
        return [] if norm(offset) < radius else [(start, end)]
    b = 2.0 * dot(offset, direction)
    c = dot(offset, offset) - radius * radius
    discriminant = b * b - 4.0 * a * c
    if discriminant <= 0.0:
        # No real roots: the whole segment stays on one side of the sphere. c > 0
        # means it never enters, so all of it counts.
        return [(start, end)] if c > 0.0 else []
    root = math.sqrt(discriminant)
    enter = min((-b - root) / (2.0 * a), (-b + root) / (2.0 * a))
    leave = max((-b - root) / (2.0 * a), (-b + root) / (2.0 * a))
    # Outside means [0, enter] and [leave, 1], clamped to the segment. The two
    # clamps are mutually exclusive: enter > 1 skips the second piece, leave < 0
    # skips the first.
    pieces = []
    if enter > 0.0:
        pieces.append((start, add(start, scale(direction, min(enter, 1.0)))))
    if leave < 1.0:
        pieces.append((add(start, scale(direction, max(leave, 0.0))), end))
    return pieces


def split_waypoints(
    start_axis,
    start_radius,
    goal_axis,
    goal_radius,
    max_angle_rad,
    max_radius_step_m,
):
    """Split one large RCM motion into steps the demo will accept.

    The RCM demo rejects a target that tilts more than ``max_rcm_rotation_deg``
    in one command rather than clamping it (rm65_rcm_demo.cpp:853-858), so a
    scripted caller has to walk there itself. Interpolating the axis on the
    sphere and the radius linearly, then taking ``ceil`` of each ratio, makes
    every consecutive pair within both limits by construction.

    Returns a list of ``(axis, radius)`` ending exactly at the goal.
    """
    if max_angle_rad <= 0.0 or max_radius_step_m <= 0.0:
        raise ValueError("waypoint step limits must be positive")
    a = normalize_vector(start_axis)
    b = normalize_vector(goal_axis)
    if not math.isfinite(start_radius) or not math.isfinite(goal_radius):
        raise ValueError("radius must be finite")
    if start_radius <= 0.0 or goal_radius <= 0.0:
        raise ValueError("radius must be positive")

    angle = math.acos(max(-1.0, min(1.0, dot(a, b))))
    radius_delta = abs(goal_radius - start_radius)
    steps = max(
        1,
        math.ceil(angle / max_angle_rad - 1e-9),
        math.ceil(radius_delta / max_radius_step_m - 1e-9),
    )
    return [
        (
            slerp_axis(a, b, index / steps),
            start_radius + (goal_radius - start_radius) * (index / steps),
        )
        for index in range(1, steps + 1)
    ]
