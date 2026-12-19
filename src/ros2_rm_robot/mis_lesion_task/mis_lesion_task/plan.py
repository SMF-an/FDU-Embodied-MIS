"""Lesion target documents, task configuration, and cut-point planning.

No ROS import: this module turns the calibration JSON plus the YAML config into
the concrete list of world points the run program will visit, which is what the
dry run prints for review.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field

from . import geometry

PACKAGE_NAME = "mis_lesion_task"
LESION_FORMAT = "mis_lesion_target_v1"
CONFIG_FILENAME = "lesion_task.yaml"
TARGET_FILENAME = "lesion_target.json"
PLANNING_FRAME = "world"

# Two laparoscopic ports sit a few centimetres apart. Anything much beyond this
# means the two arms' planning frames are not the same physical frame.

AXES = ("x", "y", "z")


@dataclass(frozen=True)
class CutConfig:
    """Where the scissors cut, in the lesion-local frame.

    ``u`` is the "below the lesion" direction, ``v`` the "beside" direction and
    the tool axis is "deeper", all fixed by the left arm's pose at calibration.

    The magnitudes are set by instrument clearance, not by surgical preference.
    The cut point's distance from the left tool's axis is
    ``hypot(first_offset_u_m, v)``, and that distance is what keeps the scissors
    off the grasper -- measured clearance comes out close to it. Both tools are
    10 mm across (rm_65.urdf.xacro:542-568), so an offset of 5 mm puts them
    inside each other. Hence 15 mm on the first cut.
    """

    first_offset_u_m: float = 0.015
    depth_step_m: float = 0.005
    depth_levels: int = 2
    # One-sided on purpose. A symmetric (x, -x) list puts half the cuts on the
    # far side of the left tool from the right arm's port, and reaching them
    # sweeps the scissors' shaft back across the grasper's -- which is why an
    # asymmetric list is the only one that clears. See the note in
    # config/lesion_task.yaml: keep these pointing at the right arm's side.
    lateral_offsets_v_m: tuple = (0.0, 0.010)
    roll_deg: float = 0.0

    def validate(self) -> None:
        for name in ("first_offset_u_m", "depth_step_m", "roll_deg"):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"cut.{name} must be a finite number")
        if not isinstance(self.depth_levels, int) or self.depth_levels < 1:
            raise ValueError("cut.depth_levels must be a positive integer")
        if not self.lateral_offsets_v_m:
            raise ValueError("cut.lateral_offsets_v_m must list at least one offset")
        if not all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in self.lateral_offsets_v_m
        ):
            raise ValueError("cut.lateral_offsets_v_m must contain finite numbers")

    def cut_count(self) -> int:
        return self.depth_levels * len(self.lateral_offsets_v_m)


@dataclass(frozen=True)
class ArmFrame:
    """Pose of the left arm's planning frame expressed in the right arm's frame."""

    translation_m: tuple = (0.0, 0.0, 0.0)
    quaternion_xyzw: tuple = (0.0, 0.0, 0.0, 1.0)

    def is_identity(self) -> bool:
        return self.translation_m == (0.0, 0.0, 0.0) and self.quaternion_xyzw == (
            0.0,
            0.0,
            0.0,
            1.0,
        )

    def transform(self, point) -> tuple:
        """Map a point from the left arm's frame into the right arm's frame."""
        if self.is_identity():
            return tuple(point)
        q = geometry.normalize_quaternion(self.quaternion_xyzw)
        return geometry.add(self.translation_m, geometry.rotate_vector(q, point))

    def validate(self) -> None:
        if len(self.translation_m) != 3 or not all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in self.translation_m
        ):
            raise ValueError("left_frame_in_right_frame.translation_m must be three finite numbers")
        if len(self.quaternion_xyzw) != 4 or not all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in self.quaternion_xyzw
        ):
            raise ValueError(
                "left_frame_in_right_frame.quaternion_xyzw must be four finite numbers"
            )
        geometry.normalize_quaternion(self.quaternion_xyzw)


@dataclass(frozen=True)
class TaskConfig:
    approach_offset_m: float = 0.020
    lesion_depth_m: float = 0.005
    tool_offset_m: float = 0.0
    retract_distance_m: float = 0.030
    release_extra_m: float = 0.030
    # Between the last cut and the left arm's retreat the right tool has to leave
    # the corridor the left tool will pull out through; this is how far back it
    # goes along its own ray first.
    park_offset_m: float = 0.060
    position_tolerance_m: float = 0.002
    rcm_consistency_tolerance_m: float = 0.002
    # The demo only rejects a tip radius above 1.0 m, which is far past anything
    # the hardware can do: the instrument is a 492 mm cylinder
    # (rm_65.urdf.xacro:542-568), so a radius beyond that is uninsertable. This
    # is the check that catches points computed in the wrong frame, which
    # otherwise only surface as a mysterious refused target.
    max_insertion_m: float = 0.35
    # The SCS215 gripper has no completion feedback: set_grip only writes a
    # target and returns (dual_server.py:90-115). At the configured speed these
    # are the travel times, and without waiting the next command lands mid-stroke
    # -- for the scissors that means the blade never reaches the tissue.
    gripper_settle_sec: float = 2.5
    blade_settle_sec: float = 5.0
    # Sphere around the lesion inside which the two tools are expected to
    # converge (see shaft_clearance). Both instruments are 10 mm across
    # (rm_65.urdf.xacro:542-568), so this has to be wider than the tool radius
    # or the check flags the working pocket itself. 15 mm leaves 5 mm of shaft
    # outside on each side.
    working_zone_m: float = 0.015
    # Outside that pocket the two shafts must stay this far apart. Both tools
    # are 10 mm across, so anything below ~12 mm centre-to-centre means the
    # metal can touch; 15 mm is the plan's own figure and leaves a margin.
    min_arm_clearance_m: float = 0.015
    # With a near-vertical tool, a world-vertical reference degenerates, so the
    # default is horizontal. Which horizontal direction means "below" depends on
    # the setup; see the note in config/lesion_task.yaml.
    down_reference: tuple = (0.0, -1.0, 0.0)
    left_frame_in_right_frame: ArmFrame = field(default_factory=ArmFrame)
    cut: CutConfig = field(default_factory=CutConfig)

    def validate(self) -> None:
        non_negative = (
            "tool_offset_m",
            "position_tolerance_m",
            "rcm_consistency_tolerance_m",
            "min_arm_clearance_m",
            "working_zone_m",
            "gripper_settle_sec",
            "blade_settle_sec",
        )
        positive = (
            "approach_offset_m",
            "retract_distance_m",
            "release_extra_m",
            "park_offset_m",
            "max_insertion_m",
        )
        for name in non_negative:
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be a finite non-negative number")
        for name in positive:
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be a finite positive number")
        if self.position_tolerance_m <= 0.0:
            raise ValueError("position_tolerance_m must be positive")
        if len(self.down_reference) != 3 or not all(
            isinstance(value, (int, float)) and math.isfinite(value)
            for value in self.down_reference
        ):
            raise ValueError("down_reference must be three finite numbers")
        if geometry.norm(self.down_reference) < 1e-9:
            raise ValueError("down_reference must not be a zero vector")
        if not isinstance(self.left_frame_in_right_frame, ArmFrame):
            raise ValueError("left_frame_in_right_frame must be an ArmFrame")
        self.left_frame_in_right_frame.validate()
        self.cut.validate()


@dataclass(frozen=True)
class LesionTarget:
    frame_id: str
    depth_from_tip_m: float
    tip_position: tuple
    tip_quaternion: tuple
    tool_axis: tuple
    lesion_position: tuple
    rcm_at_calibration: dict


def _vector(document, key, label):
    value = document.get(key)
    if not isinstance(value, dict):
        raise ValueError(f"{label} must be an object")
    try:
        components = tuple(float(value[axis]) for axis in AXES)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"{label} must have finite x/y/z") from error
    geometry.require_finite(components, label)
    return components


def lesion_target_from_document(document) -> LesionTarget:
    if not isinstance(document, dict):
        raise ValueError("lesion target file must contain a JSON object")
    if document.get("format") != LESION_FORMAT:
        raise ValueError(
            f"unsupported lesion target format: {document.get('format')!r}; "
            f"expected {LESION_FORMAT!r}"
        )
    frame_id = document.get("frame_id")
    if frame_id != PLANNING_FRAME:
        raise ValueError(
            f"lesion target frame_id is {frame_id!r}; this project requires {PLANNING_FRAME!r}"
        )
    depth = document.get("depth_from_tip_m")
    if not isinstance(depth, (int, float)) or not math.isfinite(depth):
        raise ValueError("depth_from_tip_m must be a finite number")

    tip_position = _vector(document, "tip_position", "tip_position")
    lesion_position = _vector(document, "lesion_position", "lesion_position")
    tool_axis = _vector(document, "tool_axis", "tool_axis")
    tool_axis = geometry.normalize_vector(tool_axis)
    quaternion_document = document.get("tip_quaternion")
    if not isinstance(quaternion_document, dict):
        raise ValueError("tip_quaternion must be an object")
    try:
        quaternion = geometry.normalize_quaternion(
            tuple(float(quaternion_document[key]) for key in ("x", "y", "z", "w"))
        )
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("tip_quaternion must have finite x/y/z/w") from error

    rcm_document = document.get("rcm_at_calibration") or {}
    rcm_at_calibration = {}
    for side in ("left", "right"):
        entry = rcm_document.get(side)
        if isinstance(entry, dict):
            rcm_at_calibration[side] = _vector(
                rcm_document, side, f"rcm_at_calibration.{side}"
            )

    # Recompute the lesion point rather than trusting the stored copy, so a
    # hand-edited file cannot silently disagree with its own depth and axis.
    expected = geometry.lesion_from_tip(tip_position, tool_axis, depth)
    if geometry.distance(expected, lesion_position) > 1e-6:
        raise ValueError(
            "lesion_position does not match tip_position + depth_from_tip_m * tool_axis"
        )
    return LesionTarget(
        frame_id=frame_id,
        depth_from_tip_m=float(depth),
        tip_position=tip_position,
        tip_quaternion=quaternion,
        tool_axis=tool_axis,
        lesion_position=lesion_position,
        rcm_at_calibration=rcm_at_calibration,
    )


def load_lesion_target(path: str) -> LesionTarget:
    with open(os.path.abspath(os.path.expanduser(path)), "r", encoding="utf-8") as stream:
        return lesion_target_from_document(json.load(stream))


def write_lesion_target(path: str, target: LesionTarget) -> None:
    """Write the calibration result atomically so a crash cannot truncate it."""
    document = {
        "format": LESION_FORMAT,
        "units": "meters",
        "frame_id": target.frame_id,
        "depth_from_tip_m": target.depth_from_tip_m,
        "tip_position": dict(zip(AXES, target.tip_position)),
        "tip_quaternion": dict(zip(("x", "y", "z", "w"), target.tip_quaternion)),
        "tool_axis": dict(zip(AXES, target.tool_axis)),
        "lesion_position": dict(zip(AXES, target.lesion_position)),
        "rcm_at_calibration": {
            side: dict(zip(AXES, point))
            for side, point in target.rcm_at_calibration.items()
        },
    }
    absolute = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(absolute) or ".", mode=0o700, exist_ok=True)
    temporary = absolute + ".tmp"
    with open(temporary, "w", encoding="utf-8") as stream:
        json.dump(document, stream, ensure_ascii=False, indent=2)
    os.replace(temporary, absolute)


def task_config_from_document(document) -> TaskConfig:
    if not isinstance(document, dict):
        raise ValueError("config file must contain a YAML mapping")
    cut_document = document.get("cut") or {}
    if not isinstance(cut_document, dict):
        raise ValueError("cut must be a mapping")
    lateral = cut_document.get("lateral_offsets_v_m", CutConfig.lateral_offsets_v_m)
    if not isinstance(lateral, (list, tuple)):
        raise ValueError("cut.lateral_offsets_v_m must be a list")

    nested = {"cut", "left_frame_in_right_frame"}
    known = set(TaskConfig.__dataclass_fields__) - nested
    unknown = set(document) - known - nested
    if unknown:
        raise ValueError(f"unknown config keys: {sorted(unknown)}")
    values = {key: document[key] for key in document if key in known}
    if "down_reference" in values:
        reference = values["down_reference"]
        if not isinstance(reference, (list, tuple)):
            raise ValueError("down_reference must be a list")
        values["down_reference"] = tuple(float(value) for value in reference)

    frame_document = document.get("left_frame_in_right_frame")
    if frame_document is not None:
        if not isinstance(frame_document, dict):
            raise ValueError("left_frame_in_right_frame must be a mapping")
        frame_known = set(ArmFrame.__dataclass_fields__)
        frame_unknown = set(frame_document) - frame_known
        if frame_unknown:
            raise ValueError(
                f"unknown left_frame_in_right_frame keys: {sorted(frame_unknown)}"
            )
        frame_values = {}
        for key in frame_known:
            if key not in frame_document:
                continue
            sequence = frame_document[key]
            if not isinstance(sequence, (list, tuple)):
                raise ValueError(f"left_frame_in_right_frame.{key} must be a list")
            frame_values[key] = tuple(float(value) for value in sequence)
        values["left_frame_in_right_frame"] = ArmFrame(**frame_values)

    cut_known = set(CutConfig.__dataclass_fields__)
    cut_unknown = set(cut_document) - cut_known
    if cut_unknown:
        raise ValueError(f"unknown cut config keys: {sorted(cut_unknown)}")
    cut_values = {key: cut_document[key] for key in cut_document if key in cut_known}
    cut_values["lateral_offsets_v_m"] = tuple(float(value) for value in lateral)
    if "depth_levels" in cut_values:
        cut_values["depth_levels"] = int(cut_values["depth_levels"])

    config = TaskConfig(**values, cut=CutConfig(**cut_values))
    config.validate()
    return config


def load_task_config(path: str) -> TaskConfig:
    import yaml

    with open(os.path.abspath(os.path.expanduser(path)), "r", encoding="utf-8") as stream:
        return task_config_from_document(yaml.safe_load(stream))


def workspace_root() -> str:
    """Return the colcon workspace root, for locating ``data/calibration``.

    ``rcm_calibrate.py`` defaults to a working-directory-relative path instead
    (rcm_calibrate.py:211), so the two conventions agree only when run from the
    workspace root. Deriving it from the installed share directory makes both
    programs agree wherever they are started from.
    """
    from ament_index_python.packages import get_package_share_directory

    share = get_package_share_directory(PACKAGE_NAME)
    return os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(share))))


def default_target_path() -> str:
    return os.path.join(workspace_root(), "data", "calibration", TARGET_FILENAME)


def default_config_path() -> str:
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(get_package_share_directory(PACKAGE_NAME), "config", CONFIG_FILENAME)


def local_frame(target: LesionTarget, down_reference) -> tuple:
    return geometry.local_frame(target.tool_axis, down_reference)


def cut_points(target: LesionTarget, config: TaskConfig) -> list:
    """Return the cut points in execution order (depth level outer, lateral inner).

    Every point is ``lesion + first_offset_u*u + i*depth_step*axis + v_offset*v``:
    the first level sits in the lesion plane offset toward "below", each further
    level goes deeper along the marked tool axis, and the lateral offsets fan out
    "beside" the lesion within a level.
    """
    u, v = local_frame(target, config.down_reference)
    lesion = target.lesion_position
    axis = target.tool_axis
    points = []
    for depth_index in range(config.cut.depth_levels):
        for lateral_offset in config.cut.lateral_offsets_v_m:
            point = geometry.add(
                lesion,
                geometry.scale(u, config.cut.first_offset_u_m),
            )
            point = geometry.add(point, geometry.scale(axis, depth_index * config.cut.depth_step_m))
            point = geometry.add(point, geometry.scale(v, lateral_offset))
            points.append(point)
    return points




def retract_point(target_point, rcm_point, offset_m):
    """Return the point ``offset_m`` back along the ray from ``rcm_point`` to the target.

    Backing up along that ray keeps the tool aimed the same way, so the retract
    move is pure insertion and needs no tilt. The ray must be the one belonging
    to the arm that will move: an offset taken along the other arm's axis would
    leave the target off this arm's ray.
    """
    if offset_m < 0.0:
        raise ValueError("retract offset must not be negative")
    radial = geometry.subtract(target_point, rcm_point)
    radius = geometry.norm(radial)
    if radius <= geometry.MIN_TOOL_RADIUS_M:
        raise ValueError(
            f"target is only {radius:.4f} m from the RCM point; "
            "cannot place a retract point outside the minimum radius"
        )
    axis = geometry.scale(radial, 1.0 / radius)
    reduced = radius - offset_m
    if reduced < geometry.MIN_TOOL_RADIUS_M:
        raise ValueError(
            f"retract offset {offset_m:.4f} m would put the tip at radius "
            f"{reduced:.4f} m, inside the minimum {geometry.MIN_TOOL_RADIUS_M} m"
        )
    return geometry.add(rcm_point, geometry.scale(axis, reduced))


def shift_along_axis(point, axis, distance_m):
    return geometry.add(point, geometry.scale(geometry.normalize_vector(axis), distance_m))


def lesion_point(target: LesionTarget, config: TaskConfig) -> tuple:
    """The point the left tip is commanded to when grasping.

    ``tool_offset_m`` compensates for the grasp point sitting off the tip along
    the tool axis; it is zero because the reported tip is taken to be the grasp
    point.
    """
    if config.tool_offset_m == 0.0:
        return target.lesion_position
    return shift_along_axis(target.lesion_position, target.tool_axis, config.tool_offset_m)


def left_shaft(target: LesionTarget, rcm_left) -> tuple:
    """The left instrument's shaft: from its pivot through the grasped lesion.

    The far end is taken a little past the lesion so the segment covers the
    grasper jaws holding it.
    """
    end = geometry.add(target.lesion_position, geometry.scale(target.tool_axis, 0.01))
    return rcm_left, end


def shaft_clearance(target: LesionTarget, config: TaskConfig, rcm_points: dict, cut_point) -> float:
    """Shortest distance between the two instrument shafts, in metres.

    Segment-to-segment rather than point-to-shaft: two long tools can cross far
    from either tip, and only the full segment comparison catches that. The left
    shaft is re-expressed in the right arm's frame first, because that is the
    frame the right pivot is in.

    The working volume around the lesion is excluded from both shafts. Both
    tools converge there by design -- the left grasper is holding the lesion and
    the right blade is cutting a few mm from it -- so the distance between them
    inside that pocket is the surgery, not a fault. Only the shafts outside it
    can collide in a way worth refusing over.

    Returns ``inf`` when neither shaft has any length outside the working volume,
    which means there is nothing left to collide.
    """
    rcm_left = rcm_points.get("left")
    rcm_right = rcm_points.get("right")
    if rcm_left is None or rcm_right is None:
        return float("nan")
    frame = config.left_frame_in_right_frame
    lesion = frame.transform(target.lesion_position)
    left_start, left_end = left_shaft(target, rcm_left)
    left_pieces = geometry.segment_outside_sphere(
        frame.transform(left_start), frame.transform(left_end), lesion, config.working_zone_m
    )
    right_pieces = geometry.segment_outside_sphere(
        rcm_right, cut_point, lesion, config.working_zone_m
    )
    if not left_pieces or not right_pieces:
        return float("inf")
    return min(
        geometry.segment_segment_distance(a_start, a_end, b_start, b_end)
        for a_start, a_end in left_pieces
        for b_start, b_end in right_pieces
    )


def clearance_violations(
    target: LesionTarget,
    config: TaskConfig,
    rcm_points: dict,
) -> list:
    """Return descriptions of every cut where the two shafts come too close.

    This is a static check on the planned geometry, and it is the only collision
    check in the system -- the RCM demo plans each arm without the other in its
    scene, so a real collision is not detected anywhere else.
    """
    if rcm_points.get("left") is None or rcm_points.get("right") is None:
        return []
    frame = config.left_frame_in_right_frame
    problems = []
    for index, point in enumerate(cut_points(target, config)):
        point_right = frame.transform(point)
        gap = shaft_clearance(target, config, rcm_points, point_right)
        if gap < config.min_arm_clearance_m:
            problems.append(
                f"cut {index + 1}: 两条器械杆最近只相距 {gap * 1000.0:.1f} mm，"
                f"低于 {config.min_arm_clearance_m * 1000.0:.1f} mm 的下限"
            )
    return problems


@dataclass(frozen=True)
class Waypoint:
    """One commanded tip position, already expressed in the moving arm's frame."""

    label: str
    side: str
    point: tuple
    radius_m: float


def task_waypoints(target: LesionTarget, config: TaskConfig, rcm_points: dict) -> list:
    """Return every commanded tip position, in execution order.

    This is the single definition of the script: the dry run prints it and the
    executor walks it, so the table a human approves is the motion that runs.
    Gripper actions and dwells are interleaved between these moves by the
    executor and so are not part of this list.

    Left-arm points are in the left arm's planning frame, right-arm points are in
    the right arm's, related by ``left_frame_in_right_frame``.
    """
    rcm_left = rcm_points["left"]
    rcm_right = rcm_points["right"]
    frame = config.left_frame_in_right_frame
    grasp = lesion_point(target, config)
    cuts = cut_points(target, config)

    moves = [
        ("left approach", "left", retract_point(grasp, rcm_left, config.approach_offset_m)),
        ("left grasp", "left", grasp),
    ]
    for index, point in enumerate(cuts):
        moves.append(
            (
                f"cut {index + 1} approach",
                "right",
                frame.transform(retract_point(point, rcm_right, config.approach_offset_m)),
            )
        )
        moves.append((f"cut {index + 1}", "right", frame.transform(point)))
    moves.extend(
        [
            (
                "right park",
                "right",
                frame.transform(retract_point(cuts[-1], rcm_right, config.park_offset_m)),
            ),
            (
                "left retract",
                "left",
                retract_point(grasp, rcm_left, config.retract_distance_m),
            ),
            (
                "left release",
                "left",
                retract_point(
                    grasp, rcm_left, config.retract_distance_m + config.release_extra_m
                ),
            ),
        ]
    )
    return [
        Waypoint(
            label,
            side,
            point,
            geometry.distance(point, rcm_points[side]),
        )
        for label, side, point in moves
    ]


@dataclass(frozen=True)
class TaskStep:
    """One line of the script: either move an arm or drive a gripper."""

    label: str
    action: str  # "move" | "gripper"
    side: str
    # A world point for "move", or "open"/"close" for "gripper".
    value: object
    settle_sec: float = 0.0
    roll_rad: float = 0.0

    def describe(self) -> str:
        if self.action == "move":
            x, y, z = self.value
            return f"{self.label:<22} {self.side:<5} → ({x:+.4f}, {y:+.4f}, {z:+.4f})"
        return f"{self.label:<22} {self.side:<5} {self.value}"


def build_steps(target: LesionTarget, config: TaskConfig, rcm_points: dict) -> list:
    """Interleave the gripper actions with the moves from ``task_waypoints``.

    The gripper is opened at the approach point and closed only after advancing
    onto the target, so the jaws never close on tissue on the way in.
    """
    by_label = {
        waypoint.label: waypoint
        for waypoint in task_waypoints(target, config, rcm_points)
    }
    roll_rad = math.radians(config.cut.roll_deg)
    settle = config.gripper_settle_sec

    def move(label):
        waypoint = by_label[label]
        return TaskStep(label, "move", waypoint.side, waypoint.point)

    steps = [
        move("left approach"),
        TaskStep("左臂张开", "gripper", "left", "open", settle_sec=settle),
        move("left grasp"),
        TaskStep("左臂闭合夹住病灶", "gripper", "left", "close", settle_sec=settle),
    ]
    for index in range(len(cut_points(target, config))):
        steps.extend(
            [
                move(f"cut {index + 1} approach"),
                TaskStep(f"第 {index + 1} 刀张开", "gripper", "right", "open",
                         settle_sec=settle),
                move(f"cut {index + 1}"),
                TaskStep(f"第 {index + 1} 刀剪断", "gripper", "right", "close",
                         settle_sec=config.blade_settle_sec, roll_rad=roll_rad),
                TaskStep(f"第 {index + 1} 刀松开", "gripper", "right", "open",
                         settle_sec=settle),
                # Back to the approach point before sliding sideways, so the next
                # cut is a separate approach rather than a sweep through tissue.
                move(f"cut {index + 1} approach"),
            ]
        )
    steps.extend(
        [
            move("right park"),
            move("left retract"),
            move("left release"),
            TaskStep("左臂松开病灶", "gripper", "left", "open", settle_sec=settle),
        ]
    )
    return steps


def radius_report(target: LesionTarget, config: TaskConfig, rcm_points: dict) -> list:
    """Return ``(label, point, side, radius, clearance)`` rows for the dry-run table.

    Clearance is ``None`` for every waypoint that is not a cut, since the two
    shafts are only ever compared at the cut points.
    """
    # "cut N" is the only label that names a cut; "cut N approach" is a
    # different waypoint and gets no clearance figure.
    cuts = {
        f"cut {index + 1}": point for index, point in enumerate(cut_points(target, config))
    }
    frame = config.left_frame_in_right_frame
    rows = []
    for waypoint in task_waypoints(target, config, rcm_points):
        point = cuts.get(waypoint.label)
        clearance = (
            None
            if point is None
            else shaft_clearance(target, config, rcm_points, frame.transform(point))
        )
        rows.append(
            (waypoint.label, waypoint.point, waypoint.side, waypoint.radius_m, clearance)
        )
    return rows


def waypoint_problems(target: LesionTarget, config: TaskConfig, rcm_points: dict) -> list:
    """Return every reason the planned script should not run, as readable strings.

    Covers what would otherwise surface only as a refused target part-way
    through the run: a waypoint too close to or too far from the pivot, and the
    two shafts passing too close.
    """
    problems = []
    for waypoint in task_waypoints(target, config, rcm_points):
        if waypoint.radius_m < geometry.MIN_TOOL_RADIUS_M:
            problems.append(
                f"{waypoint.label}: 半径 {waypoint.radius_m * 1000.0:.1f} mm 小于下限 "
                f"{geometry.MIN_TOOL_RADIUS_M * 1000.0:.0f} mm"
            )
        elif waypoint.radius_m > config.max_insertion_m:
            problems.append(
                f"{waypoint.label}: 需要从该臂 RCM 点插入 {waypoint.radius_m * 1000.0:.0f} mm，"
                f"超过 max_insertion_m={config.max_insertion_m * 1000.0:.0f} mm。"
                "器械总长只有 492 mm，插不了这么深——这个目标点算错了。"
                "病灶点和 RCM 点都是标定出来的，先确认两者用的是同一次标定的结果"
            )
    problems.extend(clearance_violations(target, config, rcm_points))
    return problems
