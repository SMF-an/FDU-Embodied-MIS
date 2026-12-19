#!/usr/bin/env python3
"""End-to-end check of synchronized recording, against a live ROS graph.

The real node runs unmodified apart from two substitutions that keep hardware out
of reach: the gripper controllers are stubbed (the real ones open a serial port)
and both web_target publishers are destroyed and replaced by recorders, so nothing
this test does can command a robot on any DDS domain. The domain is still forced
to 77 because the node subscribes to hardcoded arm topics, and on the default
domain those names belong to a running robot.

Needs neither colcon nor a sourced workspace for this package, but rclpy must be
importable. Run it with the system interpreter:

    /usr/bin/python3 test/test_session_integration.py
"""

import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

# Set before rclpy is imported: this node's topic names exist on the real robot.
os.environ["ROS_DOMAIN_ID"] = "77"
os.environ["ROS_LOCALHOST_ONLY"] = "1"

PACKAGE_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_DIR))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PointStamped, PoseStamped  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (  # noqa: E402
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import Image, JointState  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

from rm_rcm_web_teleop import dual_server  # noqa: E402
from rm_rcm_web_teleop.dual_server import DualRcmWebTeleop, make_handler  # noqa: E402
from rm_rcm_web_teleop.session_recorder import (  # noqa: E402
    FRAMES_CSV_NAME,
    FRAME_DIR_NAME,
    MANIFEST_NAME,
    TRAJECTORY_NAME,
    VIDEO_NAME,
    find_ffmpeg,
    probe_packet_pts,
    read_frames_csv,
)

CAMERA_TOPIC = "/session_test/color/image_raw"
TIP = (0.10, 0.0, 0.0)
# The tip sits 50 mm along +Z from the RCM point, so the tool axis passes exactly
# through it: the RCM checks inside jog() are satisfied and tilting is allowed.
RCM_POINT = (0.10, 0.0, -0.05)
# Just above the 1/15 s camera encode throttle, so nearly every frame is recorded.
PUBLISH_PERIOD_SEC = 0.08
# The recorder's frame PTS sit on a 1/25 s grid; see session_recorder.
PTS_TOLERANCE_SEC = 1.0 / 50.0 + 1e-4


class StubServoController:
    """Stands in for the SCS215 driver, which would open a serial port."""

    def __init__(self, _settings):
        self.connected = False
        self.message = "stub"

    def set_grip(self, _action):
        return False, "stub"

    def close(self):
        pass


class RecordingPublisher:
    """Collects what the node would have commanded."""

    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeRobot(Node):
    """Publishes the arm state and the camera the web node subscribes to."""

    def __init__(self, camera_topic):
        super().__init__("session_test_fake_robot")
        self.images = 0
        self._image_pub = self.create_publisher(
            Image, camera_topic, qos_profile_sensor_data
        )
        self._pose_pubs = {}
        self._joint_pubs = {}
        self._rcm_pubs = {}
        self._busy_pubs = {}
        for side in ("left", "right"):
            root = f"/{side}_arm/rcm_demo"
            self._pose_pubs[side] = self.create_publisher(
                PoseStamped, f"{root}/current_tool_pose", 10
            )
            self._rcm_pubs[side] = self.create_publisher(
                PointStamped, f"{root}/rcm_point", 10
            )
            # The node latches this one, so a volatile publisher would be silently
            # dropped and every command would run into the 3 s staleness timeout.
            self._busy_pubs[side] = self.create_publisher(
                Bool,
                f"{root}/motion_busy",
                QoSProfile(
                    depth=1,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE,
                ),
            )
            self._joint_pubs[side] = self.create_publisher(
                JointState, f"/{side}_arm/joint_states", 10
            )

    def publish_state(self):
        stamp = self.get_clock().now().to_msg()
        joints = JointState()
        joints.name = [f"joint{index}" for index in range(1, 7)]
        joints.position = [0.0] * 6
        for side in ("left", "right"):
            pose = PoseStamped()
            pose.header.frame_id = "world"
            pose.header.stamp = stamp
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = TIP
            pose.pose.orientation.w = 1.0
            self._pose_pubs[side].publish(pose)

            rcm = PointStamped()
            rcm.header = pose.header
            rcm.point.x, rcm.point.y, rcm.point.z = RCM_POINT
            self._rcm_pubs[side].publish(rcm)

            joints.header = pose.header
            self._joint_pubs[side].publish(joints)

    def publish_image(self):
        self.images += 1
        image = Image()
        image.header.stamp = self.get_clock().now().to_msg()
        image.height, image.width = 48, 64
        image.encoding = "bgr8"
        image.step = image.width * 3
        canvas = np.zeros((image.height, image.width, 3), np.uint8)
        # A colour that changes every frame, so a frozen picture would be visible.
        canvas[:, :] = (self.images % 251, (self.images * 7) % 251, 40)
        image.data = canvas.tobytes()
        self._image_pub.publish(image)

    def publish_busy(self, side, value):
        message = Bool()
        message.data = bool(value)
        self._busy_pubs[side].publish(message)


class SessionIntegrationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = PACKAGE_DIR / "config" / "scs215.yaml"
        if not config.exists():
            raise unittest.SkipTest(f"missing {config}")
        # Read the page and the servo config from the source tree, so the test
        # exercises the working copy rather than whatever is installed.
        dual_server.get_package_share_directory = lambda _name: str(PACKAGE_DIR)
        cls.workdir = tempfile.mkdtemp(prefix="session_it_")
        rclpy.init(
            args=[
                "--ros-args",
                "-p", f"data_directory:={cls.workdir}",
                "-p", f"camera_topic:={CAMERA_TOPIC}",
            ]
        )

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()
        shutil.rmtree(cls.workdir, ignore_errors=True)

    def setUp(self):
        self.original_servo = dual_server.ServoController
        dual_server.ServoController = StubServoController
        self.addCleanup(setattr, dual_server, "ServoController", self.original_servo)

    # --- harness -----------------------------------------------------------

    def bring_up(self):
        """Start the node and its fake robot, on an ephemeral HTTP port."""
        node = DualRcmWebTeleop()
        robot = FakeRobot(CAMERA_TOPIC)
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.add_node(robot)
        threading.Thread(target=executor.spin, daemon=True).start()

        # Nothing here may reach a robot: replace the only two command publishers
        # with recorders before anything is allowed to publish.
        for side in node.SIDES:
            node.destroy_publisher(node._target_pubs[side])
            node.destroy_publisher(node._stop_pubs[side])
            node._target_pubs[side] = RecordingPublisher()
            node._stop_pubs[side] = RecordingPublisher()

        page = (PACKAGE_DIR / "web" / "dual.html").read_bytes()
        server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(node, page))
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.port = server.server_address[1]

        state = {"down": False}

        def take_down():
            if state["down"]:
                return
            state["down"] = True
            server.shutdown()
            server.server_close()
            executor.shutdown()
            node.destroy_node()
            robot.destroy_node()

        self.take_down = take_down
        self.addCleanup(take_down)
        return node, robot

    def start_publishers(self, robot, images=True):
        stop = threading.Event()
        robot.publish_state()
        if images:
            robot.publish_image()

        def loop():
            while not stop.wait(PUBLISH_PERIOD_SEC):
                try:
                    robot.publish_state()
                    if images:
                        robot.publish_image()
                except Exception:  # the nodes are being torn down underneath us
                    return

        thread = threading.Thread(target=loop, daemon=True)
        thread.start()
        # LIFO cleanup: stop the loop before waiting on it.
        self.addCleanup(thread.join, 5.0)
        self.addCleanup(stop.set)

    def wait_for(self, predicate, timeout, what):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.05)
        self.fail(f"timed out waiting for {what}")

    def post(self, path, payload=None):
        request = urllib.request.Request(
            f"http://127.0.0.1:{self.port}{path}",
            data=json.dumps(payload or {}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(request, timeout=180) as response:
                return response.status, json.loads(response.read())
        except urllib.error.HTTPError as error:
            return error.code, json.loads(error.read())

    def get(self, path):
        with urllib.request.urlopen(
            f"http://127.0.0.1:{self.port}{path}", timeout=30
        ) as response:
            return response.status, json.loads(response.read())

    def jog_and_complete(self, node, robot, side, body):
        """One accepted action, then the motion finishing, which unlocks the next."""
        code, payload = node.jog({"arm": side, **body})
        self.assertEqual(code, 202, payload)
        time.sleep(0.25)
        robot.publish_busy(side, True)
        time.sleep(0.1)
        robot.publish_busy(side, False)
        self.wait_for(
            lambda: node.state()["locked_by"] is None, 5.0, "the arm to report idle"
        )

    # --- tests -------------------------------------------------------------

    def test_records_video_and_trajectory_together(self):
        node, robot = self.bring_up()
        self.start_publishers(robot)
        self.wait_for(
            lambda: node.camera_state()["available"], 15.0, "a live camera picture"
        )

        status, payload = self.post("/api/teaching/start")
        self.assertEqual(status, 202, payload)
        self.assertTrue(payload["accepted"], payload)

        # Starting twice must not open a second take.
        status, payload = self.post("/api/teaching/start")
        self.assertEqual(status, 409, payload)

        self.jog_and_complete(node, robot, "left", {"tilt_x": 1.0})
        self.jog_and_complete(node, robot, "right", {"insertion": 1.0})

        # The page's own view of the running take, over HTTP.
        status, mid = self.get("/api/state")
        self.assertEqual(status, 200)
        self.assertEqual(mid["session"]["state"], "recording")
        self.assertGreater(mid["session"]["frames"], 0)
        self.assertEqual(mid["session"]["actions"], 2)
        self.assertGreater(mid["camera"]["sequence"], 0)

        # Let a frame land after the last action, so the action is inside the video.
        time.sleep(0.3)
        status, payload = self.post("/api/teaching/stop")
        self.assertEqual(status, 200, payload)
        take = Path(payload["path"])

        status, again = self.post("/api/teaching/stop")
        self.assertEqual(status, 409, again)
        self.assertEqual(again["error"], "not recording")
        self.assertEqual(node.session_state()["state"], "idle")

        manifest = json.loads((take / MANIFEST_NAME).read_text(encoding="utf-8"))
        self.assertEqual(manifest["format"], "rm_rcm_session_v1")
        self.assertEqual(manifest["video"]["status"], "ok", manifest["video"])
        self.assertEqual(manifest["trajectory"]["status"], "ok")
        self.assertEqual(manifest["trajectory"]["action_count"], 2)
        self.assertEqual(manifest["frame_count"], manifest["video"]["frame_count"])
        self.assertGreaterEqual(manifest["frame_count"], 5)
        self.assertTrue((take / VIDEO_NAME).exists())
        # Frames are only kept when the encode failed.
        self.assertFalse((take / FRAME_DIR_NAME).exists())

        rows = read_frames_csv(take / FRAMES_CSV_NAME)
        self.assertEqual(len(rows), manifest["frame_count"])
        pts = probe_packet_pts(find_ffmpeg(), str(take / VIDEO_NAME))
        self.assertEqual(len(pts), len(rows))
        origin = rows[0]["time_sec"]
        for index, row in enumerate(rows):
            self.assertAlmostEqual(row["pts_sec"], pts[index], places=6)
            self.assertLess(
                abs(row["pts_sec"] - (row["time_sec"] - origin)), PTS_TOLERANCE_SEC
            )
        self.assertLessEqual(
            manifest["video"]["pts_max_error_sec"], PTS_TOLERANCE_SEC
        )

        trajectory = json.loads((take / TRAJECTORY_NAME).read_text(encoding="utf-8"))
        self.assertEqual(trajectory["format"], "rm_rcm_teaching_v2")
        self.assertEqual(len(trajectory["actions"]), 2)
        self.assertEqual(
            sorted(action["arm"] for action in trajectory["actions"]),
            ["left", "right"],
        )
        # Playback restores both arms from these, so they must survive the move to
        # a take directory.
        self.assertEqual(sorted(trajectory["start_joints"]), ["left", "right"])
        self.assertEqual(sorted(trajectory["start_poses"]), ["left", "right"])
        self.assertTrue(trajectory["rcm_points_stable"])
        for side in ("left", "right"):
            self.assertEqual(
                trajectory["rcm_points"][side]["position"],
                dict(zip("xyz", RCM_POINT)),
            )

        # The point of the feature: every action falls inside the video, and lands
        # within half a frame of a frame.
        first_frame = manifest["first_frame_time_sec"]
        video_end = first_frame + pts[-1]
        frame_times = [first_frame + value for value in pts]
        for action in trajectory["actions"]:
            self.assertGreaterEqual(action["time_sec"], first_frame - PTS_TOLERANCE_SEC)
            self.assertLessEqual(action["time_sec"], video_end + PTS_TOLERANCE_SEC)
            nearest = min(abs(action["time_sec"] - value) for value in frame_times)
            self.assertLess(nearest, 0.5 * (1.0 / manifest["actual_fps"]) + PTS_TOLERANCE_SEC)

        # Destinations are commands; the recorder must not have sent any itself.
        self.assertEqual(
            sum(len(node._target_pubs[side].messages) for side in node.SIDES), 2
        )

    def test_shutdown_mid_take_keeps_the_frames_and_skips_encoding(self):
        node, robot = self.bring_up()
        self.start_publishers(robot)
        self.wait_for(
            lambda: node.camera_state()["available"], 15.0, "a live camera picture"
        )

        status, payload = self.post("/api/teaching/start")
        self.assertEqual(status, 202, payload)
        self.jog_and_complete(node, robot, "left", {"tilt_x": 1.0})
        self.wait_for(
            lambda: node.session_state()["frames"] >= 3, 10.0, "a few recorded frames"
        )
        take = Path(node.session_state()["take_dir"])

        self.take_down()

        manifest = json.loads((take / MANIFEST_NAME).read_text(encoding="utf-8"))
        self.assertEqual(manifest["video"]["status"], "interrupted")
        self.assertTrue(manifest["video"]["frames_kept"])
        self.assertFalse((take / VIDEO_NAME).exists())
        # Everything needed to finish the take later is on disk.
        self.assertTrue((take / FRAMES_CSV_NAME).exists())
        self.assertTrue((take / FRAME_DIR_NAME).is_dir())
        self.assertEqual(len(read_frames_csv(take / FRAMES_CSV_NAME)), manifest["frame_count"])
        trajectory = json.loads((take / TRAJECTORY_NAME).read_text(encoding="utf-8"))
        self.assertEqual(len(trajectory["actions"]), 1)

    def test_start_is_refused_without_a_camera_picture(self):
        node, robot = self.bring_up()
        # Arm state but no image, so the refusal is specifically about the camera
        # rather than about a robot that has not been heard from.
        self.start_publishers(robot, images=False)
        self.wait_for(
            lambda: node.state()["arms"]["left"]["ready"], 15.0, "fresh arm state"
        )
        self.assertFalse(node.camera_state()["available"])
        sessions = Path(self.workdir) / "sessions"
        before = set(sessions.iterdir()) if sessions.exists() else set()

        status, payload = self.post("/api/teaching/start")
        self.assertEqual(status, 409, payload)
        self.assertFalse(payload["accepted"])
        self.assertIn("相机", payload["message"])
        self.assertEqual(node.session_state()["state"], "idle")
        # A refused start may not leave a take directory behind.
        self.assertEqual(set(sessions.iterdir()) if sessions.exists() else set(), before)

    def test_reencode_cli_finishes_an_interrupted_take(self):
        """The documented recovery path, driven end to end as an operator would."""
        node, robot = self.bring_up()
        self.start_publishers(robot)
        self.wait_for(
            lambda: node.camera_state()["available"], 15.0, "a live camera picture"
        )
        status, payload = self.post("/api/teaching/start")
        self.assertEqual(status, 202, payload)
        self.jog_and_complete(node, robot, "left", {"tilt_x": 1.0})
        self.wait_for(
            lambda: node.session_state()["frames"] >= 3, 10.0, "a few recorded frames"
        )
        take = Path(node.session_state()["take_dir"])
        self.take_down()

        self.assertEqual(
            json.loads((take / MANIFEST_NAME).read_text(encoding="utf-8"))["video"]["status"],
            "interrupted",
        )
        # Run the recovery exactly as the installed `rcm_encode_session` would, in
        # its own process so the node's state cannot mask a missing dependency.
        completed = subprocess.run(
            [
                sys.executable,
                "-c",
                "import sys; sys.path.insert(0, sys.argv[1]);"
                "from rm_rcm_web_teleop import session_encode;"
                "sys.exit(session_encode.main([sys.argv[2]]))",
                str(PACKAGE_DIR),
                str(take),
            ],
            capture_output=True,
            text=True,
            timeout=600,
            check=False,
        )
        self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)

        manifest = json.loads((take / MANIFEST_NAME).read_text(encoding="utf-8"))
        self.assertEqual(manifest["video"]["status"], "ok")
        self.assertFalse(manifest["video"]["frames_kept"])
        self.assertFalse((take / FRAME_DIR_NAME).exists())
        rows = read_frames_csv(take / FRAMES_CSV_NAME)
        pts = probe_packet_pts(find_ffmpeg(), str(take / VIDEO_NAME))
        self.assertEqual(len(pts), len(rows))
        self.assertTrue(all(row["pts_sec"] is not None for row in rows))
        # The trajectory is untouched by finishing the video.
        trajectory = json.loads((take / TRAJECTORY_NAME).read_text(encoding="utf-8"))
        self.assertEqual(len(trajectory["actions"]), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
