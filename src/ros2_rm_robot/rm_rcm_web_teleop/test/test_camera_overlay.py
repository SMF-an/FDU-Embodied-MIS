"""Offline camera selection tests without starting ROS or hardware."""

from pathlib import Path
import sys
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from rm_rcm_web_teleop.dual_server import DualRcmWebTeleop


class CameraOverlayTests(unittest.TestCase):
    def setUp(self):
        self.node = object.__new__(DualRcmWebTeleop)
        self.node._camera_condition = threading.Condition()
        self.node._camera_bridge = Mock()
        self.node._camera_bridge.imgmsg_to_cv2.side_effect = lambda message, **kwargs: message.image
        self.node._camera_topic = "/raw"
        self.node._camera_overlay_topic = "/overlay"
        self.node._camera_jpeg_quality = 78
        self.node._camera_jpeg = None
        self.node._camera_sequence = 0
        self.node._camera_received = 0.0
        self.node._camera_overlay_received = None
        self.node._camera_overlay_active = False
        self.node._camera_width = 0
        self.node._camera_height = 0
        self.node._last_camera_encode = 0.0
        self.node._session = {"recorder": Mock()}
        self.node.get_logger = Mock(return_value=Mock())
        self.clock = patch("rm_rcm_web_teleop.dual_server.time.monotonic", return_value=10.0)
        self.now = self.clock.start()
        self.addCleanup(self.clock.stop)
        self.raw = SimpleNamespace(width=8, height=6, image=np.zeros((6, 8, 3), dtype=np.uint8))
        self.overlay = SimpleNamespace(width=8, height=6, image=np.full((6, 8, 3), 255, dtype=np.uint8))

    def receive(self, timestamp, overlay=False):
        self.now.return_value = timestamp
        self.node._on_camera_image(self.overlay if overlay else self.raw, overlay=overlay)

    def test_raw_overlay_fallback_and_recovery(self):
        self.receive(10.0)
        self.assertEqual(self.node.camera_state()["display_topic"], "/raw")
        self.receive(10.1, overlay=True)
        self.assertTrue(self.node.camera_state()["overlay_active"])
        self.assertEqual(self.node.camera_state()["display_topic"], "/overlay")
        decoded = cv2.imdecode(np.frombuffer(self.node._camera_jpeg, np.uint8), cv2.IMREAD_COLOR)
        self.assertGreater(decoded.mean(), 250)
        self.receive(10.2)
        self.assertEqual(self.node._camera_sequence, 2)
        self.receive(11.2)
        self.assertFalse(self.node.camera_state()["overlay_active"])
        self.assertEqual(self.node.camera_state()["display_topic"], "/raw")
        self.receive(11.3, overlay=True)
        self.assertTrue(self.node.camera_state()["overlay_active"])
        self.assertEqual(self.node._camera_sequence, 4)
        calls = self.node._session["recorder"].submit.call_args_list
        self.assertEqual(len(calls), 4)
        self.assertEqual(calls[-1].args[2], self.node._camera_jpeg)

    def test_throttled_overlay_still_takes_priority_over_raw(self):
        self.receive(10.0)
        self.receive(10.01, overlay=True)
        self.receive(10.1)
        self.assertEqual(self.node._camera_sequence, 1)
        self.receive(10.11, overlay=True)
        self.assertTrue(self.node.camera_state()["overlay_active"])
        self.assertEqual(self.node._camera_sequence, 2)

    def test_invalid_overlay_does_not_block_raw(self):
        self.node._camera_bridge.imgmsg_to_cv2.side_effect = ValueError("bad frame")
        self.receive(10.0, overlay=True)
        self.node._camera_bridge.imgmsg_to_cv2.side_effect = lambda message, **kwargs: message.image
        self.receive(10.1)
        self.assertEqual(self.node._camera_sequence, 1)
        self.assertFalse(self.node.camera_state()["overlay_active"])

    def test_expired_overlay_is_not_reported_active_without_raw(self):
        self.receive(10.0, overlay=True)
        self.now.return_value = 12.1
        self.assertFalse(self.node.camera_state()["overlay_active"])
        self.assertFalse(self.node.camera_state()["available"])


if __name__ == "__main__":
    unittest.main()
