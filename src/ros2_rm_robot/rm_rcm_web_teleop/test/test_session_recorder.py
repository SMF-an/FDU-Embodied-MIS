"""Timing and encoding tests for the aligned session recorder.

No ROS and no hardware: this is the layer that decides whether the video really
lines up with the trajectory, so it is the layer worth testing hardest.

    /usr/bin/python3 test/test_session_recorder.py

The bounds asserted here were measured on the ffmpeg this package targets
(/usr/bin/ffmpeg 4.4.2), not derived from the documentation:

* frame PTS land on a 1/25 s grid, because the concat demuxer rounds the running
  total to the timebase of the image2 demuxer it reads the JPEGs with;
* the rounding does not accumulate, so the error against the recorded capture
  times stays inside 1/50 s no matter how long the take is;
* the last frame's `duration` is dropped, so the video ends one grid step after
  the last captured frame.
"""

import bisect
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from datetime import datetime, timezone

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from rm_rcm_web_teleop.session_recorder import (  # noqa: E402
    FRAMES_CSV_NAME,
    FRAME_DIR_NAME,
    MANIFEST_NAME,
    VIDEO_NAME,
    FrameRecorder,
    durations_from_rows,
    encode_video,
    find_ffmpeg,
    frame_durations,
    frame_rows,
    probe_packet_pts,
    pts_alignment_error,
    read_frames_csv,
    record_encoded_pts,
    write_frames_csv,
    write_frames_txt,
)
from rm_rcm_web_teleop import session_encode, session_recorder  # noqa: E402

# Deliberately irregular, like the real 5 fps sensor plus its 15 fps encode cap.
# Every gap is well above 1/25 s, which is what keeps two frames from landing on
# the same PTS grid point.
IRREGULAR_TIMES = [0.0, 0.104, 0.152, 0.311, 0.362, 0.508, 0.611, 0.803, 0.849, 1.002]
T0 = 5000.0
STOP_EXTRA = 0.187  # the operator keeps watching for a moment before pressing stop

# JPEG is lossy; solid-colour patches survive it to within a few levels.
COLOR_TOLERANCE = 18

PTS_GRID_SEC = 1.0 / 25.0
# One grid step of rounding per frame, half of one on the running total.
GAP_TOLERANCE = PTS_GRID_SEC + 1e-4
TOTAL_TOLERANCE = PTS_GRID_SEC / 2 + 1e-4


def frame_color(index):
    """A BGR triple that identifies the frame index, kept inside 0..250."""
    return (index % 251, (index * 7) % 251, (index * 13) % 251)


def make_jpeg(index):
    image = np.zeros((48, 64, 3), np.uint8)
    image[:, :] = frame_color(index)
    success, buffer = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 95])
    assert success, "failed to build a synthetic JPEG"
    return buffer.tobytes()


def decode_colors(video_path):
    """First pixel colour of every decoded frame, in order."""
    capture = cv2.VideoCapture(video_path)
    try:
        colors = []
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            b, g, r = frame[0, 0]
            colors.append((int(b), int(g), int(r)))
        return colors
    finally:
        capture.release()


def raw_probe_pts(video_path):
    """Independent ffprobe reading, so the module's own probe is cross-checked."""
    completed = subprocess.run(
        [
            shutil.which("ffprobe"), "-v", "error", "-select_streams", "v:0",
            "-show_entries", "packet=pts_time", "-of", "csv=p=0", video_path,
        ],
        capture_output=True, text=True, check=True,
    )
    values = sorted(float(field) for field in completed.stdout.split() if field.strip())
    return [value - values[0] for value in values]


def grid_error(value):
    """Distance from the nearest 1/25 s grid point."""
    return abs(value - round(value / PTS_GRID_SEC) * PTS_GRID_SEC)


class RecorderTestBase(unittest.TestCase):
    def setUp(self):
        self.workdir = tempfile.mkdtemp(prefix="session_test_")
        self.addCleanup(shutil.rmtree, self.workdir, True)
        self.ffmpeg = find_ffmpeg()
        if self.ffmpeg is None:
            self.skipTest("ffmpeg is not installed")

    def _record(self, times, frames_dir=None, queue_max=256, stop_extra=STOP_EXTRA):
        """Capture the given frames and write the concat script and CSV."""
        frames_dir = frames_dir or os.path.join(self.workdir, FRAME_DIR_NAME)
        recorder = FrameRecorder(frames_dir, T0, queue_max=queue_max)
        for index, offset in enumerate(times):
            recorder.submit(index + 1, T0 + offset, make_jpeg(index))
        recorder.stop()
        durations = frame_durations(recorder.frames, T0 + times[-1] + stop_extra)
        rows = frame_rows(recorder.frames, durations, T0)
        self.durations = durations
        self.rows = rows
        return recorder

    def _encode(self):
        """Encode video.mp4 and fold the real PTS back into frames.csv."""
        write_frames_txt(
            self.workdir, [row["index"] for row in self.rows], self.durations
        )
        result = encode_video(self.workdir, self.ffmpeg)
        if result["status"] == "ok":
            result["pts_max_error_sec"] = record_encoded_pts(
                self.workdir, self.rows, result
            )
        return result

    def _video_path(self):
        return os.path.join(self.workdir, VIDEO_NAME)


class RecorderTimingTest(RecorderTestBase):
    def test_encoded_pts_reproduce_capture_times(self):
        """The whole point: frame PTS must replay the recorded capture times."""
        recorder = self._record(IRREGULAR_TIMES)
        result = self._encode()
        self.assertEqual(result["status"], "ok", result)

        pts = result["pts_sec"]
        self.assertEqual(
            len(pts), len(recorder.frames),
            "encoded frame count differs from captured frame count",
        )
        # The probe must agree with an independent ffprobe run.
        self.assertEqual(len(raw_probe_pts(self._video_path())), len(pts))
        self.assertLess(abs(pts[0]), 1e-6, "video should start at PTS 0")

        for index, value in enumerate(pts):
            self.assertLessEqual(
                grid_error(value), 1e-6,
                f"frame {index} PTS {value} is off the 1/25 s grid",
            )

        # Each gap within one grid step, and no drift over the whole take.
        for index in range(1, len(pts)):
            expected = self.durations[index - 1]
            actual = pts[index] - pts[index - 1]
            self.assertLess(
                abs(actual - expected), GAP_TOLERANCE,
                f"frame {index} gap {actual:.6f}s != recorded {expected:.6f}s",
            )
        for index, row in enumerate(self.rows):
            self.assertLess(
                abs(pts[index] - (row["time_sec"] - self.rows[0]["time_sec"])),
                TOTAL_TOLERANCE,
                f"frame {index} drifts from its capture time",
            )
        self.assertLessEqual(result["pts_max_error_sec"], TOTAL_TOLERANCE)

    def test_frame_order_and_content_survive_encoding(self):
        """Catches reordering and the concat 'last frame swallowed' failure."""
        self._record(IRREGULAR_TIMES)
        self.assertEqual(self._encode()["status"], "ok")

        colors = decode_colors(self._video_path())
        self.assertEqual(len(colors), len(IRREGULAR_TIMES))
        for index, color in enumerate(colors):
            expected = frame_color(index)
            self.assertTrue(
                all(abs(a - b) <= COLOR_TOLERANCE for a, b in zip(color, expected)),
                f"frame {index} decoded as {color}, expected ~{expected}",
            )

    def test_single_frame_keeps_its_true_hold_time(self):
        """One frame must still occupy the full recorded duration."""
        recorder = self._record([0.0], stop_extra=0.75)
        self.assertAlmostEqual(self.durations[0], 0.75, places=6)
        self.assertEqual(len(recorder.frames), 1)
        result = self._encode()
        self.assertEqual(result["status"], "ok", result)
        self.assertEqual(len(result["pts_sec"]), 1)

    def test_tail_stops_at_the_last_frame_without_an_extra_one(self):
        """Pins the known tail behaviour so a future ffmpeg is noticed.

        The operator usually watches the robot settle after the last command, so
        the final recorded duration is long. ffmpeg drops it, and recovering it
        with the usual 'repeat the last file' trick would add a real frame and
        break the one row per frame contract, so the tail is left out of the
        video and kept in frames.csv instead.
        """
        self._record(IRREGULAR_TIMES, stop_extra=8.0)
        result = self._encode()
        pts = result["pts_sec"]

        self.assertEqual(len(pts), len(IRREGULAR_TIMES), "no frame may be appended")
        self.assertGreater(self.durations[-1], 7.0, "the tail hold must be recorded")
        # The video therefore ends a grid step after its last frame, not 8 s later.
        self.assertLess(pts[-1], IRREGULAR_TIMES[-1] + GAP_TOLERANCE)

    def test_frames_csv_is_the_authoritative_crosswalk(self):
        self._record(IRREGULAR_TIMES)
        rows = self.rows
        self.assertEqual(len(rows), len(IRREGULAR_TIMES))
        for index, row in enumerate(rows):
            self.assertEqual(row["index"], index)
            self.assertAlmostEqual(row["time_sec"], IRREGULAR_TIMES[index], places=6)
            self.assertEqual(row["sequence"], index + 1)
            self.assertIsNone(row["pts_sec"], "no video yet, so no PTS yet")
        # Durations must be reconstructible from the CSV alone, so a take can be
        # re-encoded long after the monotonic clock values are gone.
        self.assertEqual(len(durations_from_rows(rows)), len(self.durations))
        for expected, actual in zip(self.durations, durations_from_rows(rows)):
            self.assertAlmostEqual(expected, actual, places=6)

        # After encoding, the rows carry the timestamps the file really holds.
        result = self._encode()
        written = read_frames_csv(os.path.join(self.workdir, FRAMES_CSV_NAME))
        self.assertEqual(len(written), len(IRREGULAR_TIMES))
        for row, value in zip(written, result["pts_sec"]):
            self.assertIsNotNone(row["pts_sec"])
            self.assertAlmostEqual(row["pts_sec"], value, places=6)
        self.assertLessEqual(pts_alignment_error(written), TOTAL_TOLERANCE)

    def test_action_times_land_within_half_a_frame(self):
        """The property the feature exists for: an action maps to a frame."""
        self._record(IRREGULAR_TIMES)
        result = self._encode()
        pts = result["pts_sec"]
        # Session-relative frame times, exactly as a training script derives them.
        first_frame_time = self.rows[0]["time_sec"]
        frame_times = [first_frame_time + value for value in pts]

        action_times = [t + 0.02 for t in IRREGULAR_TIMES[:-1]]
        for action_time in action_times:
            position = bisect.bisect_right(frame_times, action_time) - 1
            position = max(position, 0)
            nearest = min(
                abs(action_time - frame_times[position]),
                abs(action_time - frame_times[min(position + 1, len(frame_times) - 1)]),
            )
            half_interval = 0.5 * max(self.durations[position], 0.1)
            self.assertLessEqual(
                nearest, half_interval + GAP_TOLERANCE,
                f"action at {action_time:.3f}s is {nearest:.3f}s from any frame",
            )

    def test_gap_from_dropped_frames_is_preserved_not_collapsed(self):
        """A dropped frame must extend the previous frame, keeping later times true."""
        frames_dir = os.path.join(self.workdir, FRAME_DIR_NAME)
        recorder = FrameRecorder(frames_dir, T0)
        # Submit 0, then skip 1 (as a queue-full drop would), then 2.
        recorder.submit(1, T0 + 0.0, make_jpeg(0))
        recorder.submit(3, T0 + 0.75, make_jpeg(1))
        recorder.stop()

        durations = frame_durations(recorder.frames, T0 + 0.75 + STOP_EXTRA)
        self.assertAlmostEqual(durations[0], 0.75, places=6)
        write_frames_txt(self.workdir, [f.index for f in recorder.frames], durations)
        self.assertEqual(encode_video(self.workdir, self.ffmpeg)["status"], "ok")

        pts = probe_packet_pts(self.ffmpeg, self._video_path())
        self.assertLess(abs((pts[1] - pts[0]) - 0.75), GAP_TOLERANCE)


class StalledRecorder(FrameRecorder):
    """A recorder whose writer cannot keep up, for the overflow test below.

    With a spinning disk writing 40 tiny JPEGs, the real writer often drains the
    queue between two submits, so whether anything is shed at all comes down to
    thread scheduling. The queue bookkeeping under test is the real
    implementation; only the write itself is slowed down.
    """

    def _write_frame(self, index, jpeg_bytes):
        time.sleep(0.01)
        super()._write_frame(index, jpeg_bytes)


class RecorderRobustnessTest(unittest.TestCase):
    def setUp(self):
        self.workdir = tempfile.mkdtemp(prefix="session_test_")
        self.addCleanup(shutil.rmtree, self.workdir, True)

    def test_queue_overflow_drops_frames_instead_of_blocking(self):
        """A stalled writer must shed load, and the loss must be visible."""
        frames_dir = os.path.join(self.workdir, FRAME_DIR_NAME)
        recorder = StalledRecorder(frames_dir, T0, queue_max=1)
        accepted = 0
        for index in range(40):
            if recorder.submit(index, T0 + index * 0.1, make_jpeg(index)):
                accepted += 1
        recorder.stop()
        self.assertGreater(recorder.dropped_full, 0, "expected some frames to be shed")
        self.assertEqual(
            recorder.dropped_full + accepted + recorder.dropped_after_stop, 40
        )

    def test_frames_submitted_after_stop_are_counted_not_written(self):
        recorder = self._recorder()
        self.assertTrue(recorder.submit(1, T0, make_jpeg(0)))
        recorder.stop()
        self.assertFalse(recorder.submit(2, T0 + 0.1, make_jpeg(1)))
        self.assertEqual(recorder.dropped_after_stop, 1)
        self.assertEqual(recorder.count, 1)

    def test_write_failure_keeps_earlier_frames(self):
        """A mid-take disk error must not discard what already landed."""
        frames_dir = os.path.join(self.workdir, FRAME_DIR_NAME)
        os.makedirs(frames_dir)
        # A directory where frame 1's JPEG belongs makes that write fail.
        os.makedirs(os.path.join(frames_dir, "000001.jpg"))

        recorder = FrameRecorder(frames_dir, T0)
        for index in range(3):
            recorder.submit(index, T0 + index * 0.2, make_jpeg(index))
        recorder.stop()

        self.assertIsNotNone(recorder.write_error)
        self.assertEqual([frame.index for frame in recorder.frames], [0])
        self.assertTrue(os.path.exists(os.path.join(frames_dir, "000000.jpg")))

    def test_stop_is_idempotent(self):
        recorder = self._recorder()
        recorder.submit(1, T0, make_jpeg(0))
        self.assertTrue(recorder.stop())
        self.assertTrue(recorder.stop())
        self.assertEqual(recorder.count, 1)

    def test_ffmpeg_failure_keeps_frames_and_writes_a_log(self):
        frames_dir = os.path.join(self.workdir, FRAME_DIR_NAME)
        recorder = FrameRecorder(frames_dir, T0)
        for index, offset in enumerate(IRREGULAR_TIMES):
            recorder.submit(index, T0 + offset, make_jpeg(index))
        recorder.stop()
        durations = frame_durations(recorder.frames, T0 + 1.2)
        write_frames_txt(self.workdir, [f.index for f in recorder.frames], durations)

        fake = os.path.join(self.workdir, "ffmpeg")
        with open(fake, "w", encoding="utf-8") as stream:
            stream.write("#!/bin/sh\necho 'simulated encoder failure' >&2\nexit 1\n")
        os.chmod(fake, 0o755)

        result = encode_video(self.workdir, fake)
        self.assertEqual(result["status"], "ffmpeg_failed")
        self.assertTrue(os.path.isdir(frames_dir), "frames must be kept for recovery")
        self.assertTrue(os.path.exists(os.path.join(self.workdir, "encode.log")))
        self.assertFalse(os.path.exists(os.path.join(self.workdir, VIDEO_NAME)))

    def test_a_video_with_the_wrong_frame_count_is_rejected(self):
        """A frame the crosswalk does not know about must not reach a training run."""
        ffmpeg = find_ffmpeg()
        if ffmpeg is None:
            self.skipTest("ffmpeg is not installed")
        frames_dir = os.path.join(self.workdir, FRAME_DIR_NAME)
        recorder = FrameRecorder(frames_dir, T0)
        for index, offset in enumerate(IRREGULAR_TIMES):
            recorder.submit(index, T0 + offset, make_jpeg(index))
        recorder.stop()
        durations = frame_durations(recorder.frames, T0 + 1.2)
        write_frames_txt(self.workdir, [f.index for f in recorder.frames], durations)

        # Stand in for an encoder that emitted a frame we have no row for.
        original = session_recorder.probe_frame_count
        session_recorder.probe_frame_count = lambda *_: len(IRREGULAR_TIMES) + 1
        try:
            result = encode_video(self.workdir, ffmpeg)
        finally:
            session_recorder.probe_frame_count = original
        self.assertEqual(result["status"], "frame_count_mismatch")
        self.assertIsNone(result["file"])
        self.assertFalse(os.path.exists(os.path.join(self.workdir, VIDEO_NAME)))

    def _recorder(self):
        return FrameRecorder(os.path.join(self.workdir, FRAME_DIR_NAME), T0)


class ReencodeTakeTest(RecorderTestBase):
    """The recovery path for ffmpeg_missing / ffmpeg_failed / interrupted."""

    def setUp(self):
        super().setUp()
        self.take_dir = os.path.join(self.workdir, "take_test")
        self.frames_dir = os.path.join(self.take_dir, FRAME_DIR_NAME)
        os.makedirs(self.frames_dir)

    def _build_unencoded_take(self):
        recorder = FrameRecorder(self.frames_dir, T0)
        for index, offset in enumerate(IRREGULAR_TIMES):
            recorder.submit(index + 1, T0 + offset, make_jpeg(index))
        recorder.stop()
        durations = frame_durations(recorder.frames, T0 + 1.19)
        write_frames_csv(
            self.take_dir, frame_rows(recorder.frames, durations, T0)
        )
        manifest = {
            "format": "rm_rcm_session_v1",
            "take_id": "take_test",
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "video": {"status": "ffmpeg_missing", "frames_kept": True},
            "trajectory": {"status": "ok", "file": "trajectory.json", "action_count": 3},
        }
        with open(os.path.join(self.take_dir, MANIFEST_NAME), "w", encoding="utf-8") as stream:
            json.dump(manifest, stream)
        return durations

    def test_reencode_produces_aligned_video_and_removes_frames(self):
        durations = self._build_unencoded_take()
        rows = read_frames_csv(os.path.join(self.take_dir, FRAMES_CSV_NAME))
        self.assertTrue(all(row["pts_sec"] is None for row in rows))

        result = session_encode.encode_take(self.take_dir, ffmpeg_path=self.ffmpeg)
        self.assertEqual(result["status"], "ok", result)

        video_path = os.path.join(self.take_dir, VIDEO_NAME)
        self.assertTrue(os.path.exists(video_path))
        pts = probe_packet_pts(self.ffmpeg, video_path)
        self.assertEqual(len(pts), len(IRREGULAR_TIMES))
        for index in range(1, len(pts)):
            self.assertLess(
                abs((pts[index] - pts[index - 1]) - durations[index - 1]),
                GAP_TOLERANCE,
            )

        # The re-encoded take is as self-describing as a freshly recorded one.
        rewritten = read_frames_csv(os.path.join(self.take_dir, FRAMES_CSV_NAME))
        self.assertEqual([row["pts_sec"] for row in rewritten], pts)
        self.assertLessEqual(pts_alignment_error(rewritten), TOTAL_TOLERANCE)

        self.assertFalse(os.path.isdir(self.frames_dir), "frames should be reclaimed")

        with open(os.path.join(self.take_dir, MANIFEST_NAME), encoding="utf-8") as stream:
            manifest = json.load(stream)
        self.assertEqual(manifest["video"]["status"], "ok")
        self.assertFalse(manifest["video"]["frames_kept"])
        self.assertLessEqual(
            manifest["video"]["pts_max_error_sec"], TOTAL_TOLERANCE
        )
        self.assertEqual(
            manifest["trajectory"]["action_count"], 3,
            "re-encoding must not disturb the trajectory entry",
        )
        self.assertEqual(len(rows), len(IRREGULAR_TIMES))

    def test_reencode_without_frames_reports_clearly(self):
        self._build_unencoded_take()
        shutil.rmtree(self.frames_dir)
        result = session_encode.encode_take(self.take_dir, ffmpeg_path=self.ffmpeg)
        self.assertEqual(result["status"], "frames_missing")
        self.assertIn("re-record", result["error"])

    def test_reencode_is_a_no_op_when_already_encoded(self):
        self._build_unencoded_take()
        session_encode.encode_take(self.take_dir, ffmpeg_path=self.ffmpeg)
        again = session_encode.encode_take(self.take_dir, ffmpeg_path=self.ffmpeg)
        self.assertEqual(again["status"], "already_encoded")

    def test_missing_ffmpeg_leaves_the_take_recoverable(self):
        self._build_unencoded_take()
        original = session_encode.find_ffmpeg
        session_encode.find_ffmpeg = lambda: None
        try:
            result = session_encode.encode_take(self.take_dir)
        finally:
            session_encode.find_ffmpeg = original
        self.assertEqual(result["status"], "ffmpeg_missing")
        self.assertTrue(os.path.isdir(self.frames_dir))
        self.assertFalse(os.path.exists(os.path.join(self.take_dir, VIDEO_NAME)))


if __name__ == "__main__":
    unittest.main(verbosity=2)
