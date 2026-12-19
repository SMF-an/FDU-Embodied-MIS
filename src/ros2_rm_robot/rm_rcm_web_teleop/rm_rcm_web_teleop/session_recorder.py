"""Aligned video + trajectory session recording.

A "take" is one directory holding the camera video, the action trajectory, and
enough metadata to relate the two. Both timelines are expressed in seconds since
the same `time.monotonic()` origin captured once when the take started, so the
alignment is exact by construction and needs no clock synchronisation.

The module deliberately has no ROS imports: the timing and encoding logic is the
part most likely to be wrong, so it is kept unit-testable on its own.
"""

import csv
import json
import os
import queue
import shutil
import subprocess
import threading
from dataclasses import dataclass

SESSION_FORMAT = "rm_rcm_session_v1"
FRAMES_CSV_NAME = "frames.csv"
TRAJECTORY_NAME = "trajectory.json"
VIDEO_NAME = "video.mp4"
CONCAT_NAME = "frames.txt"
ENCODE_LOG_NAME = "encode.log"
MANIFEST_NAME = "manifest.json"
FRAME_DIR_NAME = "frames"

# ~50 s of headroom at the 5 fps the live camera runs at. Only reached if the
# writer thread stalls on a slow disk, in which case dropping beats blocking.
FRAME_QUEUE_MAX = 256
FRAME_DRAIN_TIMEOUT_SEC = 120.0
ENCODE_TIMEOUT_SEC = 900
MIN_FRAMES_FOR_VIDEO = 2

TIME_SEC_DECIMALS = 6

STATUS_OK = "ok"


@dataclass(frozen=True)
class FrameRecord:
    """One captured camera frame that was written to disk."""

    index: int
    sequence: int
    capture_monotonic: float


class FrameRecorder:
    """Writes camera frames to disk from a dedicated thread.

    The camera callback that feeds this recorder also feeds the operator's MJPEG
    preview, so `submit()` must never block: it only enqueues, and a full queue
    drops the frame instead of waiting.
    """

    def __init__(self, frames_dir, t0_monotonic, queue_max=FRAME_QUEUE_MAX):
        self._frames_dir = frames_dir
        self._t0_monotonic = float(t0_monotonic)
        self._queue = queue.Queue(maxsize=max(1, int(queue_max)))
        self._lock = threading.Lock()
        self._stopped = False
        self.dropped_full = 0
        self.dropped_after_stop = 0
        self.write_error = None
        self.frames = []
        os.makedirs(self._frames_dir, mode=0o700, exist_ok=True)
        # Daemon so a wedged disk can never delay node shutdown on a system that
        # is steering a robot. The cost of the trade is that a hard interpreter
        # exit may lose frames still sitting in the queue, which is acceptable:
        # every frame already on disk stays readable.
        self._thread = threading.Thread(
            target=self._drain, name="session-frame-writer", daemon=True
        )
        self._thread.start()

    @property
    def count(self):
        """Frames written to disk so far."""
        return len(self.frames)

    def submit(self, sequence, capture_monotonic, jpeg_bytes):
        """Queue one frame. Returns False when the frame was not accepted."""
        with self._lock:
            if self._stopped:
                self.dropped_after_stop += 1
                return False
            try:
                self._queue.put_nowait(
                    (int(sequence), float(capture_monotonic), jpeg_bytes)
                )
            except queue.Full:
                self.dropped_full += 1
                return False
            return True

    def stop(self, timeout=FRAME_DRAIN_TIMEOUT_SEC):
        """Stop accepting frames and wait for the queue to drain.

        Every frame accepted before this call is written, because the writer
        only exits once it sees the queue empty while stopped.
        """
        with self._lock:
            self._stopped = True
        self._thread.join(timeout=timeout)
        drained = not self._thread.is_alive()
        if not drained and self.write_error is None:
            self.write_error = f"frame writer still busy after {timeout:g}s"
        return drained

    def _drain(self):
        while True:
            try:
                item = self._queue.get(timeout=0.2)
            except queue.Empty:
                if self._stopped:
                    return
                continue
            sequence, capture_monotonic, jpeg_bytes = item
            if self.write_error is not None:
                continue  # keep draining so the queue does not stay full
            index = len(self.frames)
            try:
                self._write_frame(index, jpeg_bytes)
            except OSError as error:
                self.write_error = str(error)
                continue
            self.frames.append(FrameRecord(index, sequence, capture_monotonic))

    def _write_frame(self, index, jpeg_bytes):
        """Write one frame to disk. A separate method so tests can stall it."""
        path = os.path.join(self._frames_dir, f"{index:06d}.jpg")
        with open(path, "wb") as stream:
            stream.write(jpeg_bytes)


def frame_durations(frames, stop_monotonic, min_duration=1e-3):
    """On-screen duration of each frame, in seconds.

    A frame stays visible until the next one arrives, so a gap left by dropped
    frames is preserved rather than clamped away: the previous frame lingers for
    the true elapsed time and the action alignment inside that gap stays honest.
    """
    durations = []
    for index, frame in enumerate(frames):
        if index + 1 < len(frames):
            duration = frames[index + 1].capture_monotonic - frame.capture_monotonic
        else:
            duration = stop_monotonic - frame.capture_monotonic
        durations.append(max(float(duration), min_duration))
    return durations


def write_frames_txt(take_dir, indices, durations, name=CONCAT_NAME):
    """Write the ffconcat script whose durations become the frame PTS.

    The script gives the concat demuxer one JPEG per frame and a `duration` for
    each. Two behaviours of the installed ffmpeg (4.4.2) are measured rather than
    assumed, and neither matches the usual slideshow recipe:

    * The demuxer snaps each PTS to the 1/25 s timebase of the image2 demuxer it
      uses for JPEGs. The snap is bounded by 1/50 s and does **not** accumulate,
      because it rounds the running total instead of each individual duration:
      ten 0.3 s holds land on 0.00 0.32 0.60 0.92 1.20 1.52 1.80 2.12 2.40 2.72.
      Exact capture times stay in frames.csv, and the PTS actually encoded are
      read back from video.mp4 and written next to them.
    * The final `duration` is dropped, so the last frame only covers the intrinsic
      1/25 s and the video ends there instead of at the stop timestamp. Repeating
      the last file to recover the tail (FFmpeg ticket 6128) does not work here:
      it adds an extra, real frame, breaking the one row per frame contract with
      frames.csv. The tail hold is recorded in frames.csv instead.

    Both matter only past the last captured frame; the recorded interval itself is
    reproduced to within 1/50 s per frame.
    """
    indices = list(indices)
    if not indices:
        raise ValueError("cannot write a concat script with no frames")
    lines = ["ffconcat version 1.0"]
    for index, duration in zip(indices, durations):
        lines.append(f"file '{FRAME_DIR_NAME}/{index:06d}.jpg'")
        lines.append(f"duration {duration:.{TIME_SEC_DECIMALS}f}")
    path = os.path.join(take_dir, name)
    with open(path, "w", encoding="utf-8") as stream:
        stream.write("\n".join(lines) + "\n")
    return path


def frame_rows(frames, durations, t0_monotonic):
    """Build the frames.csv rows for a take that has just stopped.

    `time_sec` is the frame's true capture time on the session clock, i.e. the
    same origin as trajectory.json's `actions[].time_sec`. `pts_sec` stays empty
    until video.mp4 exists and its real timestamps have been read back.
    """
    return [
        {
            "index": frame.index,
            "time_sec": float(frame.capture_monotonic - t0_monotonic),
            "duration_sec": float(duration),
            "pts_sec": None,
            "sequence": frame.sequence,
        }
        for frame, duration in zip(frames, durations)
    ]


def write_frames_csv(take_dir, rows, name=FRAMES_CSV_NAME):
    """Write the authoritative frame index: row order -> video frame order."""
    path = os.path.join(take_dir, name)
    temporary = f"{path}.tmp"
    with open(temporary, "w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("index", "time_sec", "duration_sec", "pts_sec", "sequence"))
        for row in rows:
            pts = row.get("pts_sec")
            writer.writerow(
                (
                    row["index"],
                    f"{row['time_sec']:.{TIME_SEC_DECIMALS}f}",
                    f"{row['duration_sec']:.{TIME_SEC_DECIMALS}f}",
                    "" if pts is None else f"{pts:.{TIME_SEC_DECIMALS}f}",
                    row["sequence"],
                )
            )
    os.replace(temporary, path)
    return path


def read_frames_csv(path):
    """Read back frames.csv rows, with pts_sec None while no video exists."""
    with open(path, "r", encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        return [
            {
                "index": int(row["index"]),
                "time_sec": float(row["time_sec"]),
                "duration_sec": float(row["duration_sec"]),
                "pts_sec": (
                    None if row.get("pts_sec", "") in (None, "") else float(row["pts_sec"])
                ),
                "sequence": int(row["sequence"]),
            }
            for row in reader
        ]


def pts_alignment_error(rows):
    """Largest gap between an encoded PTS and its recorded capture time.

    Zero would mean the mp4 replays the capture times exactly. The concat
    demuxer's 1/25 s PTS grid caps this at 1/50 s, so a training script can trust
    `t_rel = pts_sec + first_frame_time_sec` (from the manifest) to that bound.
    """
    pts = [row.get("pts_sec") for row in rows]
    if not pts or any(value is None for value in pts):
        return None
    origin = rows[0]["time_sec"]
    return max(
        abs(value - (row["time_sec"] - origin)) for value, row in zip(pts, rows)
    )


def record_encoded_pts(take_dir, rows, video_result, name=FRAMES_CSV_NAME):
    """Fold the PTS read back from video.mp4 into frames.csv. Returns the error."""
    pts = video_result.get("pts_sec")
    if pts:
        for row, value in zip(rows, pts):
            row["pts_sec"] = float(value)
    write_frames_csv(take_dir, rows, name)
    return pts_alignment_error(rows)


def durations_from_rows(rows):
    """Rebuild the ffmpeg duration list from frames.csv rows alone.

    Only the last entry needs the stored duration (the others come from the gap
    to the next frame), so a take can be re-encoded without the original
    monotonic clock values.
    """
    durations = []
    for index, row in enumerate(rows):
        if index + 1 < len(rows):
            duration = rows[index + 1]["time_sec"] - row["time_sec"]
        else:
            duration = row["duration_sec"]
        durations.append(max(float(duration), 1e-3))
    return durations


def write_trajectory_json(take_dir, document, name=TRAJECTORY_NAME):
    """Write the trajectory document atomically, as teaching_stop() does."""
    path = os.path.join(take_dir, name)
    temporary = f"{path}.tmp"
    with open(temporary, "w", encoding="utf-8") as stream:
        json.dump(document, stream, ensure_ascii=False, indent=2)
    os.replace(temporary, path)
    return path


def write_manifest(take_dir, document, name=MANIFEST_NAME):
    path = os.path.join(take_dir, name)
    temporary = f"{path}.tmp"
    with open(temporary, "w", encoding="utf-8") as stream:
        json.dump(document, stream, ensure_ascii=False, indent=2)
    os.replace(temporary, path)
    return path


def find_ffmpeg():
    return shutil.which("ffmpeg")


def ffmpeg_version(path):
    """Short version string, or "" when it cannot be determined."""
    try:
        completed = subprocess.run(
            [path, "-version"],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return ""
    first_line = completed.stdout.splitlines()[0] if completed.stdout else ""
    return first_line.replace("ffmpeg version ", "").split(" Copyright")[0].strip()


def encode_command(ffmpeg_path):
    """The exact mp4 encode. Kept public so the manifest can record it."""
    return [
        ffmpeg_path, "-hide_banner", "-loglevel", "error", "-nostdin", "-y",
        "-f", "concat", "-safe", "0", "-i", CONCAT_NAME,
        "-an",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "18",
        "-pix_fmt", "yuv420p",
        "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2",
        # -vsync vfr keeps the per-frame timestamps instead of resampling to a
        # guessed constant rate; CFR would duplicate/drop frames and let
        # action-to-frame alignment drift. ffmpeg 4.4 has no -fps_mode.
        "-vsync", "vfr",
        "-video_track_timescale", "90000",
        "-movflags", "+faststart",
        VIDEO_NAME,
    ]


def encode_video(take_dir, ffmpeg_path, timeout=ENCODE_TIMEOUT_SEC):
    """Encode video.mp4 from the JPEG frames. Never raises; reports status."""
    command = encode_command(ffmpeg_path)
    video_path = os.path.join(take_dir, VIDEO_NAME)
    log_path = os.path.join(take_dir, ENCODE_LOG_NAME)
    result = {
        "status": STATUS_OK,
        "file": VIDEO_NAME,
        "command": command,
        "ffmpeg_version": ffmpeg_version(ffmpeg_path),
        "stderr": None,
    }
    try:
        completed = subprocess.run(
            command,
            cwd=take_dir,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        stderr = completed.stderr or ""
        if completed.returncode != 0:
            result["status"] = "ffmpeg_failed"
            result["stderr"] = stderr.strip()[-2000:]
    except subprocess.TimeoutExpired:
        result["status"] = "ffmpeg_failed"
        result["stderr"] = f"ffmpeg exceeded {timeout:g}s"
    except OSError as error:
        result["status"] = "ffmpeg_failed"
        result["stderr"] = str(error)

    if result["status"] != STATUS_OK:
        # Keep the frames: they are the only copy of the video until an encode
        # succeeds, and the re-encode CLI finishes the job later.
        with open(log_path, "w", encoding="utf-8") as stream:
            stream.write(result["stderr"] or "")
        try:
            os.unlink(video_path)
        except OSError:
            pass
        return result

    result["frame_count"] = probe_frame_count(ffmpeg_path, video_path)
    # Read the timestamps back out of the finished file: they are what a training
    # script will see, and they are not exactly what we asked for (see
    # write_frames_txt). A take whose frames are not accounted for is reported as
    # a failure rather than shipped as silently misaligned training data.
    pts = probe_packet_pts(ffmpeg_path, video_path)
    if pts is None:
        result["pts_sec"] = None
    elif result["frame_count"] is not None and len(pts) != result["frame_count"]:
        result["status"] = "frame_count_mismatch"
        result["file"] = None
        result["stderr"] = (
            f"ffprobe counted {result['frame_count']} frames but reported "
            f"{len(pts)} packet timestamps"
        )
        with open(log_path, "w", encoding="utf-8") as stream:
            stream.write(result["stderr"])
        try:
            os.unlink(video_path)
        except OSError:
            pass
    else:
        result["pts_sec"] = pts
    return result


def ffprobe_path(ffmpeg_path):
    """ffprobe next to the ffmpeg we are using, else whatever is on PATH."""
    ffprobe = os.path.join(os.path.dirname(ffmpeg_path), "ffprobe")
    if os.path.exists(ffprobe):
        return ffprobe
    return shutil.which("ffprobe")


def probe_frame_count(ffmpeg_path, video_path):
    """Frame count reported by ffprobe, or None when unavailable."""
    ffprobe = ffprobe_path(ffmpeg_path)
    if not ffprobe:
        return None
    try:
        completed = subprocess.run(
            [
                ffprobe, "-v", "error", "-select_streams", "v:0",
                "-count_frames", "-show_entries", "stream=nb_read_frames",
                "-of", "default=nw=1:nk=1", video_path,
            ],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=120,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    text = (completed.stdout or "").strip()
    return int(text) if text.isdigit() else None


def probe_packet_pts(ffmpeg_path, video_path):
    """Every frame's presentation time in seconds from the first frame.

    Two details of this ffprobe make the obvious incantation wrong:

    * `-show_entries frame=pts_time` reports empty values here, so the timestamps
      are read off the packets instead.
    * With B-frames the packets come out in decode order (0.00 0.52 0.20 ...), so
      the values are sorted numerically to recover presentation order.

    Returns None when ffprobe is unavailable or reports nothing usable.
    """
    ffprobe = ffprobe_path(ffmpeg_path)
    if not ffprobe:
        return None
    try:
        completed = subprocess.run(
            [
                ffprobe, "-v", "error", "-select_streams", "v:0",
                "-show_entries", "packet=pts_time",
                "-of", "csv=p=0", video_path,
            ],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=120,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    values = []
    for field in (completed.stdout or "").split():
        try:
            values.append(float(field))
        except ValueError:
            continue
    if not values:
        return None
    values.sort()
    first = values[0]
    return [round(value - first, 9) for value in values]


def average_fps(frames):
    if len(frames) < 2:
        return 0.0
    span = frames[-1].capture_monotonic - frames[0].capture_monotonic
    if span <= 0:
        return 0.0
    return round((len(frames) - 1) / span, 3)


def build_manifest(
    *,
    take_id,
    created_utc,
    closed_utc,
    t0_monotonic,
    t0_utc,
    frames,
    stop_monotonic,
    dropped_full,
    dropped_after_stop,
    write_error,
    camera,
    video,
    trajectory,
):
    """Describe a take well enough that its alignment is auditable later."""
    first_frame_time = (
        frames[0].capture_monotonic - t0_monotonic if frames else None
    )
    return {
        "format": SESSION_FORMAT,
        "take_id": take_id,
        "created_utc": created_utc,
        "closed_utc": closed_utc,
        # frames.csv time_sec and trajectory.json actions[].time_sec are both
        # seconds since this one origin; video.mp4 frame PTS start at the first
        # captured frame instead, hence first_frame_time_sec below.
        "timebase": (
            "frames.csv time_sec and trajectory.json actions[].time_sec are "
            "seconds since t0_monotonic; video.mp4 PTS are seconds since the "
            "first captured frame, so session_time = pts_time + "
            "first_frame_time_sec"
        ),
        "t0_monotonic": t0_monotonic,
        "t0_utc": t0_utc,
        "stop_monotonic": stop_monotonic,
        "first_frame_time_sec": first_frame_time,
        "frame_count": len(frames),
        "frames_dropped_queue_full": dropped_full,
        "frames_dropped_after_stop": dropped_after_stop,
        "frame_writer_error": write_error,
        "actual_fps": average_fps(frames),
        "camera": camera,
        "video": video,
        "trajectory": trajectory,
        "frame_index_file": FRAMES_CSV_NAME,
        "notes": (
            "video.mp4 is variable frame rate: take frame times from "
            f"{FRAMES_CSV_NAME} or from video.mp4 PTS, never from "
            "frame_index / fps. Column pts_sec holds the timestamps really "
            "encoded in video.mp4, so a row's video frame is identified even if "
            "the encoder moved it. The concat demuxer snaps PTS to a 1/25 s "
            "grid without accumulating drift, so pts_sec tracks time_sec to "
            "within 1/50 s; video.mp4 stops a fraction of a second after the "
            "last captured frame, so the last duration_sec is longer than the "
            "tail the video actually shows."
        ),
    }
