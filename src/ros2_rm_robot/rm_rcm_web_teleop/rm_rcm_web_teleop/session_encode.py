#!/usr/bin/env python3
"""Finish a take whose mp4 encodes was skipped or failed.

A take keeps its JPEG frames on disk whenever ffmpeg was missing, ffmpeg failed,
or the node shut down mid-recording. Running this on the take directory rebuilds
the concat script from frames.csv, re-encodes, updates manifest.json, and removes
the frames directory once a valid video.mp4 exists.

    ros2 run rm_rcm_web_teleop rcm_encode_session <take directory>
"""

import argparse
import json
import os
import shutil
import sys
from datetime import datetime, timezone

from .session_recorder import (
    ENCODE_LOG_NAME,
    FRAMES_CSV_NAME,
    FRAME_DIR_NAME,
    MANIFEST_NAME,
    STATUS_OK,
    VIDEO_NAME,
    durations_from_rows,
    encode_video,
    find_ffmpeg,
    read_frames_csv,
    record_encoded_pts,
    write_frames_txt,
    write_manifest,
)


def _load_manifest(take_dir):
    path = os.path.join(take_dir, MANIFEST_NAME)
    if not os.path.exists(path):
        return None
    with open(path, "r", encoding="utf-8") as stream:
        return json.load(stream)


def encode_take(take_dir, ffmpeg_path=None):
    """Encode video.mp4 from a take's retained frames. Returns a result dict."""
    take_dir = os.path.abspath(os.path.expanduser(take_dir))
    if not os.path.isdir(take_dir):
        return {"status": "not_a_take", "error": f"not a directory: {take_dir}"}

    frames_csv = os.path.join(take_dir, FRAMES_CSV_NAME)
    if not os.path.exists(frames_csv):
        return {
            "status": "not_a_take",
            "error": f"{FRAMES_CSV_NAME} missing; cannot rebuild frame timing",
        }
    if os.path.exists(os.path.join(take_dir, VIDEO_NAME)):
        return {"status": "already_encoded", "file": VIDEO_NAME}

    frame_dir = os.path.join(take_dir, FRAME_DIR_NAME)
    if not os.path.isdir(frame_dir):
        return {
            "status": "frames_missing",
            "error": f"{FRAME_DIR_NAME}/ is gone; re-record this take",
        }

    rows = read_frames_csv(frames_csv)
    if len(rows) < 2:
        return {"status": "too_few_frames", "error": f"only {len(rows)} frame(s)"}
    missing = [
        row["index"]
        for row in rows
        if not os.path.exists(os.path.join(frame_dir, f"{row['index']:06d}.jpg"))
    ]
    if missing:
        return {
            "status": "frames_missing",
            "error": f"{len(missing)} frame file(s) missing, e.g. {missing[0]:06d}.jpg",
        }

    if ffmpeg_path is None:
        ffmpeg_path = find_ffmpeg()
    if ffmpeg_path is None:
        return {"status": "ffmpeg_missing", "error": "ffmpeg is not on PATH"}

    # The stored durations already encode the true capture gaps, so the frames.txt
    # here is identical to the one written at stop time.
    write_frames_txt(take_dir, [row["index"] for row in rows], durations_from_rows(rows))

    result = encode_video(take_dir, ffmpeg_path)
    # Fills in the timestamps the encoder actually produced, which the first
    # attempt could not know.
    result["pts_max_error_sec"] = record_encoded_pts(take_dir, rows, result)
    manifest = _load_manifest(take_dir) or {}
    video = manifest.get("video")
    if not isinstance(video, dict):
        video = {}
    video.update(
        {
            "status": result["status"],
            "file": VIDEO_NAME if result["status"] == STATUS_OK else None,
            "frames_kept": result["status"] != STATUS_OK,
            "ffmpeg": result.get("ffmpeg_version") or video.get("ffmpeg"),
            "encoded_utc": datetime.now(timezone.utc).isoformat(),
            "encode_log": ENCODE_LOG_NAME if result["status"] != STATUS_OK else None,
            "stderr": result.get("stderr"),
        }
    )
    if result.get("frame_count") is not None:
        video["frame_count"] = result["frame_count"]
    video["pts_max_error_sec"] = result.get("pts_max_error_sec")
    manifest["video"] = video
    manifest.setdefault("format", "rm_rcm_session_v1")
    manifest["take_id"] = manifest.get("take_id") or os.path.basename(take_dir)
    manifest["reencoded_utc"] = datetime.now(timezone.utc).isoformat()

    if result["status"] == STATUS_OK:
        shutil.rmtree(frame_dir, ignore_errors=True)
        concat_path = os.path.join(take_dir, "frames.txt")
        try:
            os.unlink(concat_path)
        except OSError:
            pass
        log_path = os.path.join(take_dir, ENCODE_LOG_NAME)
        try:
            os.unlink(log_path)
        except OSError:
            pass
        manifest["frames_removed_after_encode"] = True

    write_manifest(take_dir, manifest)
    return {**result, "take_dir": take_dir, "manifest": manifest}


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Encode video.mp4 for a take that kept its JPEG frames."
    )
    parser.add_argument("take_dir", help="take directory under data/sessions/")
    arguments = parser.parse_args(argv)
    result = encode_take(arguments.take_dir)
    if result["status"] == STATUS_OK:
        print(f"encoded {os.path.join(result['take_dir'], VIDEO_NAME)}")
        return 0
    print(f"{result['status']}: {result.get('error') or result.get('stderr') or ''}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
