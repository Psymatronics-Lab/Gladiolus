"""Turns a recording's camera frames into an MP4 video, with its audio.

    uv run Software/conversion/make_video.py recordings/<dir>              # both cameras side by side
    uv run Software/conversion/make_video.py recordings/<dir> --cam 0      # one camera
    uv run Software/conversion/make_video.py recordings/*/ --no-audio      # several, silent

Writes video.mp4 (or video_cam<N>.mp4) into the recording folder. Frames are
placed by the time the UNO Q stamped on them, so a dropped frame shows as the
previous one held, not as the video speeding up. Audio is audio_enhanced.wav
when it exists (see enhance_audio.py), else audio.wav; it is assumed to start
with the first pose or image message, which is within a fraction of a second.
"""
from __future__ import annotations

import argparse
import csv
import glob
import os
import subprocess
import wave

import cv2
import numpy as np


def load_frames(rec: str, cam: int) -> list[tuple[float, str]]:
    """(t_host, path) per frame, oldest first. File names are <seq>_<t_host>.jpg."""
    frames = []
    for path in glob.glob(os.path.join(rec, f"cam{cam}", "*.jpg")):
        try:
            frames.append((float(os.path.basename(path)[:-4].split("_", 1)[1]), path))
        except (IndexError, ValueError):
            pass
    return sorted(frames)


def first_pose_time(rec: str) -> float | None:
    try:
        with open(os.path.join(rec, "pose.csv"), newline="") as f:
            rows = csv.reader(f)
            next(rows, None)
            row = next(rows, None)
            return float(row[0]) if row else None
    except (OSError, ValueError):
        return None


def make_video(rec: str, cams: list[int], fps: float, scale: float, audio: bool, ffmpeg: str) -> None:
    streams = {c: load_frames(rec, c) for c in cams}
    streams = {c: f for c, f in streams.items() if f}
    if not streams:
        print(f"{rec}: no camera frames, skipped")
        return
    cams = sorted(streams)

    starts = [f[0][0] for f in streams.values()]
    pose_t0 = first_pose_time(rec)
    t0 = min(starts + ([pose_t0] if pose_t0 else []))
    t_end = max(f[-1][0] for f in streams.values()) + 1 / fps

    wav = None
    if audio:
        for name in ("audio_enhanced.wav", "audio.wav"):
            if os.path.exists(os.path.join(rec, name)):
                wav = os.path.join(rec, name)
                break
    if wav:
        with wave.open(wav, "rb") as w:
            t_end = max(t_end, t0 + w.getnframes() / w.getframerate())

    first = cv2.imread(streams[cams[0]][0][1])
    h, w = first.shape[:2]
    cell = (int(round(w * scale / 2)) * 2, int(round(h * scale / 2)) * 2)  # H.264 wants even sizes
    size = (cell[0] * len(cams), cell[1])

    out = os.path.join(rec, "video.mp4" if len(cams) > 1 else f"video_cam{cams[0]}.mp4")
    cmd = [ffmpeg, "-y", "-loglevel", "error",
           "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{size[0]}x{size[1]}", "-r", f"{fps:g}", "-i", "-"]
    if wav:
        cmd += ["-i", wav]
    cmd += ["-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20"]
    if wav:
        cmd += ["-c:a", "aac", "-b:a", "128k"]
    cmd += [out]

    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    shown = {c: None for c in cams}  # current image per camera
    nxt = {c: 0 for c in cams}       # next frame index per camera
    n_out = int(np.ceil((t_end - t0) * fps))
    try:
        for k in range(n_out):
            t = t0 + k / fps
            canvas = np.zeros((size[1], size[0], 3), np.uint8)
            for i, c in enumerate(cams):
                frames = streams[c]
                latest = None
                while nxt[c] < len(frames) and frames[nxt[c]][0] <= t:
                    latest = frames[nxt[c]][1]
                    nxt[c] += 1
                if latest:
                    img = cv2.imread(latest)
                    if img is not None:
                        shown[c] = cv2.resize(img, cell, interpolation=cv2.INTER_LINEAR)
                if shown[c] is not None:
                    canvas[:, i * cell[0]:(i + 1) * cell[0]] = shown[c]
            proc.stdin.write(canvas.tobytes())
    finally:
        proc.stdin.close()
        proc.wait()
    if proc.returncode:
        raise SystemExit(f"{rec}: ffmpeg failed ({proc.returncode})")
    counts = ", ".join(f"cam{c} {len(streams[c])} frames" for c in cams)
    print(f"{out}: {n_out / fps:.1f} s at {fps:g} fps, {size[0]}x{size[1]}, {counts}, "
          f"audio: {os.path.basename(wav) if wav else 'none'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recordings", nargs="+", help="recording folders")
    ap.add_argument("--cam", type=int, help="only this camera (default: all, side by side)")
    ap.add_argument("--fps", type=float, default=10.0, help="output frame rate")
    ap.add_argument("--scale", type=float, default=2.0, help="output pixels per camera pixel")
    ap.add_argument("--no-audio", action="store_true", help="leave the audio out")
    args = ap.parse_args()

    import imageio_ffmpeg
    ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    for rec in args.recordings:
        rec = rec.rstrip("/\\")
        if not os.path.isdir(rec):
            print(f"{rec}: not a folder, skipped")
            continue
        cams = [args.cam] if args.cam is not None else sorted(
            int(d[3:]) for d in os.listdir(rec) if d.startswith("cam") and d[3:].isdigit())
        make_video(rec, cams, args.fps, args.scale, not args.no_audio, ffmpeg)


if __name__ == "__main__":
    main()
