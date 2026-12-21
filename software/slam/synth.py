"""Writes a synthetic Gladiolus recording for testing slam.py and viewer.py
without the hardware: a textured room, a head walking a figure-eight while
looking around, the two ear cameras, an IMU mounted at an odd angle, and a
tone on the left audio channel.

    uv run software/slam/synth.py recordings/synth [--seconds 60] [--hfov 75]

The folder has the same layout the receiver records (cam0/, cam1/, pose.csv,
audio.wav, hello.json), plus ground_truth.csv with cam0's true position.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import wave

import cv2
import numpy as np

from slam import rot_to_quat

ROOM = np.array([[-3.0, 3.0], [-3.0, 3.0], [0.0, 2.6]])  # x, y, z bounds (z up), metres
TEX = 2048       # texture size, pixels
TILE_M = 6.0     # metres per texture repeat (= room size: no repeats)


def make_texture(rng):
    t = rng.integers(90, 170, (TEX // 8, TEX // 8, 3)).astype(np.uint8)
    t = cv2.resize(t, (TEX, TEX), interpolation=cv2.INTER_CUBIC)
    for _ in range(700):
        c = tuple(int(v) for v in rng.integers(0, 256, 3))
        kind = rng.integers(0, 4)
        p = tuple(int(v) for v in rng.integers(0, TEX, 2))
        if kind == 0:
            q = tuple(int(v) for v in rng.integers(0, TEX, 2))
            cv2.rectangle(t, p, q, c, -1 if rng.random() < 0.6 else 3)
        elif kind == 1:
            cv2.circle(t, p, int(rng.integers(8, 60)), c, -1 if rng.random() < 0.6 else 3)
        elif kind == 2:
            q = tuple(int(v) for v in rng.integers(0, TEX, 2))
            cv2.line(t, p, q, c, int(rng.integers(2, 7)))
        else:
            txt = "".join(chr(int(rng.integers(65, 91))) for _ in range(3))
            cv2.putText(t, txt, p, cv2.FONT_HERSHEY_SIMPLEX, float(rng.uniform(1, 3)), c, 3)
    return cv2.GaussianBlur(t, (3, 3), 0)


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# head frame: x right, y forward, z up. camera frame: x right, y down, z forward.
R_HEAD_CAM = np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])
EARS = [(-0.09, np.radians(-6)), (0.09, np.radians(6))]  # (x offset, outward yaw) for cam0, cam1


def head_pose(t, period=40.0):
    w = 2 * math.pi / period
    p = np.array([1.6 * math.sin(w * t), 1.0 * math.sin(2 * w * t), 1.6 + 0.03 * math.sin(9 * t)])
    v = np.array([1.6 * w * math.cos(w * t), 2.0 * w * math.cos(2 * w * t)])
    heading = math.atan2(-v[0], v[1])
    yaw = heading + math.radians(25) * math.sin(0.5 * t)
    pitch = math.radians(8) * math.sin(0.33 * t)
    roll = math.radians(3) * math.sin(0.7 * t)
    return p, rot_z(yaw) @ rot_x(pitch) @ rot_y(roll)


def camera_pose(t, cam):
    p, R_wh = head_pose(t)
    dx, toe = EARS[cam]
    C = p + R_wh @ np.array([dx, 0.02, 0.0])
    return C, R_wh @ rot_z(toe) @ R_HEAD_CAM


class Renderer:
    def __init__(self, K, size, seed=1):
        rng = np.random.default_rng(seed)
        self.tex = [make_texture(rng) for _ in range(6)]
        self.K = K
        self.w, self.h = size
        u, v = np.meshgrid(np.arange(self.w) + 0.0, np.arange(self.h) + 0.0)
        self.rays_c = np.stack([u, v, np.ones_like(u)], -1) @ np.linalg.inv(K).T

    def render(self, C, R_wc):
        d = self.rays_c @ R_wc.T
        best_t = np.full(d.shape[:2], np.inf)
        face = np.full(d.shape[:2], -1)
        for axis in range(3):
            for side in range(2):
                with np.errstate(divide="ignore", invalid="ignore"):
                    t = (ROOM[axis, side] - C[axis]) / d[..., axis]
                ok = (t > 0) & (t < best_t)
                best_t[ok] = t[ok]
                face[ok] = axis * 2 + side
        P = C + d * best_t[..., None]
        out = np.zeros((self.h, self.w, 3), np.uint8)
        for f in range(6):
            m = face == f
            if not m.any():
                continue
            axis = f // 2
            a, b = [i for i in range(3) if i != axis]
            mx = (np.mod(P[..., a], TILE_M) / TILE_M * TEX).astype(np.float32)
            my = (np.mod(P[..., b], TILE_M) / TILE_M * TEX).astype(np.float32)
            img = cv2.remap(self.tex[f], mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
            out[m] = img[m]
        shade = np.clip(1.25 - 0.09 * best_t, 0.45, 1.0)[..., None]
        return np.clip(out * shade, 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--fps", type=float, default=5.0)
    ap.add_argument("--hfov", type=float, default=75.0)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()

    out_size, cap_size = (320, 240), (1280, 720)
    w, h = out_size
    fx = w / (2 * math.tan(math.radians(args.hfov) / 2))
    fy = fx * (h / cap_size[1]) / (w / cap_size[0])  # same squash as the UNO Q's resize
    K = np.array([[fx, 0, w / 2], [0, fy, h / 2], [0, 0, 1]])
    ren = Renderer(K, out_size, args.seed)
    rng = np.random.default_rng(args.seed + 1)
    t0 = 1797800000.0
    os.makedirs(args.out, exist_ok=True)

    # cameras + ground truth
    seq = 0
    gt_rows = []
    n_frames = int(args.seconds * args.fps)
    for cam in (0, 1):
        os.makedirs(os.path.join(args.out, f"cam{cam}"), exist_ok=True)
    for k in range(n_frames):
        for cam in (0, 1):
            t = k / args.fps + 0.05 * cam + rng.uniform(0, 0.01)
            C, R_wc = camera_pose(t, cam)
            img = ren.render(C, R_wc)
            img = cv2.GaussianBlur(img, (3, 3), 0.6)
            img = np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
            seq += 1
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            with open(os.path.join(args.out, f"cam{cam}", f"{seq:08d}_{t0 + t:.3f}.jpg"), "wb") as f:
                f.write(jpg.tobytes())
            if cam == 0:
                gt_rows.append([f"{t0 + t:.3f}", *C.round(5), *rot_to_quat(R_wc).round(6)])
        if k % 50 == 0:
            print(f"frame {k}/{n_frames}")
    with open(os.path.join(args.out, "ground_truth.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t", "x", "y", "z", "qw", "qx", "qy", "qz"])
        wr.writerows(gt_rows)

    # IMU at 100 Hz: mounted rotated in the head, its own world yaw, slow yaw drift and noise
    R_head_body = rot_z(math.radians(90)) @ rot_x(math.radians(12))
    R_imu_world = rot_z(math.radians(37))
    with open(os.path.join(args.out, "pose.csv"), "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(["t_host", "t_nano_us", "yaw", "pitch", "roll", "ax", "ay", "az", "qw", "qx", "qy", "qz",
                     "gx", "gy", "gz", "accuracy"])
        for i in range(int(args.seconds * 100)):
            t = i / 100
            _, R_wh = head_pose(t)
            noise = rot_z(rng.normal(0, 0.003)) @ rot_x(rng.normal(0, 0.003)) @ rot_y(rng.normal(0, 0.003))
            drift = rot_z(math.radians(0.5) * t / 60)
            R = drift @ R_imu_world @ R_wh @ R_head_body @ noise
            q = rot_to_quat(R)
            yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
            pitch = math.degrees(math.asin(-np.clip(R[2, 0], -1, 1)))
            roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
            g = R.T @ np.array([0, 0, 9.81])
            wr.writerow([f"{t0 + t:.6f}", int(t * 1e6), round(yaw, 3), round(pitch, 3), round(roll, 3),
                         *g.round(4), *q.round(6), 0.0, 0.0, 0.0, 0.0])

    # audio: 16 kHz stereo, a pulsing 440 Hz tone on the left, silence on the right
    rate = 16000
    tt = np.arange(int(args.seconds * rate)) / rate
    left = 0.25 * np.sin(2 * np.pi * 440 * tt) * (0.5 + 0.5 * np.sin(2 * np.pi * 0.5 * tt))
    pcm = np.zeros((len(tt), 2), np.int16)
    pcm[:, 0] = (left * 32767).astype(np.int16)
    with wave.open(os.path.join(args.out, "audio.wav"), "wb") as wv:
        wv.setnchannels(2)
        wv.setsampwidth(2)
        wv.setframerate(rate)
        wv.writeframes(pcm.tobytes())

    hello = {"app": "gladiolus", "synthetic": True, "output_size": list(out_size), "capture_size": list(cap_size),
             "fps": args.fps, "t_start": t0,
             "cameras": [{"id": 0, "name": "left", "roll_deg": 0.0}, {"id": 1, "name": "right", "roll_deg": 0.0}]}
    with open(os.path.join(args.out, "hello.json"), "w") as f:
        json.dump(hello, f, indent=2)
    print(f"wrote {args.out}: {n_frames} frames per camera, true K=\n{K.round(1)}")


if __name__ == "__main__":
    main()
