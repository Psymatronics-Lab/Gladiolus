"""Camera calibration from a recording of a checkerboard, for better SLAM.

1. Print a checkerboard (e.g. 9x6 inner corners) and measure one square.
2. Record with receiver.py or viewer.py --record while moving the board around
   in front of the camera: near and far, all corners of the image, tilted.
3. uv run software/slam/calibrate.py recordings/<dir> --cam 0 --board 9x6 --square 0.025

Writes (or updates) calib.json, which viewer.py --slam and slam.py read with --calib.
The calibration is for the images as they arrive (e.g. 320x240): if you change
output_size on the UNO Q, calibrate again.
"""
from __future__ import annotations

import argparse
import glob
import json
import os

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--board", default="9x6", help="inner corners, columns x rows")
    ap.add_argument("--square", type=float, default=0.025, help="square size in metres")
    ap.add_argument("--max-images", type=int, default=40)
    ap.add_argument("--out", default="calib.json")
    args = ap.parse_args()

    cols, rows = (int(v) for v in args.board.lower().split("x"))
    obj = np.zeros((cols * rows, 3), np.float32)
    obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * args.square

    paths = sorted(glob.glob(os.path.join(args.recording, f"cam{args.cam}", "*.jpg")))
    if not paths:
        raise SystemExit(f"no images in {args.recording}/cam{args.cam}")
    found, size = [], None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
    for p in paths:
        gray = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        size = gray.shape[::-1]
        ok, corners = cv2.findChessboardCorners(gray, (cols, rows),
                                                cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            found.append(cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), crit))
    print(f"board found in {len(found)} of {len(paths)} images")
    if len(found) < 8:
        raise SystemExit("need at least 8 good views: move the board around more slowly, or check --board")
    # spread the chosen views over the whole recording
    pick = np.linspace(0, len(found) - 1, min(args.max_images, len(found))).astype(int)
    imgp = [found[i] for i in pick]
    rms, K, dist, _, _ = cv2.calibrateCamera([obj] * len(imgp), imgp, size, None, None)
    print(f"reprojection error {rms:.3f} px (below ~0.5 is good)")
    print("K =\n", K.round(2), "\ndist =", dist.ravel().round(4))
    hfov = np.degrees(2 * np.arctan(size[0] / (2 * K[0, 0])))
    print(f"horizontal field of view about {hfov:.1f} deg (use --hfov {hfov:.0f} without a calibration file)")

    data = {}
    if os.path.exists(args.out):
        with open(args.out) as f:
            data = json.load(f)
    data[f"cam{args.cam}"] = {"K": K.tolist(), "dist": dist.ravel().tolist(), "size": list(size), "rms": rms}
    with open(args.out, "w") as f:
        json.dump(data, f, indent=2)
    print(f"saved cam{args.cam} to {args.out}")


if __name__ == "__main__":
    main()
