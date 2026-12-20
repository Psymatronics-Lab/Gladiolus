"""Monocular keyframe visual SLAM for the Gladiolus ear cameras.

ORB features, two-view initialisation, PnP tracking against a local map,
triangulation of new points between keyframes, and local bundle adjustment.
The IMU is optional: once enough keyframes have turned the head, the rotation
between the IMU and the camera is estimated automatically. After that, the
IMU predicts the camera rotation between frames (which helps at 5 fps) and
tells the map which way is up.

Monocular SLAM has no absolute scale: map units are arbitrary (about 1 = the
typical scene depth at start-up) and can drift slowly.

Offline run over a recording (prints progress, and trajectory error if the
recording has ground_truth.csv, as written by synth.py):

    python slam.py RECORDING_DIR [--cam 0] [--calib calib.json] [--hfov 75] [--no-imu]

live.py uses the Slam class for the real-time web view.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import glob
import json
import math
import os
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import csr_matrix, vstack

# ------------------------------------------------------------------ geometry ----


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def exp_so3(w):
    return cv2.Rodrigues(np.asarray(w, np.float64).reshape(3, 1))[0]


def log_so3(R):
    return cv2.Rodrigues(np.asarray(R, np.float64))[0].ravel()


def nearest_rotation(M):
    U, _, Vt = np.linalg.svd(M)
    return U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt


def quat_to_rot(q):
    """(w, x, y, z) -> 3x3 rotation matrix."""
    w, x, y, z = np.asarray(q, np.float64) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """3x3 rotation matrix -> (w, x, y, z)."""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def slerp(q0, q1, a):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - a) * th) * q0 + math.sin(a * th) * q1) / math.sin(th)


def project(K, R, t, X):
    """World points (N,3) -> pixels (N,2) and depths (N,) for pose x_c = R X + t."""
    Xc = X @ R.T + t
    z = Xc[:, 2]
    zs = np.where(np.abs(z) > 1e-9, z, 1e-9)
    uv = np.empty((len(X), 2))
    uv[:, 0] = K[0, 0] * Xc[:, 0] / zs + K[0, 2]
    uv[:, 1] = K[1, 1] * Xc[:, 1] / zs + K[1, 2]
    return uv, z


def center(R, t):
    return -R.T @ t


# ------------------------------------------------------------------ camera ----


class CameraModel:
    """Pinhole intrinsics of the images SLAM receives, plus optional distortion."""

    def __init__(self, K, size, dist=None):
        self.size = (int(size[0]), int(size[1]))
        K = np.asarray(K, np.float64)
        self.maps = None
        if dist is not None and np.any(np.abs(np.asarray(dist)) > 1e-9):
            dist = np.asarray(dist, np.float64)
            newK, _ = cv2.getOptimalNewCameraMatrix(K, dist, self.size, 0)
            self.maps = cv2.initUndistortRectifyMap(K, dist, None, newK, self.size, cv2.CV_16SC2)
            K = newK
        self.K = K  # intrinsics of the undistorted image

    def undistort(self, img):
        if self.maps is None:
            return img
        return cv2.remap(img, self.maps[0], self.maps[1], cv2.INTER_LINEAR)

    @classmethod
    def guess(cls, out_size, hfov_deg=75.0, capture_size=(1280, 720)):
        """Intrinsics from a field-of-view guess. The UNO Q resizes the capture
        (e.g. 1280x720) to out_size (e.g. 320x240) without keeping the aspect
        ratio, so the pixels end up non-square: fy != fx."""
        w, h = out_size
        fx = w / (2 * math.tan(math.radians(hfov_deg) / 2))
        fy = fx * (h / capture_size[1]) / (w / capture_size[0])
        return cls([[fx, 0, w / 2], [0, fy, h / 2], [0, 0, 1]], out_size)

    @classmethod
    def from_calib(cls, path, cam_id):
        with open(path) as f:
            c = json.load(f)[f"cam{cam_id}"]
        return cls(c["K"], c["size"], c.get("dist"))


# ---------------------------------------------------------------- features ----


class OrbExtractor:
    """ORB keypoints spread evenly over the image. The 320x240 frames are
    upscaled first so that ORB's border and patch sizes cost less of the image."""

    def __init__(self, n_features=800, upscale=2.0, grid=(8, 6)):
        self.n = n_features
        self.up = upscale
        self.grid = grid
        self.orb = cv2.ORB_create(nfeatures=n_features * 4, scaleFactor=1.2, nlevels=6,
                                  edgeThreshold=31, patchSize=31, fastThreshold=7)
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))

    def __call__(self, gray):
        img = cv2.resize(gray, None, fx=self.up, fy=self.up, interpolation=cv2.INTER_LINEAR)
        img = self.clahe.apply(img)
        kps = self.orb.detect(img, None)
        empty = (np.zeros((0, 2), np.float32), np.zeros((0, 32), np.uint8))
        if not kps:
            return empty
        pts = np.array([k.pt for k in kps])
        resp = np.array([k.response for k in kps])
        h, w = img.shape[:2]
        gx, gy = self.grid
        cell = (np.minimum((pts[:, 1] * gy / h).astype(int), gy - 1) * gx
                + np.minimum((pts[:, 0] * gx / w).astype(int), gx - 1))
        order = np.lexsort((-resp, cell))
        cs = cell[order]
        starts = np.r_[0, np.flatnonzero(np.diff(cs)) + 1]
        rank = np.arange(len(order)) - np.repeat(starts, np.diff(np.r_[starts, len(order)]))
        per_cell = max(2, int(math.ceil(1.5 * self.n / (gx * gy))))
        keep = order[rank < per_cell]
        keep = keep[np.argsort(-resp[keep])][: self.n]
        sel, desc = self.orb.compute(img, [kps[i] for i in keep])
        if desc is None or not sel:
            return empty
        pts = (np.array([k.pt for k in sel], np.float32) + 0.5) / self.up - 0.5
        return pts.astype(np.float32), desc


_BF = cv2.BFMatcher(cv2.NORM_HAMMING)
MAX_DESC_DIST = 64


def match_desc(d1, d2, ratio=0.8, mask=None, max_dist=MAX_DESC_DIST):
    """Ratio-tested, one-to-one matches. Returns index arrays (i1 into d1, i2 into d2)."""
    none = (np.zeros(0, int), np.zeros(0, int))
    if d1 is None or d2 is None or len(d1) == 0 or len(d2) == 0:
        return none
    knn = _BF.knnMatch(d1, d2, k=2, mask=mask) if mask is not None else _BF.knnMatch(d1, d2, k=2)
    i1, i2, dd = [], [], []
    for m in knn:
        if not m:
            continue
        a = m[0]
        if a.distance >= max_dist:
            continue
        if len(m) > 1 and a.distance >= ratio * m[1].distance:
            continue
        i1.append(a.queryIdx)
        i2.append(a.trainIdx)
        dd.append(a.distance)
    if not i1:
        return none
    i1, i2, dd = np.array(i1), np.array(i2), np.array(dd)
    order = np.argsort(dd, kind="stable")
    _, first = np.unique(i2[order], return_index=True)  # one query per train point
    keep = order[first]
    return i1[keep], i2[keep]


# --------------------------------------------------------------------- IMU ----


class ImuBuffer:
    """Recent IMU orientations (quaternions) by time; thread-safe."""

    def __init__(self, maxlen=3000):
        self.lock = threading.Lock()
        self.t: list[float] = []
        self.q: list[np.ndarray] = []
        self.maxlen = maxlen

    def add(self, t, q):
        q = np.asarray(q, np.float64)
        if not np.all(np.isfinite(q)) or np.linalg.norm(q) < 0.5:
            return
        with self.lock:
            if self.t and t <= self.t[-1]:
                return
            self.t.append(t)
            self.q.append(q / np.linalg.norm(q))
            if len(self.t) > self.maxlen:
                del self.t[: len(self.t) - self.maxlen]
                del self.q[: len(self.q) - self.maxlen]

    def rotation_at(self, t, max_gap=0.15):
        with self.lock:
            if not self.t:
                return None
            i = bisect.bisect_left(self.t, t)
            if i == 0:
                return quat_to_rot(self.q[0]) if self.t[0] - t < max_gap else None
            if i == len(self.t):
                return quat_to_rot(self.q[-1]) if t - self.t[-1] < max_gap else None
            t0, t1 = self.t[i - 1], self.t[i]
            if t1 - t0 > 2 * max_gap:
                return None
            a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
            return quat_to_rot(slerp(self.q[i - 1], self.q[i], a))


class HandEye:
    """Rotation between IMU and camera, from pairs of keyframes.

    For keyframes i, j the camera's relative rotation (from SLAM) and the IMU's
    relative rotation (from its quaternions) are the same rotation seen in two
    frames, so their rotation axes satisfy a_cam = X a_imu. X is solved by SVD
    (Kabsch). Both quaternion conventions (world-from-body and body-from-world)
    are tried and the one that fits is kept. Needs turns about at least two
    different axes (e.g. yaw and pitch) of more than ~6 degrees.
    """

    def __init__(self):
        self.samples: list[tuple[np.ndarray, np.ndarray]] = []  # (R_wc from SLAM, R from IMU)
        self.X = None        # camera-from-IMU-body rotation
        self.inverse = False
        self.err_deg = None
        self.pairs = 0
        self.A = None        # SLAM world -> IMU world (z up)

    def add(self, R_wc, R_imu):
        self.samples.append((R_wc, R_imu))
        if len(self.samples) > 60:
            self.samples.pop(0)

    def _imu_world(self, R_imu):
        return R_imu.T if self.inverse else R_imu

    def imu_relative(self, Ra, Rb, inverse=None):
        inverse = self.inverse if inverse is None else inverse
        return Ra @ Rb.T if inverse else Ra.T @ Rb

    def camera_relative(self, R_imu_a, R_imu_b):
        """Camera rotation from time a to b, in camera-a coordinates."""
        return self.X @ self.imu_relative(R_imu_a, R_imu_b) @ self.X.T

    def solve(self):
        best = None
        S = self.samples
        for inverse in (False, True):
            ac, ab, w = [], [], []
            for i in range(len(S)):
                # nearby keyframes only, so SLAM's slow rotation drift doesn't spoil the fit
                for j in range(i + 1, min(i + 16, len(S))):
                    rc = log_so3(S[i][0].T @ S[j][0])
                    rb = log_so3(self.imu_relative(S[i][1], S[j][1], inverse))
                    tc, tb = np.linalg.norm(rc), np.linalg.norm(rb)
                    if min(tc, tb) < math.radians(6) or abs(tc - tb) > math.radians(3):
                        continue
                    ac.append(rc / tc)
                    ab.append(rb / tb)
                    w.append(min(tc, tb))
            if len(ac) < 15:
                continue
            ac, ab, w = np.array(ac), np.array(ab), np.array(w)
            H = (ab * w[:, None]).T @ ac
            U, s, Vt = np.linalg.svd(H)
            if s[1] < 0.003 * s[0]:
                continue  # all turns about exactly one axis: the rest of X is undetermined
            # Mostly-yaw data still gives a usable X: rotations about that axis are
            # predicted correctly, and so is the direction of gravity.
            X = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
            err = math.degrees(float(np.mean(np.arccos(np.clip(np.sum((ab @ X.T) * ac, 1), -1, 1)))))
            if best is None or err < best[0]:
                best = (err, X, inverse, len(ac))
        if best is None or best[0] > 4:
            return False
        self.err_deg, self.X, self.inverse, self.pairs = best
        # A maps SLAM world to IMU world: A R_wc = R_wb R_bc, and R_bc = X^T
        M = sum(self._imu_world(Ri) @ self.X.T @ Rc.T for Rc, Ri in self.samples)
        self.A = nearest_rotation(M)
        return True


# ---------------------------------------------------------------- the map ----


class Frame:
    __slots__ = ("id", "idx", "ts", "kps", "desc", "img", "R", "tvec", "mp", "imu_R", "n_tracked")

    def __init__(self, idx, ts, kps, desc, img, imu_R):
        self.id = -1  # keyframe id once it becomes one
        self.idx = idx
        self.ts = ts
        self.kps = kps
        self.desc = desc
        self.img = img
        self.imu_R = imu_R
        self.R = np.eye(3)
        self.tvec = np.zeros(3)
        self.mp = np.full(len(kps), -1, np.int64)  # map point id per keypoint
        self.n_tracked = 0

    @property
    def C(self):
        return center(self.R, self.tvec)


class MapPoint:
    __slots__ = ("id", "X", "desc", "obs", "color", "visible", "found")

    def __init__(self, pid, X, desc, color):
        self.id = pid
        self.X = X
        self.desc = desc
        self.obs: dict[int, int] = {}  # keyframe id -> keypoint index
        self.color = color
        self.visible = 1
        self.found = 1


@dataclass
class SlamConfig:
    n_features: int = 800
    upscale: float = 2.0
    init_min_matches: int = 60
    init_min_parallax_deg: float = 1.0
    search_radius_px: float = 20.0
    track_min_inliers: int = 20
    reproj_px: float = 3.0
    local_kfs: int = 6
    lost_reset_s: float = 5.0
    predict_s: float = 1.0
    use_imu: bool = True


# ------------------------------------------------------------------- SLAM ----


class Slam:
    def __init__(self, cam: CameraModel, cfg: SlamConfig | None = None):
        self.cam = cam
        self.K = cam.K
        self.Kinv = np.linalg.inv(self.K)
        self.cfg = cfg or SlamConfig()
        self.extract = OrbExtractor(self.cfg.n_features, self.cfg.upscale)
        self.imu = ImuBuffer()
        self.frame_idx = 0
        self.resets = -1
        self.segments: list[list] = []  # trajectories of maps that were reset
        self.traj: list = []
        self.reset()

    # ------------------------------------------------------------ public ----
    def reset(self):
        if len(self.traj) > 2:
            self.segments.append(self.traj)
        self.kfs: OrderedDict[int, Frame] = OrderedDict()
        self.points: dict[int, MapPoint] = {}
        self.next_kf = 0
        self.next_pt = 0
        self.state = "INIT"
        self.init_ref: Frame | None = None
        self.last: Frame | None = None
        self.prev: Frame | None = None
        self.lost_since = None
        self.traj: list[tuple[float, np.ndarray, np.ndarray]] = []  # (ts, C, R_wc)
        self.handeye = HandEye()
        self.map_version = 0
        self.last_inliers = 0
        self.last_ms = 0.0
        self.resets += 1

    def add_imu(self, t, q_wxyz):
        if self.cfg.use_imu:
            self.imu.add(t, q_wxyz)

    def process(self, img_bgr, ts):
        """Feed one camera frame. Returns the keypoints for display:
        (kps (N,2), tracked mask (N,))."""
        t0 = time.perf_counter()
        img = self.cam.undistort(img_bgr)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        kps, desc = self.extract(gray)
        imu_R = self.imu.rotation_at(ts) if self.cfg.use_imu else None
        f = Frame(self.frame_idx, ts, kps, desc, img, imu_R)
        self.frame_idx += 1

        if self.state == "INIT":
            self._try_init(f)
        elif self.state == "TRACKING":
            if self._track(f):
                self._after_tracked(f)
            elif len(self.kfs) < 4:
                self.reset()  # a map this young that loses track is not worth keeping
            else:
                self.state = "LOST"
                self.lost_since = ts
        elif self.state == "LOST":
            if self._recover_with_imu(f) or self._relocalize(f):
                self.state = "TRACKING"
                self.lost_since = None
                self.prev = None
                self._after_tracked(f)
            elif ts - self.lost_since > self.cfg.lost_reset_s:
                self.reset()
        self.last_ms = (time.perf_counter() - t0) * 1000
        return f.kps, f.mp >= 0

    # -------------------------------------------------------------- init ----
    def _try_init(self, f):
        if len(f.kps) < 100:
            return
        ref = self.init_ref
        if ref is None or f.ts - ref.ts > 4.0:
            self.init_ref = f
            return
        i1, i2 = match_desc(ref.desc, f.desc, 0.75)
        if len(i1) < self.cfg.init_min_matches:
            if len(i1) < self.cfg.init_min_matches // 2:
                self.init_ref = f  # too different: start over from here
            return
        p1, p2 = ref.kps[i1].astype(np.float64), f.kps[i2].astype(np.float64)
        if np.median(np.linalg.norm(p1 - p2, axis=1)) < 2.0:
            return  # the camera hasn't moved
        try:
            E, inl = cv2.findEssentialMat(p1, p2, self.K, cv2.RANSAC, 0.999, 1.0)
            if E is None or E.shape[0] < 3:
                return
            _, R, t, mask, X4 = cv2.recoverPose(E[:3], p1, p2, self.K, distanceThresh=100.0, mask=inl.copy())
        except cv2.error:
            return  # degenerate geometry
        good = mask.ravel() > 0
        if good.sum() < self.cfg.init_min_matches * 0.8:
            return
        t = t.ravel()
        X = (X4[:3] / X4[3]).T
        # parallax between the two viewing rays of each point
        C2 = center(R, t)
        r1 = X / np.linalg.norm(X, axis=1, keepdims=True)
        r2 = X - C2
        r2 /= np.linalg.norm(r2, axis=1, keepdims=True)
        par = np.degrees(np.arccos(np.clip(np.sum(r1 * r2, 1), -1, 1)))
        uv1, z1 = project(self.K, np.eye(3), np.zeros(3), X)
        uv2, z2 = project(self.K, R, t, X)
        e = np.maximum(np.linalg.norm(uv1 - p1, axis=1), np.linalg.norm(uv2 - p2, axis=1))
        good &= (z1 > 0) & (z2 > 0) & (e < 2.0) & np.all(np.isfinite(X), 1)
        if good.sum() < self.cfg.init_min_matches * 0.8:
            return
        if np.median(par[good]) < self.cfg.init_min_parallax_deg:
            return  # mostly rotation so far: wait for more translation

        s = 1.0 / np.median(z1[good])  # map unit = median scene depth
        X *= s
        t *= s
        ref.R, ref.tvec = np.eye(3), np.zeros(3)
        f.R, f.tvec = R, t
        for fr in (ref, f):
            fr.id = self.next_kf
            self.next_kf += 1
            self.kfs[fr.id] = fr
        for a, b, Xi in zip(i1[good], i2[good], X[good]):
            pid = self._new_point(Xi, f.desc[b], ref, a)
            self.points[pid].obs[ref.id] = a
            self.points[pid].obs[f.id] = b
            ref.mp[a] = pid
            f.mp[b] = pid
        self._local_ba(iters=20)
        # renormalise the scale after BA
        Xs = np.array([p.X for p in self.points.values()])
        if len(Xs) < 30:
            self.reset()
            return
        z = (Xs @ ref.R.T + ref.tvec)[:, 2]
        s = 1.0 / np.median(z)
        for p in self.points.values():
            p.X = p.X * s
        for kf in self.kfs.values():
            kf.tvec = kf.tvec * s
        for kf in self.kfs.values():
            kf.n_tracked = int((kf.mp >= 0).sum())
            kf.img = None
            self._add_handeye(kf)
        self.state = "TRACKING"
        self.prev, self.last = ref, f
        self.traj = [(ref.ts, ref.C, ref.R.T), (f.ts, f.C, f.R.T)]
        self.init_ref = None
        self.map_version += 1

    # ---------------------------------------------------------- tracking ----
    def _predict(self, f):
        last, prev = self.last, self.prev
        R, t = last.R.copy(), last.tvec.copy()
        if prev is not None and (f.ts - last.ts) < 3 * max(last.ts - prev.ts, 0.05) + 0.1:
            dR = last.R @ prev.R.T
            dt = last.tvec - dR @ prev.tvec
            R, t = dR @ last.R, dR @ last.tvec + dt
        if self.handeye.X is not None and last.imu_R is not None and f.imu_R is not None:
            C = center(R, t)
            Crel = self.handeye.camera_relative(last.imu_R, f.imu_R)
            R = Crel.T @ last.R
            t = -R @ C
        return R, t

    def _local_map(self, max_points=15000):
        """Map points to search for: all of them (most recent first, up to
        max_points). _search keeps only those that project into the image, so
        turning back towards an area seen earlier finds its old points."""
        pts = list(self.points.values())[-max_points:]
        if not pts:
            return np.zeros(0, np.int64), np.zeros((0, 3)), np.zeros((0, 32), np.uint8)
        pids = np.array([p.id for p in pts], np.int64)
        X = np.array([p.X for p in pts])
        D = np.array([p.desc for p in pts])
        return pids, X, D

    def _search(self, f, X, D, R, t, radius):
        """Match map points to keypoints near where they project."""
        if len(f.kps) == 0 or len(X) == 0:
            return np.zeros(0, int), np.zeros(0, int), np.zeros(len(X), bool)
        uv, z = project(self.K, R, t, X)
        w, h = self.cam.size
        vis = (z > 1e-3) & (uv[:, 0] > -5) & (uv[:, 0] < w + 5) & (uv[:, 1] > -5) & (uv[:, 1] < h + 5)
        idx = np.flatnonzero(vis)
        if len(idx) == 0:
            return np.zeros(0, int), np.zeros(0, int), vis
        d2 = ((uv[idx, None, :] - f.kps[None, :, :]) ** 2).sum(-1)
        mask = (d2 < radius * radius).astype(np.uint8)
        a, b = match_desc(D[idx], f.desc, 0.85, mask=mask)
        return idx[a], b, vis

    def _pose_from(self, X, uv, R0, t0, use_guess):
        if len(X) < 8:
            return None
        rvec0 = cv2.Rodrigues(R0)[0]
        try:
            ok, rvec, tvec, inl = cv2.solvePnPRansac(
                X.astype(np.float64), uv.astype(np.float64), self.K, None, rvec0.copy(),
                t0.reshape(3, 1).astype(np.float64).copy(), useExtrinsicGuess=use_guess,
                iterationsCount=200, reprojectionError=4.0, confidence=0.995,
                flags=cv2.SOLVEPNP_ITERATIVE if use_guess else cv2.SOLVEPNP_EPNP)
        except cv2.error:
            return None
        if not ok or inl is None or len(inl) < 8:
            return None
        return cv2.Rodrigues(rvec)[0], tvec.ravel()

    def _refine(self, X, uv, R, t):
        rvec, tvec = cv2.Rodrigues(R)[0], t.reshape(3, 1).copy()
        for thr in (6.0, self.cfg.reproj_px):
            p, z = project(self.K, cv2.Rodrigues(rvec)[0], tvec.ravel(), X)
            inl = (z > 0) & (np.linalg.norm(p - uv, axis=1) < thr)
            if inl.sum() < 6:
                return R, t, inl
            rvec, tvec = cv2.solvePnPRefineLM(X[inl].astype(np.float64), uv[inl].astype(np.float64),
                                              self.K, None, rvec, tvec)
        R, t = cv2.Rodrigues(rvec)[0], tvec.ravel()
        p, z = project(self.K, R, t, X)
        return R, t, (z > 0) & (np.linalg.norm(p - uv, axis=1) < self.cfg.reproj_px)

    def _track(self, f, guess=None, gate=None):
        pids, X, D = self._local_map()
        if len(pids) < 20 or len(f.kps) < 20:
            return False
        R0, t0 = guess if guess is not None else self._predict(f)
        radius = self.cfg.search_radius_px if guess is None else 10.0
        a, b, _ = self._search(f, X, D, R0, t0, radius)
        use_guess = True
        if len(a) < 30:  # prediction was off: fall back to matching without it
            recent = slice(-3000, None)  # the newest points are the likeliest to be in view
            a, b = match_desc(D[recent], f.desc, 0.75)
            a = a + max(len(D) - 3000, 0)
            use_guess = False
        pose = self._pose_from(X[a], f.kps[b], R0, t0, use_guess)
        if pose is None:
            return self._track_with_imu_rotation(f, pids, X, D, R0, t0)
        R, t = pose
        # a second, tighter search from the new pose finds more matches
        a, b, vis = self._search(f, X, D, R, t, 6.0)
        if len(a) < self.cfg.track_min_inliers:
            return False
        R, t, inl = self._refine(X[a], f.kps[b], R, t)
        if gate is None:
            gate = guess is None
        if inl.sum() < self.cfg.track_min_inliers or (gate and not self._plausible(center(R, t))):
            return self._track_with_imu_rotation(f, pids, X, D, R0, t0)
        f.R, f.tvec = R, t
        f.mp[:] = -1
        f.mp[b[inl]] = pids[a[inl]]
        for p in pids[vis]:
            self.points[p].visible += 1
        for p in pids[a[inl]]:
            self.points[p].found += 1
        self.last_inliers = int(inl.sum())
        return True

    def _plausible(self, C):
        """A head can't move more than about half the scene depth in one frame:
        such a jump is a wrong pose, not motion."""
        if self.last is None:
            return True
        return np.linalg.norm(C - self.last.C) < 0.5 * self._median_depth(next(reversed(self.kfs.values())))

    def _imu_rotation(self, f):
        """Camera rotation (world->camera) for frame f from the IMU, if calibrated."""
        last = self.last
        if self.handeye.X is None or last is None or last.imu_R is None or f.imu_R is None:
            return None
        return self.handeye.camera_relative(last.imu_R, f.imu_R).T @ last.R

    def _track_with_imu_rotation(self, f, pids, X, D, R0, t0):
        """Fallback when too few points are matched for a full pose (typically a
        fast turn towards an unmapped area): take the rotation from the IMU and
        solve only the 3 translation unknowns, which needs far fewer points."""
        R = self._imu_rotation(f)
        if R is None:
            return False
        t = t0 if R0 is None else -R @ center(R0, t0)
        a, b, vis = self._search(f, X, D, R, t, 12.0)
        if len(a) < 8:
            return False
        xn = (np.c_[f.kps[b], np.ones(len(b))] @ self.Kinv.T)[:, :2]
        Xr = X[a] @ R.T
        inl = np.ones(len(a), bool)
        for thr in (8.0, 5.0, self.cfg.reproj_px):
            if inl.sum() < 6:
                return False
            # x (Xr_z + tz) = Xr_x + tx  ->  tx - x tz = x Xr_z - Xr_x   (and the same for y)
            A = np.zeros((2 * inl.sum(), 3))
            rhs = np.zeros(2 * inl.sum())
            xi, Xi = xn[inl], Xr[inl]
            A[0::2, 0], A[0::2, 2], rhs[0::2] = 1, -xi[:, 0], xi[:, 0] * Xi[:, 2] - Xi[:, 0]
            A[1::2, 1], A[1::2, 2], rhs[1::2] = 1, -xi[:, 1], xi[:, 1] * Xi[:, 2] - Xi[:, 1]
            t = np.linalg.lstsq(A, rhs, rcond=None)[0]
            uv, z = project(self.K, R, t, X[a])
            inl = (z > 0) & (np.linalg.norm(uv - f.kps[b], axis=1) < thr)
        if inl.sum() < 12 or not self._plausible(center(R, t)):
            return False
        f.R, f.tvec = R, t
        f.mp[:] = -1
        f.mp[b[inl]] = pids[a[inl]]
        for p in pids[a[inl]]:
            self.points[p].found += 1
        self.last_inliers = int(inl.sum())
        return True

    def _recover_with_imu(self, f):
        """While lost, the IMU still knows the rotation: look for the map around
        the last known position, turned the way the IMU says."""
        R = self._imu_rotation(f)
        if R is None:
            return False
        return self._track(f, guess=(R, -R @ self.last.C), gate=True) and self.last_inliers >= 25

    def _relocalize(self, f):
        if not self.points or len(f.kps) < 30:
            return False
        pids = np.array(list(self.points), np.int64)
        X = np.array([self.points[p].X for p in pids])
        D = np.array([self.points[p].desc for p in pids])
        a, b = match_desc(D, f.desc, 0.75)
        if len(a) < 30:
            return False
        pose = self._pose_from(X[a], f.kps[b], np.eye(3), np.zeros(3), False)
        if pose is None:
            return False
        R, t = pose
        # Wrong relocalisations are worse than none: check the pose against
        # what the IMU and the elapsed time allow.
        last = self.last
        if last is not None:
            R_imu = self._imu_rotation(f)
            if R_imu is not None and np.degrees(np.linalg.norm(log_so3(R @ R_imu.T))) > 10:
                return False
            depth = self._median_depth(next(reversed(self.kfs.values())))
            if np.linalg.norm(center(R, t) - last.C) > depth * (0.3 + 1.0 * (f.ts - last.ts)):
                return False
        if not self._track(f, guess=pose):
            return False
        return self.last_inliers >= 30

    def _after_tracked(self, f):
        self.prev, self.last = self.last, f
        self.traj.append((f.ts, f.C, f.R.T))
        if self._need_keyframe(f):
            self._insert_keyframe(f)
        else:
            f.img = None

    # --------------------------------------------------------- keyframes ----
    def _median_depth(self, kf):
        mp = kf.mp[kf.mp >= 0]
        Xs = [self.points[p].X for p in mp if p in self.points]
        if not Xs:
            return 1.0
        z = (np.array(Xs) @ kf.R.T + kf.tvec)[:, 2]
        return float(np.median(z[z > 0])) if np.any(z > 0) else 1.0

    def _need_keyframe(self, f):
        ref = next(reversed(self.kfs.values()))
        since = f.idx - ref.idx
        baseline = np.linalg.norm(f.C - ref.C) / max(self._median_depth(ref), 1e-6)
        n = self.last_inliers
        if n < 80 and since >= 1 and baseline > 0.01:
            return True  # running out of points: take what parallax there is
        if baseline < 0.02:
            return False  # nothing new can be triangulated yet
        if since >= 2 and n < 0.75 * ref.n_tracked:
            return True
        return since >= 25 and baseline > 0.05

    def _insert_keyframe(self, f):
        f.id = self.next_kf
        self.next_kf += 1
        for i, p in enumerate(f.mp):
            if p >= 0 and p in self.points:
                self.points[p].obs[f.id] = i
                self.points[p].desc = f.desc[i]  # keep the most recent look
        self._triangulate(f)
        self.kfs[f.id] = f
        f.img = None
        self._local_ba()
        self._cull()
        f.n_tracked = int((f.mp >= 0).sum())
        self._add_handeye(f)
        self.map_version += 1

    def _add_handeye(self, kf):
        if kf.imu_R is None:
            return
        self.handeye.add(kf.R.T, kf.imu_R)
        if len(self.handeye.samples) >= 4:
            self.handeye.solve()

    def _new_point(self, X, desc, kf, kp_idx):
        img = kf.img
        color = (128, 128, 128)
        if img is not None:
            u = int(np.clip(round(kf.kps[kp_idx][0]), 0, img.shape[1] - 1))
            v = int(np.clip(round(kf.kps[kp_idx][1]), 0, img.shape[0] - 1))
            c = img[v, u]
            color = (int(c[2]), int(c[1]), int(c[0])) if img.ndim == 3 else (int(c),) * 3
        pid = self.next_pt
        self.next_pt += 1
        self.points[pid] = MapPoint(pid, np.asarray(X, np.float64), desc.copy(), color)
        return pid

    def _triangulate(self, kf):
        K = self.K
        P1 = K @ np.hstack([kf.R, kf.tvec[:, None]])
        C1 = kf.C
        cos_min = math.cos(math.radians(1.0))
        for nb in list(self.kfs.values())[-4:][::-1]:
            free1 = np.flatnonzero(kf.mp < 0)
            free2 = np.flatnonzero(nb.mp < 0)
            if len(free1) < 10 or len(free2) < 10:
                continue
            C2 = nb.C
            if np.linalg.norm(C1 - C2) / max(self._median_depth(nb), 1e-6) < 0.01:
                continue
            i1, i2 = match_desc(kf.desc[free1], nb.desc[free2], 0.8)
            if len(i1) == 0:
                continue
            a, b = free1[i1], free2[i2]
            # epipolar check
            R12 = nb.R @ kf.R.T
            t12 = nb.tvec - R12 @ kf.tvec
            F = self.Kinv.T @ skew(t12) @ R12 @ self.Kinv
            p1 = np.c_[kf.kps[a], np.ones(len(a))]
            p2 = np.c_[nb.kps[b], np.ones(len(b))]
            l2 = p1 @ F.T
            d = np.abs(np.sum(l2 * p2, 1)) / np.maximum(np.hypot(l2[:, 0], l2[:, 1]), 1e-9)
            P2 = K @ np.hstack([nb.R, nb.tvec[:, None]])
            X4 = cv2.triangulatePoints(P1, P2, kf.kps[a].T.astype(np.float64), nb.kps[b].T.astype(np.float64))
            wgt = X4[3]
            X = (X4[:3] / np.where(np.abs(wgt) > 1e-12, wgt, 1e-12)).T
            uv1, z1 = project(K, kf.R, kf.tvec, X)
            uv2, z2 = project(K, nb.R, nb.tvec, X)
            e1 = np.linalg.norm(uv1 - kf.kps[a], axis=1)
            e2 = np.linalg.norm(uv2 - nb.kps[b], axis=1)
            r1, r2 = X - C1, X - C2
            cosp = np.sum(r1 * r2, 1) / np.maximum(np.linalg.norm(r1, axis=1) * np.linalg.norm(r2, axis=1), 1e-12)
            good = ((d < 2.5) & (z1 > 0) & (z2 > 0) & (e1 < 2.5) & (e2 < 2.5) & (cosp < cos_min)
                    & (np.abs(wgt) > 1e-12) & np.all(np.isfinite(X), 1))
            for ia, ib, Xi in zip(a[good], b[good], X[good]):
                pid = self._new_point(Xi, kf.desc[ia], kf, ia)
                self.points[pid].obs[kf.id] = ia
                self.points[pid].obs[nb.id] = ib
                kf.mp[ia] = pid
                nb.mp[ib] = pid

    def _delete_point(self, pid):
        p = self.points.pop(pid, None)
        if p is None:
            return
        for k, i in p.obs.items():
            kf = self.kfs.get(k)
            if kf is not None and kf.mp[i] == pid:
                kf.mp[i] = -1

    def _cull(self):
        for pid, p in list(self.points.items()):
            if p.visible >= 10 and p.found < 0.2 * p.visible:
                self._delete_point(pid)

    # --------------------------------------------------- bundle adjustment ----
    def _local_ba(self, iters=10):
        kf_ids = list(self.kfs)[-self.cfg.local_kfs:]
        local = set(kf_ids)
        pids = set()
        for k in kf_ids:
            mp = self.kfs[k].mp
            pids.update(p for p in mp[mp >= 0].tolist() if p in self.points)
        pids = sorted(pids)
        if not pids:
            return
        fixed = set()
        for p in pids:
            fixed.update(k for k in self.points[p].obs if k not in local and k in self.kfs)
        first = next(iter(self.kfs))
        if first in local:
            local.discard(first)
            fixed.add(first)
        if not fixed:
            o = min(local)
            local.discard(o)
            fixed.add(o)
        if not local:
            return
        cams = sorted(local) + sorted(fixed)
        cidx = {k: i for i, k in enumerate(cams)}
        nv = len(local)
        ci, pi, uv = [], [], []
        for j, p in enumerate(pids):
            for k, kp in self.points[p].obs.items():
                if k in cidx:
                    ci.append(cidx[k])
                    pi.append(j)
                    uv.append(self.kfs[k].kps[kp])
        ci, pi, uv = np.array(ci), np.array(pi), np.array(uv, np.float64)
        R0 = np.array([self.kfs[k].R for k in cams])
        t0 = np.array([self.kfs[k].tvec for k in cams])
        X0 = np.array([self.points[p].X for p in pids])
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        n_obs, n_par = len(ci), 6 * nv + 3 * len(pids)

        def unpack(x):
            d = x[: 6 * nv].reshape(-1, 6)
            Rs, ts = R0.copy(), t0.copy()
            for i in range(nv):
                Rs[i] = exp_so3(d[i, :3]) @ R0[i]
                ts[i] = t0[i] + d[i, 3:]
            return Rs, ts, x[6 * nv:].reshape(-1, 3)

        def transform(x):
            Rs, ts, X = unpack(x)
            Y = np.einsum("nij,nj->ni", Rs[ci], X[pi])
            return Rs, ts, Y, Y + ts[ci]

        def fun(x):
            _, _, _, Xc = transform(x)
            z = np.where(np.abs(Xc[:, 2]) > 1e-6, Xc[:, 2], 1e-6)
            proj = np.c_[fx * Xc[:, 0] / z + cx, fy * Xc[:, 1] / z + cy]
            return (proj - uv).ravel()

        rows = np.arange(2 * n_obs).reshape(n_obs, 2)
        var = ci < nv

        def jac(x):
            Rs, _, Y, Xc = transform(x)
            z = np.where(np.abs(Xc[:, 2]) > 1e-6, Xc[:, 2], 1e-6)
            Jp = np.zeros((n_obs, 2, 3))
            Jp[:, 0, 0] = fx / z
            Jp[:, 0, 2] = -fx * Xc[:, 0] / z ** 2
            Jp[:, 1, 1] = fy / z
            Jp[:, 1, 2] = -fy * Xc[:, 1] / z ** 2
            Jx = np.einsum("nab,nbc->nac", Jp, Rs[ci])  # wrt point
            S = np.zeros((n_obs, 3, 3))  # -[Y]x: derivative of exp(d) Y wrt d
            S[:, 0, 1], S[:, 0, 2] = Y[:, 2], -Y[:, 1]
            S[:, 1, 0], S[:, 1, 2] = -Y[:, 2], Y[:, 0]
            S[:, 2, 0], S[:, 2, 1] = Y[:, 1], -Y[:, 0]
            Jr = np.einsum("nab,nbc->nac", Jp, S)
            r_pt = np.repeat(rows[:, :, None], 3, 2)
            c_pt = 6 * nv + 3 * pi[:, None, None] + np.arange(3)[None, None, :]
            c_pt = np.broadcast_to(c_pt, (n_obs, 2, 3))
            r_list, c_list, v_list = [r_pt.ravel()], [c_pt.ravel()], [Jx.ravel()]
            if var.any():
                rv = rows[var]
                cc = 6 * ci[var][:, None, None] + np.arange(6)[None, None, :]
                Jc = np.concatenate([Jr[var], Jp[var]], axis=2)  # (m,2,6)
                r_list.append(np.repeat(rv[:, :, None], 6, 2).ravel())
                c_list.append(np.broadcast_to(cc, Jc.shape).ravel())
                v_list.append(Jc.ravel())
            return csr_matrix((np.concatenate(v_list), (np.concatenate(r_list), np.concatenate(c_list))),
                              shape=(2 * n_obs, n_par))

        # IMU rotation priors between consecutive keyframes (once the IMU-camera
        # rotation is known): relative rotation R_i R_j^T should equal X B X^T.
        priors = []
        if self.handeye.X is not None:
            seq = sorted(cams)
            for ka, kb in zip(seq[:-1], seq[1:]):
                A_, B_ = self.kfs[ka], self.kfs[kb]
                if A_.imu_R is None or B_.imu_R is None or (cidx[ka] >= nv and cidx[kb] >= nv):
                    continue
                priors.append((cidx[ka], cidx[kb], self.handeye.camera_relative(A_.imu_R, B_.imu_R)))
        w_rot = 1.0 / math.radians(0.5)  # 0.5 deg of IMU rotation error ~ 1 px of reprojection error
        n_pri = len(priors)

        def fun_all(x):
            r = fun(x)
            if not n_pri:
                return r
            Rs, _, _ = unpack(x)
            pr = [w_rot * log_so3(M.T @ Rs[i] @ Rs[j].T) for i, j, M in priors]
            return np.r_[r, np.concatenate(pr)]

        def jac_all(x):
            J = jac(x)
            if not n_pri:
                return J
            Rs, _, _ = unpack(x)
            rr, cc, vv = [], [], []
            for n, (i, j, M) in enumerate(priors):
                Q = Rs[i] @ Rs[j].T
                for cam_i, block in ((i, M.T), (j, -M.T @ Q)):
                    if cam_i >= nv:
                        continue
                    r_, c_ = np.meshgrid(2 * n_obs + 3 * n + np.arange(3), 6 * cam_i + np.arange(3), indexing="ij")
                    rr.append(r_.ravel())
                    cc.append(c_.ravel())
                    vv.append((w_rot * block).ravel())
            P = csr_matrix((np.concatenate(vv), (np.concatenate(rr), np.concatenate(cc))), shape=(3 * n_pri, n_par)) \
                if vv else csr_matrix((3 * n_pri, n_par))
            return vstack([J, P]).tocsr()

        x0 = np.r_[np.zeros(6 * nv), X0.ravel()]
        try:
            res = least_squares(fun_all, x0, jac=jac_all, method="trf", loss="huber", f_scale=2.0,
                                max_nfev=iters, x_scale="jac", tr_solver="lsmr")
        except (ValueError, np.linalg.LinAlgError):
            return
        Rs, ts, X = unpack(res.x)
        if not (np.all(np.isfinite(X)) and np.all(np.isfinite(ts))):
            return
        for k, i in cidx.items():
            if i < nv:
                self.kfs[k].R, self.kfs[k].tvec = nearest_rotation(Rs[i]), ts[i]
        for j, p in enumerate(pids):
            self.points[p].X = X[j]
        # drop observations that still don't fit, and points left with fewer than two
        err = np.linalg.norm(fun(res.x).reshape(-1, 2), axis=1)
        _, _, _, Xc = transform(res.x)
        bad = (err > 4.0) | (Xc[:, 2] <= 0)
        for o in np.flatnonzero(bad):
            p = self.points.get(pids[pi[o]])
            k = cams[ci[o]]
            if p is None or k not in p.obs:
                continue
            kf = self.kfs[k]
            if kf.mp[p.obs[k]] == p.id:
                kf.mp[p.obs[k]] = -1
            del p.obs[k]
            if len(p.obs) < 2:
                self._delete_point(p.id)

    # ------------------------------------------------------------ output ----
    def display_rotation(self):
        """SLAM world -> display frame (x right, y forward, z up)."""
        if self.handeye.A is not None:
            return self.handeye.A
        # without the IMU: the first camera's frame, turned so that its "up" (-y) is z
        return np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])

    def prediction(self):
        """Constant-velocity forecast of the camera position, cfg.predict_s ahead."""
        if self.state != "TRACKING" or len(self.traj) < 3:
            return []
        now = self.traj[-1][0]
        recent = [(t, C) for t, C, _ in self.traj if now - t <= 1.0]
        if len(recent) < 3:
            return []
        ts = np.array([t for t, _ in recent]) - now
        Cs = np.array([C for _, C in recent])
        A = np.c_[ts, np.ones(len(ts))]
        coef, *_ = np.linalg.lstsq(A, Cs, rcond=None)
        v, c0 = coef[0], coef[1]
        steps = np.linspace(0, self.cfg.predict_s, 6)
        return [c0 + v * s for s in steps]

    def snapshot(self, max_traj=3000):
        A = self.display_rotation()
        traj = self.traj[-max_traj:]
        cur = None
        if self.state == "TRACKING" and self.last is not None:
            cur = {"p": (A @ self.last.C).tolist(), "R": (A @ self.last.R.T).ravel().tolist()}
        he = self.handeye
        imu = {"status": "off"}
        if self.cfg.use_imu:
            if he.X is not None:
                imu = {"status": "calibrated", "err_deg": round(he.err_deg, 2), "pairs": he.pairs}
            elif self.imu.t:
                imu = {"status": "calibrating", "samples": len(he.samples)}
            else:
                imu = {"status": "no data"}
        return {
            "state": self.state,
            "keyframes": len(self.kfs),
            "points": len(self.points),
            "inliers": self.last_inliers if self.state == "TRACKING" else 0,
            "ms": round(self.last_ms, 1),
            "resets": self.resets,
            "imu": imu,
            "pose": cur,
            "traj": [(A @ C).round(4).tolist() for _, C, _ in traj],
            "kfs": [(A @ kf.C).round(4).tolist() for kf in self.kfs.values()],
            "pred": [(A @ C).round(4).tolist() for C in self.prediction()],
            "map_version": self.map_version,
        }

    def map_arrays(self, max_points=40000):
        """Map points in display coordinates (float32 N,3) and colours (uint8 N,3 RGB)."""
        pts = list(self.points.values())[-max_points:]
        if not pts:
            return np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8)
        A = self.display_rotation()
        X = np.array([p.X for p in pts]) @ A.T
        col = np.array([p.color for p in pts], np.uint8)
        return X.astype(np.float32), col


# ---------------------------------------------------------- offline runs ----


def load_recording(rec_dir, cam):
    frames = []
    for path in glob.glob(os.path.join(rec_dir, f"cam{cam}", "*.jpg")):
        name = os.path.splitext(os.path.basename(path))[0]
        try:
            frames.append((float(name.split("_", 1)[1]), path))
        except (IndexError, ValueError):
            continue
    frames.sort()
    imu = []
    pose_csv = os.path.join(rec_dir, "pose.csv")
    if os.path.exists(pose_csv):
        with open(pose_csv) as f:
            for row in csv.DictReader(f):
                try:
                    q = [float(row[k]) for k in ("qw", "qx", "qy", "qz")]
                    imu.append((float(row["t_host"]), q))
                except (KeyError, ValueError):
                    continue
    hello = {}
    hp = os.path.join(rec_dir, "hello.json")
    if os.path.exists(hp):
        with open(hp) as f:
            hello = json.load(f)
    return frames, imu, hello


def camera_for(hello, cam, calib=None, hfov=75.0):
    if calib:
        return CameraModel.from_calib(calib, cam)
    return CameraModel.guess(hello.get("output_size", [320, 240]), hfov, hello.get("capture_size", [1280, 720]))


def umeyama(src, dst):
    """Similarity (s, R, t) minimising |dst - (s R src + t)|."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    U, S, Vt = np.linalg.svd(xd.T @ xs / len(src))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = np.trace(np.diag(S) @ D) / xs.var(0).sum()
    return s, R, mu_d - s * R @ mu_s


def evaluate(traj, gt_path):
    gt = []
    with open(gt_path) as f:
        for row in csv.DictReader(f):
            gt.append((float(row["t"]), np.array([float(row["x"]), float(row["y"]), float(row["z"])])))
    gt_t = np.array([t for t, _ in gt])
    est, ref = [], []
    for t, C, _ in traj:
        i = int(np.argmin(np.abs(gt_t - t)))
        if abs(gt_t[i] - t) < 0.02:
            est.append(C)
            ref.append(gt[i][1])
    if len(est) < 10:
        return None
    est, ref = np.array(est), np.array(ref)
    s, R, t = umeyama(est, ref)
    err = np.linalg.norm((s * est @ R.T + t) - ref, axis=1)
    length = np.sum(np.linalg.norm(np.diff(ref, axis=0), axis=1))
    return {"matched": len(est), "ate_rmse": float(np.sqrt(np.mean(err ** 2))), "path_len": float(length)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--calib")
    ap.add_argument("--hfov", type=float, default=75.0, help="guessed horizontal field of view without --calib")
    ap.add_argument("--no-imu", action="store_true")
    ap.add_argument("--save", help="write the trajectory to this CSV")
    args = ap.parse_args()

    frames, imu, hello = load_recording(args.recording, args.cam)
    cam = camera_for(hello, args.cam, args.calib, args.hfov)
    slam = Slam(cam, SlamConfig(use_imu=not args.no_imu))
    print(f"{len(frames)} frames, {len(imu)} IMU samples, K=\n{cam.K.round(1)}")
    j = 0
    tracked = 0
    total_ms = 0.0
    for n, (ts, path) in enumerate(frames):
        while j < len(imu) and imu[j][0] <= ts + 0.05:
            slam.add_imu(*imu[j])
            j += 1
        img = cv2.imread(path)
        if img is None:
            continue
        slam.process(img, ts)
        total_ms += slam.last_ms
        if slam.state == "TRACKING":
            tracked += 1
        if n % 25 == 0 or n == len(frames) - 1:
            s = slam.snapshot()
            print(f"[{n:4d}] {s['state']:8s} kf={s['keyframes']:3d} pts={s['points']:5d} "
                  f"inl={s['inliers']:3d} {slam.last_ms:6.1f} ms resets={s['resets']} imu={s['imu']}")
    segments = slam.segments + [slam.traj]
    all_traj = [p for seg in segments for p in seg]
    print(f"tracked {tracked}/{len(frames)} frames, {total_ms / max(len(frames), 1):.1f} ms/frame avg, "
          f"{slam.resets} resets")
    gt = os.path.join(args.recording, "ground_truth.csv")
    if os.path.exists(gt) and args.cam == 0:
        for i, seg in enumerate(segments):
            r = evaluate(seg, gt)
            if r:
                print(f"map {i}: {r['matched']} poses over {r['path_len']:.2f} m, "
                      f"error after scale alignment: {r['ate_rmse']:.3f} m RMS")
    if args.save:
        with open(args.save, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "z", "qw", "qx", "qy", "qz"])
            for t, C, Rwc in all_traj:
                w.writerow([f"{t:.3f}", *C.round(5), *rot_to_quat(Rwc).round(6)])


if __name__ == "__main__":
    main()
