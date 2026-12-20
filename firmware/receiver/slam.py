"""Dense monocular SLAM for the Gladiolus ear cameras, using VGGT-SLAM 2.0
(MIT-SPARK, RSS 2026) on an NVIDIA GPU.

Pipeline: optical flow picks keyframes on the CPU (a frame becomes a keyframe
once the scene has moved about 8 % of the image width). Every `submap_size`
keyframes, plus one keyframe shared with the previous submap, go through the
VGGT transformer on the GPU in one batch. VGGT predicts the cameras and a
dense depth map per keyframe. VGGT-SLAM joins the submaps with an SL(4) pose
graph, and closes loops when SALAD image retrieval recognises a place.

Poses therefore arrive in bursts, one per submap (about every 2-4 s of
walking at 5 fps), not every frame. Monocular SLAM has no absolute scale:
map units are arbitrary.

The IMU is optional and does not enter the optimisation. It only tells the
map which way is up: once keyframes have turned the head about two axes, the
rotation between IMU and camera is estimated from them, and the map is shown
gravity-aligned.

Install once with setup_vggt_slam.sh. Offline run over a recording (prints
progress, and trajectory error if the recording has ground_truth.csv, as
written by synth.py):

    python slam.py RECORDING_DIR [--cam 0] [--calib calib.json] [--hfov 75]
                   [--submap-size 8] [--gpu 0] [--viser-port 8081] [--no-imu]

live.py uses the Slam class for the real-time web view.
"""
from __future__ import annotations

import argparse
import atexit
import bisect
import csv
import glob
import json
import logging
import math
import os
import shutil
import tempfile
import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np

# torch, VGGT and VGGT-SLAM are imported only when a Slam is created, so the
# rest of the receiver (and synth.py) works without the GPU stack.

log = logging.getLogger("slam")

# ------------------------------------------------------------------ geometry ----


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



# --------------------------------------------------------------- keyframes ----


class KeyframeSelector:
    """Keyframe choice by optical flow, as VGGT-SLAM's own FrameTracker: a frame
    becomes a keyframe once corners tracked from the last keyframe have moved
    `min_disparity` pixels on average. Also returns the tracked corners, for
    the feature overlay in the live view."""

    LK = dict(winSize=(21, 21), maxLevel=3,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))

    def __init__(self, min_disparity: float):
        self.min_disparity = min_disparity
        self.gray = None
        self.pts = None

    def _new_keyframe(self, gray):
        self.gray = gray
        self.pts = cv2.goodFeaturesToTrack(gray, maxCorners=500, qualityLevel=0.01, minDistance=7, blockSize=7)
        return True, (np.zeros((0, 2), np.float32) if self.pts is None else self.pts.reshape(-1, 2))

    def update(self, gray):
        """Returns (is_keyframe, corner positions (N,2) in this frame)."""
        if self.pts is None or len(self.pts) < 10:
            return self._new_keyframe(gray)
        nxt, st, _ = cv2.calcOpticalFlowPyrLK(self.gray, gray, self.pts, None, **self.LK)
        ok = st.ravel() == 1
        if ok.sum() < 10:
            return self._new_keyframe(gray)
        moved = nxt[ok].reshape(-1, 2)
        if np.linalg.norm(moved - self.pts[ok].reshape(-1, 2), axis=1).mean() > self.min_disparity:
            return self._new_keyframe(gray)
        return False, moved


# --------------------------------------------------------------- the GPU ----

VGGT_URL = "https://huggingface.co/facebook/VGGT-1B/resolve/main/model.pt"
SALAD_URL = "https://github.com/serizba/salad/releases/download/v1.0.0/dino_salad.ckpt"


class _NoViewer:
    """Stands in for VGGT-SLAM's viser viewer when it is turned off."""


class _Gpu:
    """The networks, loaded once per process. A map reset starts a new
    VGGT-SLAM Solver but reuses the loaded networks and the viser server."""

    _lock = threading.Lock()
    _inst: _Gpu | None = None

    @classmethod
    def get(cls, gpu: int, viser_port: int) -> _Gpu:
        with cls._lock:
            if cls._inst is None:
                cls._inst = cls(gpu, viser_port)
            return cls._inst

    def __init__(self, gpu: int, viser_port: int):
        try:
            import torch
            import vggt_slam.solver as solver_mod
            from vggt.models.vggt import VGGT
        except ImportError as e:
            raise RuntimeError(f"VGGT-SLAM is not installed ({e}): run firmware/receiver/setup_vggt_slam.sh") from e
        if not torch.cuda.is_available():
            raise RuntimeError("VGGT-SLAM needs an NVIDIA GPU, but PyTorch sees no CUDA device")
        if gpu >= torch.cuda.device_count():
            raise RuntimeError(f"no GPU {gpu}: PyTorch sees {torch.cuda.device_count()}")
        torch.cuda.set_device(gpu)  # VGGT-SLAM puts its tensors on "cuda", the current device
        self.solver_mod = solver_mod
        log.info("loading VGGT-SLAM on cuda:%d (%s); the first run downloads ~5 GB of weights",
                 gpu, torch.cuda.get_device_name(gpu))
        # VGGT-SLAM's loop closure expects the SALAD checkpoint in the torch hub cache.
        torch.hub.load_state_dict_from_url(SALAD_URL, map_location="cpu")
        model = VGGT()
        model.load_state_dict(torch.hub.load_state_dict_from_url(VGGT_URL, map_location="cpu"))
        self.model = model.eval().to(torch.bfloat16).to(f"cuda:{gpu}")  # as VGGT-SLAM's main_realtime.py
        self.retrieval = solver_mod.ImageRetrieval()
        if viser_port:
            from vggt_slam.viewer import Viewer
            self.viewer = Viewer(port=viser_port)
        else:
            self.viewer = _NoViewer()
        log.info("VGGT-SLAM ready")

    def new_solver(self, cfg: SlamConfig):
        sm = self.solver_mod
        sm.Viewer = lambda: self.viewer  # Solver() would otherwise start a new viser server
        sm.ImageRetrieval = lambda: self.retrieval  # ... and reload SALAD
        server = getattr(self.viewer, "server", None)
        if server is not None:
            server.scene.reset()
            self.viewer.submap_frames.clear()
            self.viewer.submap_frustums.clear()
        return sm.Solver(init_conf_threshold=cfg.conf_threshold, lc_thres=cfg.lc_thres,
                         vis_voxel_size=cfg.vis_voxel_size)


# ------------------------------------------------------------------- SLAM ----


@dataclass
class SlamConfig:
    submap_size: int = 8              # new keyframes per submap (VGGT-SLAM suggests 8 for live use)
    min_disparity: float = 0.08       # keyframe after this much optical flow, as a fraction of image width
    conf_threshold: float = 25.0      # percentage of the least confident depth pixels to drop
    lc_thres: float = 0.95            # loop-closure retrieval threshold (VGGT-SLAM's default)
    max_loops: int = 1                # loop closures per submap: 1, or 0 to turn loop closure off
    gpu: int = 0                      # CUDA device index
    viser_port: int = 8081            # VGGT-SLAM's own dense 3D viewer; 0 turns it off
    vis_voxel_size: float | None = None  # thin the viser point cloud (e.g. 0.01); None keeps all
    points_per_frame: int = 1500      # map points per keyframe for the web view
    use_imu: bool = True
    blocking: bool = False            # run submaps inline (offline runs) instead of on a thread
    predict_s: float = 1.0


class Slam:
    def __init__(self, cam: CameraModel, cfg: SlamConfig | None = None):
        self.cam = cam
        self.cfg = cfg or SlamConfig()
        self.gpu = _Gpu.get(self.cfg.gpu, self.cfg.viser_port)
        self.imu = ImuBuffer()
        self.lock = threading.RLock()  # the solver and everything derived from it
        self.busy = threading.Lock()   # held while a submap is on the GPU
        self.kf_root = tempfile.mkdtemp(prefix="gladiolus-keyframes-")
        atexit.register(shutil.rmtree, self.kf_root, True)
        self.generation = 0
        self.resets = -1
        self.segments: list[list] = []  # trajectories of maps that were reset
        self.traj: list = []
        self.reset()

    # ------------------------------------------------------------ public ----
    def reset(self):
        with self.lock:
            if len(self.traj) > 2:
                self.segments.append(self.traj)
            self.generation += 1  # a submap still on the GPU for the old map is discarded
            self.resets += 1
            self.solver = self.gpu.new_solver(self.cfg)
            self.kf_dir = os.path.join(self.kf_root, f"map{self.resets}")
            os.makedirs(self.kf_dir, exist_ok=True)
            self.selector: KeyframeSelector | None = None
            self.pending: list[str] = []  # keyframe images not yet in a submap
            self.state = "INIT"
            self.traj: list[tuple[float, np.ndarray, np.ndarray]] = []  # (ts, C, R_wc) per keyframe
            self.handeye = HandEye()
            self.n_points = 0
            self.n_submaps = 0
            self.n_loops = 0
            self.map_version = 0
            self.failed = False
            self.last_ms = 0.0
            self.submap_s = 0.0
            self._map_cache: dict[int, list] = {}

    def add_imu(self, t, q_wxyz):
        if self.cfg.use_imu:
            self.imu.add(t, q_wxyz)

    def process(self, img_bgr, ts):
        """Feed one camera frame. Cheap: keyframes are queued, and VGGT runs on
        the GPU once a submap's worth has gathered. Returns the tracked corners
        for display: (kps (N,2), tracked mask (N,))."""
        t0 = time.perf_counter()
        if self.failed:
            self.reset()
        img = self._prepare(img_bgr)
        if self.selector is None:
            self.selector = KeyframeSelector(self.cfg.min_disparity * img.shape[1])
        is_kf, pts = self.selector.update(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        if is_kf:
            # VGGT-SLAM reads keyframes from files and takes the frame id from the
            # number in the name, so the timestamp is the name.
            path = os.path.join(self.kf_dir, f"{ts:.6f}.png")
            cv2.imwrite(path, img)
            self.pending.append(path)
            self._maybe_launch()
        self.last_ms = (time.perf_counter() - t0) * 1000
        scale = np.array([img_bgr.shape[1] / img.shape[1], img_bgr.shape[0] / img.shape[0]])
        return pts * scale, np.ones(len(pts), bool)

    def flush(self):
        """Run the keyframes still queued as a last submap (offline runs)."""
        if len(self.pending) >= 2:
            self.busy.acquire()
            self._run_submap(self.generation, self.solver, list(self.pending))
            self.pending = self.pending[-1:]
        with self.busy:  # wait for a submap still on the GPU
            pass

    # ------------------------------------------------------------ inside ----
    def _prepare(self, img):
        """Undistorts (with a calibration) and restores square pixels: the UNO Q
        squeezes the 16:9 capture into 4:3, and VGGT expects square pixels.
        VGGT estimates the focal length itself, so only the aspect matters."""
        img = self.cam.undistort(img)
        fx, fy = self.cam.K[0, 0], self.cam.K[1, 1]
        if abs(fy / fx - 1) > 0.01:
            h, w = img.shape[:2]
            img = cv2.resize(img, (w, max(1, round(h * fx / fy))), interpolation=cv2.INTER_AREA)
        return img

    def _maybe_launch(self):
        target = self.cfg.submap_size + 1  # + the keyframe shared with the previous submap
        if len(self.pending) < target:
            return
        if self.cfg.blocking:
            self.busy.acquire()
        elif not self.busy.acquire(blocking=False):
            # The GPU is still on the previous submap. Drop the oldest new keyframes,
            # but keep pending[0]: it is the keyframe shared with that submap.
            if len(self.pending) > 2 * target:
                self.pending = self.pending[:1] + self.pending[-(target - 1):]
            return
        args = (self.generation, self.solver, list(self.pending))
        self.pending = self.pending[-1:]
        if self.cfg.blocking:
            self._run_submap(*args)
        else:
            threading.Thread(target=self._run_submap, args=args, daemon=True, name="vggt-slam").start()

    def _run_submap(self, generation, solver, paths):
        """VGGT inference, then the pose-graph update. Called with self.busy held."""
        t0 = time.perf_counter()
        try:
            preds = solver.run_predictions(paths, self.gpu.model, self.cfg.max_loops, None, None)
            with self.lock:
                if generation != self.generation:
                    return  # the map was reset meanwhile
                solver.add_points(preds)
                solver.graph.optimize()
                loop = len(preds.get("detected_loops", [])) > 0
                if self.cfg.viser_port:
                    if loop:
                        solver.update_all_submap_vis()
                    else:
                        solver.update_latest_submap_vis()
                self._update(solver)
                self.submap_s = time.perf_counter() - t0
                log.info("submap %d: %d keyframes in %.2f s%s", self.n_submaps, len(paths),
                         self.submap_s, " (loop closed)" if loop else "")
        except Exception:
            log.exception("VGGT-SLAM failed on a submap; the map will be reset")
            if generation == self.generation:
                self.failed = True
        finally:
            self.busy.release()

    def _update(self, solver):
        """Re-reads every keyframe pose (a loop closure moves them all)."""
        poses = []
        for sm in solver.map.ordered_submaps_by_key():
            if sm.get_lc_status():
                continue
            for ts, T in zip(sm.get_frame_ids(), sm.get_all_poses_world(solver.graph)):
                if poses and ts <= poses[-1][0]:
                    continue  # the keyframe shared with the previous submap
                poses.append((float(ts), T[:3, 3].copy(), T[:3, :3].copy()))
        self.traj = poses
        self.state = "TRACKING"
        latest = solver.map.get_latest_submap(ignore_loop_closure_submaps=True)
        self.n_points += int((latest.conf_masks > latest.conf_threshold).sum())
        self.n_submaps += 1
        self.n_loops = solver.graph.get_num_loops()
        self.map_version += 1
        if self.cfg.use_imu:
            self._calibrate_up()

    def _calibrate_up(self):
        he = HandEye()
        for ts, _, R_wc in self.traj[-60:]:
            R_imu = self.imu.rotation_at(ts)
            if R_imu is not None:
                he.add(R_wc, R_imu)
        if he.solve() or self.handeye.A is None:
            self.handeye = he  # keep the last good fit if this one fails

    def _sampled(self, sm):
        """A fixed random sample of each keyframe's confident points, in submap
        coordinates (cached: only the submap's place in the world changes)."""
        key = sm.get_id()
        if key not in self._map_cache:
            rng = np.random.default_rng(key)
            out = []
            for i in range(len(sm.pointclouds)):
                idx = np.flatnonzero(sm.conf_masks[i].reshape(-1) > sm.conf_threshold)
                if len(idx) > self.cfg.points_per_frame:
                    idx = rng.choice(idx, self.cfg.points_per_frame, replace=False)
                out.append((i, sm.pointclouds[i].reshape(-1, 3)[idx].astype(np.float64),
                            sm.colors[i].reshape(-1, 3)[idx]))
            self._map_cache[key] = out
        return self._map_cache[key]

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
        recent = [(t, C) for t, C, _ in self.traj if now - t <= 3.0]  # keyframes are sparse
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
        with self.lock:
            A = self.display_rotation()
            traj = self.traj[-max_traj:]
            cur = None
            if traj:
                _, C, R_wc = traj[-1]
                cur = {"p": (A @ C).tolist(), "R": (A @ R_wc).ravel().tolist()}
            he = self.handeye
            imu = {"status": "off"}
            if self.cfg.use_imu:
                if he.X is not None:
                    imu = {"status": "calibrated", "err_deg": round(he.err_deg, 2), "pairs": he.pairs}
                elif self.imu.t:
                    imu = {"status": "calibrating", "samples": len(he.samples)}
                else:
                    imu = {"status": "no data"}
            centers = [(A @ C).round(4).tolist() for _, C, _ in traj]
            return {
                "state": self.state,
                "keyframes": len(self.traj),
                "points": self.n_points,
                "queued": len(self.pending),
                "target": self.cfg.submap_size + 1,
                "gpu_busy": self.busy.locked(),
                "submaps": self.n_submaps,
                "loops": self.n_loops,
                "ms": round(self.last_ms, 1),
                "submap_s": round(self.submap_s, 2),
                "resets": self.resets,
                "imu": imu,
                "pose": cur,
                "traj": centers,
                "kfs": centers,
                "pred": [(A @ C).round(4).tolist() for C in self.prediction()],
                "map_version": self.map_version,
            }

    def map_arrays(self, max_points=40000):
        """Map points in display coordinates (float32 N,3) and colours (uint8 N,3 RGB)."""
        X, col = [], []
        with self.lock:
            solver, A = self.solver, self.display_rotation()
            for sm in solver.map.ordered_submaps_by_key():
                if sm.get_lc_status():
                    continue
                for i, P, c in self._sampled(sm):
                    H = solver.graph.get_homography(sm.get_id() + i)  # SL(4): divide by w
                    w = P @ H[3, :3] + H[3, 3]
                    X.append((P @ H[:3, :3].T + H[:3, 3]) / w[:, None])
                    col.append(c)
        if not X:
            return np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8)
        X, col = np.concatenate(X), np.concatenate(col)
        if len(X) > max_points:
            keep = np.linspace(0, len(X) - 1, max_points).astype(int)
            X, col = X[keep], col[keep]
        return (X @ A.T).astype(np.float32), col.astype(np.uint8)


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
    ap.add_argument("--submap-size", type=int, default=SlamConfig.submap_size)
    ap.add_argument("--max-loops", type=int, default=SlamConfig.max_loops, help="1, or 0 to turn loop closure off")
    ap.add_argument("--gpu", type=int, default=0, help="CUDA device index")
    ap.add_argument("--viser-port", type=int, default=0,
                    help="show VGGT-SLAM's dense 3D viewer on this port, and keep it open at the end")
    ap.add_argument("--no-imu", action="store_true")
    ap.add_argument("--save", help="write the keyframe trajectory to this CSV")
    args = ap.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")

    frames, imu, hello = load_recording(args.recording, args.cam)
    cam = camera_for(hello, args.cam, args.calib, args.hfov)
    slam = Slam(cam, SlamConfig(submap_size=args.submap_size, max_loops=args.max_loops, gpu=args.gpu,
                                viser_port=args.viser_port, use_imu=not args.no_imu, blocking=True))
    print(f"{len(frames)} frames, {len(imu)} IMU samples")
    j = 0
    t_start = time.perf_counter()
    for n, (ts, path) in enumerate(frames):
        while j < len(imu) and imu[j][0] <= ts + 0.05:
            slam.add_imu(*imu[j])
            j += 1
        img = cv2.imread(path)
        if img is None:
            continue
        version = slam.map_version
        slam.process(img, ts)
        if slam.map_version != version or n % 50 == 0:
            s = slam.snapshot()
            print(f"[{n:4d}] {s['state']:8s} kf={s['keyframes']:3d} queued={s['queued']:2d} "
                  f"submaps={s['submaps']:2d} loops={s['loops']} pts={s['points']:8d} "
                  f"submap {s['submap_s']:5.2f} s  resets={s['resets']} imu={s['imu']}")
    slam.flush()
    elapsed = time.perf_counter() - t_start
    segments = slam.segments + [slam.traj]
    all_traj = [p for seg in segments for p in seg]
    span = frames[-1][0] - frames[0][0] if len(frames) > 1 else 0.0
    print(f"{len(all_traj)} keyframes from {len(frames)} frames in {slam.n_submaps} submaps, "
          f"{slam.n_loops} loop closures, {slam.resets} resets; "
          f"processed {span:.1f} s of recording in {elapsed:.1f} s")
    gt = os.path.join(args.recording, "ground_truth.csv")
    if os.path.exists(gt) and args.cam == 0:
        for i, seg in enumerate(segments):
            r = evaluate(seg, gt)
            if r:
                print(f"map {i}: {r['matched']} keyframes over {r['path_len']:.2f} m, "
                      f"error after scale alignment: {r['ate_rmse']:.3f} m RMS")
    if args.save:
        with open(args.save, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "z", "qw", "qx", "qy", "qz"])
            for t, C, Rwc in all_traj:
                w.writerow([f"{t:.3f}", *C.round(5), *rot_to_quat(Rwc).round(6)])
    if args.viser_port:
        print(f"dense map at http://localhost:{args.viser_port}; Ctrl-C to quit")
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
