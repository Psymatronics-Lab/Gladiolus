"""Gladiolus viewer: both cameras, live audio, the IMU and (with --slam) the
VGGT-SLAM map, in one native window. No browser.

    uv run firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D                      # live from the UNO Q
    uv run firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D --slam               # ... with SLAM on the GPU
    uv run firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D --record recordings  # ... and record
    uv run firmware/receiver/viewer.py --replay recordings/<dir> --loop [--slam]  # replay a recording

Keys: M mute · + / - volume · S snapshot · Q or Esc quit.
Map (with --slam): drag to orbit · right-drag or shift-drag to pan · wheel to
zoom · T top view · F follow · H colour by height · V reset view · X reset map.

Under each camera: frames per second received, against the rate the UNO Q is
set to send (its hello "fps"), and how many times the gap between frames was
more than twice the expected one. If frames are missing here too, they were
lost before this PC: the UNO Q keeps only the newest frame per camera when
Bluetooth falls behind (its status line shows dropped images), or the cameras
delivered fewer frames.

SLAM runs on one camera (--slam-cam) in its own thread and never holds up the
video or audio. VGGT-SLAM updates the map in steps, once per submap of
keyframes, so the map and the camera pose move every few seconds while the
head moves.
"""
from __future__ import annotations

import argparse
import collections
import csv
import glob
import json
import logging
import math
import os
import socket
import sys
import threading
import time
import wave

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pygame  # noqa: E402

from receiver import Receiver, Recorder, require_bluetooth  # noqa: E402  (also puts protocol.py on the path)

import protocol  # noqa: E402

# SLAM lives with the other PC software, in software/slam/ (imported only with --slam).
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "software", "slam"))

log = logging.getLogger("viewer")

FPS_WINDOW_S = 2.0


# ---------------------------------------------------------------- the data ----


class CamState:
    def __init__(self):
        self.jpeg: bytes | None = None
        self.new = False
        self.arrivals: collections.deque = collections.deque(maxlen=500)
        self.received = 0
        self.gaps = 0
        self.last = None


class Stream:
    """Everything the source thread receives, for the GUI thread (and SLAM)."""

    def __init__(self, slam: SlamWorker | None = None):
        self.lock = threading.Lock()
        self.slam = slam
        self.hello: dict = {}
        self.cams: dict[int, CamState] = {}
        self.audio = bytearray()  # int16 interleaved, not yet played
        self.audio_rate: int | None = None
        self.audio_ch: int | None = None
        self.audio_level = [0.0, 0.0]
        self.audio_lost_frames = 0
        self.audio_last = 0.0
        self._audio_next = None
        self.pose: protocol.Pose | None = None
        self.link = "starting"
        self.traffic: collections.deque = collections.deque()  # (time, bytes)
        self.recording: str | None = None
        self.sock: socket.socket | None = None

    def on_message(self, kind, t_host, obj):
        now = time.monotonic()
        with self.lock:
            if kind == "hello":
                self.hello = obj
            elif kind == "image":
                self.traffic.append((now, len(obj.jpeg)))
                c = self.cams.setdefault(obj.cam, CamState())
                c.jpeg, c.new = obj.jpeg, True
                c.received += 1
                c.arrivals.append(now)
                fps = self.hello.get("fps")
                if fps and c.last is not None and now - c.last > 2.0 / fps:
                    c.gaps += 1
                c.last = now
            elif kind == "audio":
                self._on_audio(obj, now)
            elif kind == "pose":
                self.traffic.append((now, 64))
                self.pose = obj
        slam = self.slam
        if slam is not None:
            if kind == "hello":
                slam.configure(obj)
            elif kind == "image" and obj.cam == slam.cam_id:
                slam.submit(t_host, obj.jpeg)
            elif kind == "pose":
                q = [obj.qw, obj.qx, obj.qy, obj.qz]
                if all(math.isfinite(v) for v in q):
                    slam.add_imu(t_host, q)

    def _on_audio(self, a: protocol.Audio, now):
        self.traffic.append((now, len(a.pcm)))
        if (a.rate_hz, a.channels) != (self.audio_rate, self.audio_ch):
            self.audio_rate, self.audio_ch = a.rate_hz, a.channels
            self.audio.clear()
            self._audio_next = None
        n = len(a.pcm) // (2 * a.channels)
        if self._audio_next is not None:
            gap = (a.frame_idx - self._audio_next) & 0xFFFFFFFF
            if 0 < gap < a.rate_hz * 5:
                self.audio_lost_frames += gap
        self._audio_next = (a.frame_idx + n) & 0xFFFFFFFF
        self.audio += a.pcm
        cap = a.rate_hz * a.channels * 2  # keep at most 1 s waiting
        if len(self.audio) > cap:
            del self.audio[: len(self.audio) - cap]
        x = np.frombuffer(a.pcm, "<i2").reshape(-1, a.channels).astype(np.float32) / 32768
        rms = np.sqrt(np.mean(x * x, axis=0)) if len(x) else np.zeros(a.channels)
        self.audio_level = [float(rms[0]), float(rms[-1])]
        self.audio_last = now

    def kbps(self):
        now = time.monotonic()
        with self.lock:
            while self.traffic and now - self.traffic[0][0] > FPS_WINDOW_S:
                self.traffic.popleft()
            return sum(n for _, n in self.traffic) / FPS_WINDOW_S / 1024


# --------------------------------------------------------------- sources ----


def bluetooth_source(address, channel, stream: Stream, record_dir, stop: threading.Event):
    while not stop.is_set():
        stream.link = "connecting"
        rec = None
        try:
            sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
            with sock:
                stream.sock = sock
                sock.settimeout(10)  # for connecting only
                sock.connect((address, channel))
                # Once connected, wait for data however long it takes: a stall
                # is not a reason to drop the link, and reconnecting makes
                # Windows reconnect the board's audio profiles too. If the link
                # really goes, the Bluetooth stack ends the connection itself.
                sock.settimeout(None)
                stream.link = "connected"
                log.info("connected to %s", address)
                if record_dir:
                    rec = Recorder(record_dir)
                    stream.recording = rec.dir
                for kind, seq, t, obj in Receiver(sock).messages():
                    if rec:
                        rec.handle(kind, seq, t, obj)
                    stream.on_message(kind, t, obj)
        except (OSError, ConnectionError, protocol.ProtocolError) as e:
            if stop.is_set():
                break
            stream.link = f"link lost ({e}); retrying"
            log.warning("link lost: %s; retrying in 3 s", e)
            stop.wait(3)
        finally:
            stream.sock = None
            if rec:
                rec.close()
                stream.recording = None


def load_replay(rec_dir):
    """All messages of a recording as (t_host, kind, obj), sorted by time."""
    events = []
    with open(os.path.join(rec_dir, "hello.json")) as f:
        hello = json.load(f)
    for path in glob.glob(os.path.join(rec_dir, "cam*", "*.jpg")):
        cam = int(os.path.basename(os.path.dirname(path))[3:])
        name = os.path.splitext(os.path.basename(path))[0]
        try:
            t = float(name.split("_", 1)[1])
        except (IndexError, ValueError):
            continue
        events.append((t, "image", (cam, path)))
    pose_csv = os.path.join(rec_dir, "pose.csv")
    if os.path.exists(pose_csv):
        with open(pose_csv) as f:
            r = csv.reader(f)
            header = next(r, [])
            for row in r:
                vals = dict(zip(header, row))
                try:
                    fields = [int(float(vals["t_nano_us"]))] + [float(vals.get(k, "nan")) for k in protocol.Pose.__dataclass_fields__ if k != "t_us"]
                    events.append((float(vals["t_host"]), "pose", protocol.Pose(*fields)))
                except (KeyError, ValueError):
                    continue
    t_start = min((e[0] for e in events), default=time.time())
    wav_path = os.path.join(rec_dir, "audio.wav")
    if os.path.exists(wav_path):
        # recordings keep no audio timestamps: assume it starts with the session
        with wave.open(wav_path, "rb") as w:
            ch, rate = w.getnchannels(), w.getframerate()
            chunk = 256
            for i in range(0, w.getnframes(), chunk):
                pcm = w.readframes(chunk)
                events.append((t_start + i / rate, "audio", protocol.Audio(0, i, rate, ch, pcm)))
    events.sort(key=lambda e: e[0])
    return hello, events


def replay_source(rec_dir, speed, loop_forever, stream: Stream, stop: threading.Event):
    hello, events = load_replay(rec_dir)
    log.info("replaying %s: %d messages", rec_dir, len(events))
    while not stop.is_set():
        stream.link = "replay"
        stream.on_message("hello", time.time(), hello)
        if events:
            t0, wall0 = events[0][0], time.monotonic()
            for t, kind, obj in events:
                delay = (t - t0) / speed - (time.monotonic() - wall0)
                if delay > 0 and stop.wait(delay):
                    return
                if kind == "image":
                    cam, path = obj
                    with open(path, "rb") as f:
                        obj = protocol.Image(cam, 0, 0, f.read())
                stream.on_message(kind, t, obj)
        if not loop_forever:
            stream.link = "replay finished"
            return
        if stream.slam:
            stream.slam.request_reset()  # the recording starts over: so does the map


# ------------------------------------------------------------------ SLAM ----


class SlamWorker(threading.Thread):
    """Runs VGGT-SLAM on the newest frame of one camera; older frames are
    skipped if it falls behind. The models load here, on the first frame, so
    loading never holds up the link. The GUI reads snap, map and feats."""

    def __init__(self, cam_id: int, calib: str | None, hfov: float, cfg):
        super().__init__(daemon=True, name="slam")
        self.cam_id = cam_id
        self.calib = calib
        self.hfov = hfov
        self.cfg = cfg
        self.camera = None
        self.slam = None
        self.status = "waiting for the first frame"
        self.error: str | None = None
        self.cv = threading.Condition()
        self.slot = None
        self.reset_requested = False
        self.snap: dict | None = None             # Slam.snapshot()
        self.map: tuple | None = None              # (X (N,3) float32, colours (N,3) uint8), display coordinates
        self.map_id = 0                            # bumped when map changes
        self.feats: tuple | None = None            # (image w, h, corners (N,2))
        self._map_version = -1
        self._map_time = 0.0

    def configure(self, hello):
        if self.camera is None:
            from slam import camera_for
            self.camera = camera_for(hello, self.cam_id, self.calib, self.hfov)

    def submit(self, ts, jpeg):
        with self.cv:
            self.slot = (ts, jpeg)
            self.cv.notify()

    def add_imu(self, ts, q):
        if self.slam is not None:
            self.slam.add_imu(ts, q)

    def request_reset(self):
        self.reset_requested = True

    def shutdown(self, timeout=10.0):
        """Waits for a submap still on the GPU, so exiting doesn't tear CUDA
        down under it."""
        if self.slam is not None and self.slam.busy.acquire(timeout=timeout):
            self.slam.busy.release()

    def _load(self):
        from slam import Slam
        self.status = "loading VGGT-SLAM (the first run downloads ~5 GB)"
        try:
            self.slam = Slam(self.camera, self.cfg)
            self.status = "running"
            log.info("SLAM on cam%d", self.cam_id)
        except Exception as e:  # no GPU, not installed, download failed...
            log.exception("SLAM is off")
            self.error = f"SLAM is off: {e}"

    def run(self):
        while True:
            with self.cv:
                while self.slot is None:
                    self.cv.wait()
                ts, jpeg = self.slot
                self.slot = None
            if self.slam is None:
                if self.camera is not None and not self.error:
                    self._load()
                continue
            if self.reset_requested:
                self.reset_requested = False
                self.slam.reset()
            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            try:
                kps, _ = self.slam.process(img, ts)
            except Exception:  # keep the viewer alive whatever SLAM does
                log.exception("SLAM failed on a frame; resetting the map")
                self.slam.reset()
                continue
            self.feats = (img.shape[1], img.shape[0], np.asarray(kps))
            self.snap = self.slam.snapshot()
            now = time.monotonic()
            if self.slam.map_version != self._map_version and now - self._map_time > 1.0:
                self._map_version, self._map_time = self.slam.map_version, now
                self.map = self.slam.map_arrays()
                self.map_id += 1


# ----------------------------------------------------------------- audio ----


class AudioOut:
    """Plays the received PCM through pygame's mixer, in short chunks with a
    small jitter buffer. Rebuffers after an underrun and drops audio if the
    buffer grows, so the delay stays about 0.1-0.2 s."""

    CHUNK_S, TARGET_S, MAX_S = 0.06, 0.12, 0.5

    def __init__(self, enabled=True):
        self.enabled = enabled
        self.src = None    # (rate, channels) of the stream
        self.mix = None    # (rate, size, channels) of the mixer
        self.channel = None
        self.primed = False
        self.muted = False
        self.volume = 0.8
        self.error = None

    def _open(self, rate, ch):
        self.src = (rate, ch)
        try:
            if pygame.mixer.get_init():
                pygame.mixer.quit()
            pygame.mixer.init(frequency=rate, size=-16, channels=ch, buffer=512, allowedchanges=0)
            self.mix = pygame.mixer.get_init()
            self.channel = pygame.mixer.Channel(0)
            self.error = None
        except pygame.error as e:
            self.mix, self.error = None, f"no audio output: {e}"
            log.warning(self.error)

    def _convert(self, pcm):
        rate, ch = self.src
        mrate, _, mch = self.mix
        if (rate, ch) == (mrate, mch):
            return pcm
        x = np.frombuffer(pcm, "<i2").reshape(-1, ch).astype(np.float32)
        if mch != ch:
            x = x.mean(axis=1, keepdims=True) if mch == 1 else np.repeat(x[:, :1], mch, axis=1) if ch == 1 else x[:, :mch]
        if mrate != rate and len(x) > 1:
            t = np.linspace(0, len(x) - 1, max(1, round(len(x) * mrate / rate)))
            x = np.stack([np.interp(t, np.arange(len(x)), x[:, c]) for c in range(x.shape[1])], axis=1)
        return np.clip(x, -32768, 32767).astype("<i2").tobytes()

    def buffered_s(self, stream: Stream):
        if not stream.audio_rate:
            return 0.0
        return len(stream.audio) / (2 * stream.audio_ch * stream.audio_rate)

    def pump(self, stream: Stream):
        with stream.lock:
            rate, ch = stream.audio_rate, stream.audio_ch
            if not rate:
                return
            if not self.enabled:
                stream.audio.clear()
                return
            if (rate, ch) != self.src:
                self._open(rate, ch)
            if self.mix is None:
                stream.audio.clear()
                return
            bpf = 2 * ch
            avail = len(stream.audio)
            if avail > self.MAX_S * rate * bpf:  # too far behind: skip ahead
                cut = (avail - int(self.TARGET_S * rate) * bpf) // bpf * bpf
                del stream.audio[:cut]
                avail -= cut
            if not self.primed:
                if avail < self.TARGET_S * rate * bpf:
                    return
                self.primed = True
            if self.channel.get_queue() is not None:
                return  # a chunk is already waiting in the mixer
            n = int(self.CHUNK_S * rate) * bpf
            if avail < n:
                self.primed = False  # underrun: wait for the buffer to refill
                return
            pcm = bytes(stream.audio[:n])
            del stream.audio[:n]
        snd = pygame.mixer.Sound(buffer=self._convert(pcm))
        snd.set_volume(0.0 if self.muted else self.volume)
        if self.channel.get_busy():
            self.channel.queue(snd)
        else:
            self.channel.play(snd)


# --------------------------------------------------------------- the map ----

BG, PANEL, TEXT, MUTED, OK, WARN, BAD = (14, 17, 21), (26, 31, 38), (220, 226, 232), (130, 140, 150), \
    (63, 224, 141), (240, 200, 60), (240, 90, 80)
TRAJ, PRED, KF, GRID = (63, 182, 125), (240, 160, 64), (90, 166, 240), (30, 37, 45)


class MapView:
    """The SLAM map in 3D, projected with numpy into a pygame surface.
    Display coordinates: x right, y forward, z up (gravity once the IMU is
    calibrated, else the first camera's up)."""

    NEAR = 0.02

    def __init__(self):
        self.fov = math.radians(55)
        self.reset_view()
        self.follow = True
        self.color_height = False
        self.user_moved = -1e9
        self.X = np.zeros((0, 3), np.float32)
        self.col = np.zeros((0, 3), np.uint8)
        self.dirty = True

    def reset_view(self):
        self.az, self.el, self.dist = -2.2, 0.6, 6.0
        self.target = np.zeros(3)
        self.user_zoomed = False
        self.dirty = True

    def top_view(self):
        self.el, self.az = 1.5, -math.pi / 2
        self.dirty = True

    def set_map(self, X, col):
        self.X, self.col = X, col
        if not self.user_zoomed and len(X) > 20:  # map units are arbitrary: fit the zoom to the map
            d = np.linalg.norm(X[:: max(1, len(X) // 2000)] - self.target, axis=1)
            self.dist = max(0.5, 2.2 * float(np.percentile(d, 80)))
        self.dirty = True

    # ----------------------------------------------------------- input ----
    def orbit(self, dx, dy):
        self.az -= dx * 0.008
        self.el = float(np.clip(self.el + dy * 0.008, -1.5, 1.5))
        self.user_moved = time.monotonic()
        self.dirty = True

    def pan(self, dx, dy, height):
        _, right, up, _ = self._basis()
        k = self.dist * 2 * math.tan(self.fov / 2) / height
        self.target = self.target - right * dx * k + up * dy * k
        self.user_moved = time.monotonic()
        self.dirty = True

    def zoom(self, steps):
        self.dist = float(np.clip(self.dist * 0.88 ** steps, 0.05, 1e4))
        self.user_zoomed = True
        self.dirty = True

    # ------------------------------------------------------- projection ----
    def _basis(self):
        ce, se, ca, sa = math.cos(self.el), math.sin(self.el), math.cos(self.az), math.sin(self.az)
        eye = self.target + self.dist * np.array([ce * ca, ce * sa, se])
        fwd = (self.target - eye) / self.dist
        right = np.cross(fwd, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        return eye, right, np.cross(right, fwd), fwd

    def _project(self, P, w, h):
        eye, right, up, fwd = self._basis()
        d = np.asarray(P, np.float64).reshape(-1, 3) - eye
        z = d @ fwd
        f = (h / 2) / math.tan(self.fov / 2)
        zs = np.where(z > self.NEAR, z, np.inf)
        return w / 2 + f * (d @ right) / zs, h / 2 - f * (d @ up) / zs, z

    def _polyline(self, surf, P, color, width=2):
        if len(P) < 2:
            return
        u, v, z = self._project(P, *surf.get_size())
        for i in range(len(P) - 1):
            if z[i] > self.NEAR and z[i + 1] > self.NEAR:
                pygame.draw.line(surf, color, (u[i], v[i]), (u[i + 1], v[i + 1]), width)

    # ------------------------------------------------------------- draw ----
    def update(self, snap):
        """Eases the view towards the camera when following."""
        if not (self.follow and snap and snap.get("pose")) or time.monotonic() - self.user_moved < 3.0:
            return
        p = np.array(snap["pose"]["p"])
        step = (p - self.target) * 0.15
        if np.linalg.norm(step) > 1e-4 * self.dist:
            self.target = self.target + step
            self.dirty = True

    def draw(self, surf, snap):
        surf.fill(BG)
        w, h = surf.get_size()
        traj = np.array(snap["traj"]) if snap and snap.get("traj") else np.zeros((0, 3))

        # ground grid, one metre... or whatever the map's unit is, scaled to the zoom
        gz = traj[len(traj) // 2][2] - 1 if len(traj) else self.target[2] - 1
        step = 10 ** round(math.log10(self.dist / 8))
        cx, cy = (round(c / step) * step for c in self.target[:2])
        span = np.linspace(-10 * step, 10 * step, 21)
        for i in range(-10, 11):
            self._polyline(surf, np.c_[np.full(21, cx + i * step), cy + span, np.full(21, gz)], GRID, 1)
            self._polyline(surf, np.c_[cx + span, np.full(21, cy + i * step), np.full(21, gz)], GRID, 1)

        # map points, far ones first, 2x2 pixels each
        if len(self.X):
            u, v, z = self._project(self.X, w, h)
            ok = (z > self.NEAR) & (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
            order = np.argsort(-z[ok])
            iu, iv = u[ok][order].astype(int), v[ok][order].astype(int)
            col = self._height_colours() if self.color_height else self.col
            col = col[ok][order]
            px = pygame.surfarray.pixels3d(surf)
            for du, dv in ((0, 0), (1, 0), (0, 1), (1, 1)):
                px[iu + du, iv + dv] = col
            del px

        if snap:
            self._polyline(surf, traj, TRAJ, 2)
            if snap.get("kfs"):
                u, v, z = self._project(snap["kfs"], w, h)
                for a, b in zip(u[z > self.NEAR], v[z > self.NEAR]):
                    pygame.draw.rect(surf, KF, (a - 2, b - 2, 4, 4))
            if snap.get("pred"):
                self._polyline(surf, np.array(snap["pred"]), PRED, 2)
            if snap.get("pose"):
                self._frustum(surf, np.array(snap["pose"]["p"]), np.array(snap["pose"]["R"]).reshape(3, 3))
        self.dirty = False

    def _height_colours(self):
        z = self.X[:, 2]
        lo, hi = np.percentile(z, [5, 95]) if len(z) else (0, 1)
        t = np.clip((z - lo) / max(hi - lo, 1e-9), 0, 1)
        stops = np.array([[40, 90, 220], [40, 200, 170], [240, 220, 60], [240, 90, 60]], float)
        x = t * (len(stops) - 1)
        i = np.minimum(x.astype(int), len(stops) - 2)
        f = (x - i)[:, None]
        return (stops[i] * (1 - f) + stops[i + 1] * f).astype(np.uint8)

    def _frustum(self, surf, C, R):
        """The latest keyframe's camera: R's columns are its axes (x right, y down, z forward)."""
        k = self.dist * 0.05
        corners = [C + k * (R @ np.array([sx * 0.6, sy * 0.45, 1.0])) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        for c in corners:
            self._polyline(surf, np.array([C, c]), TEXT, 2)
        self._polyline(surf, np.array(corners + corners[:1]), TEXT, 2)
        self._polyline(surf, np.array([C - k * 0.45 * R[:, 1], C - k * 0.9 * R[:, 1]]), OK, 2)  # "up" tick


# ------------------------------------------------------------------- GUI ----

M, LABEL_H, BAR_H = 12, 52, 96


class Gui:
    def __init__(self, stream: Stream, args):
        self.stream = stream
        self.args = args
        self.slam: SlamWorker | None = stream.slam
        self.scale = args.scale or (1.25 if self.slam else 2.0)
        self.audio = AudioOut(enabled=not args.no_audio)
        self.surfaces: dict[int, pygame.Surface] = {}
        self._raw: dict[int, pygame.Surface] = {}  # latest frame per camera, unscaled
        self.frames: dict[int, np.ndarray] = {}
        self.cam_size = None
        self.mapview = MapView() if self.slam else None
        self.map_id = -1
        self.drag = None  # "orbit" | "pan"

    def _layout(self, size):
        """Without SLAM: the cameras side by side. With SLAM: stacked on the
        left, the map in a square panel on the right."""
        self.cam_size = size
        sw, sh = round(size[0] * self.scale), round(size[1] * self.scale)
        self.slot = (sw, sh)
        if self.slam:
            col_h = 2 * (sh + LABEL_H)
            self.cam_pos = [(M, M), (M, M + sh + LABEL_H)]
            self.map_rect = pygame.Rect(2 * M + sw, M, col_h, col_h)
            w, h = 3 * M + sw + col_h, M + col_h + BAR_H
            self.map_surf = pygame.Surface(self.map_rect.size)
            if self.mapview:
                self.mapview.dirty = True
        else:
            self.cam_pos = [(M, M), (2 * M + sw, M)]
            w, h = 3 * M + 2 * sw, M + sh + LABEL_H + BAR_H
        self.screen = pygame.display.set_mode((w, h))
        self.surfaces = {cid: pygame.transform.scale(s, self.slot) for cid, s in self._raw.items()}

    def _update_frames(self):
        with self.stream.lock:
            new = {cid: c.jpeg for cid, c in self.stream.cams.items() if c.new}
            for cid in new:
                self.stream.cams[cid].new = False
        for cid, jpeg in new.items():
            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            h, w = img.shape[:2]
            rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            self._raw[cid] = pygame.image.frombuffer(rgb.tobytes(), (w, h), "RGB").copy()
            if (w, h) != self.cam_size:
                self._layout((w, h))
            self.frames[cid] = img
            self.surfaces[cid] = pygame.transform.scale(self._raw[cid], self.slot)

    def _text(self, s, pos, color=TEXT, font=None):
        self.screen.blit((font or self.font).render(s, True, color), pos)

    def _backdrop(self, rect):
        shade = pygame.Surface(rect.size, pygame.SRCALPHA)
        shade.fill((*BG, 215))
        self.screen.blit(shade, rect.topleft)

    # --------------------------------------------------------- cameras ----
    def _draw_cameras(self):
        st, scr = self.stream, self.screen
        now = time.monotonic()
        target = st.hello.get("fps")
        names = {c.get("id"): c.get("name", "") for c in st.hello.get("cameras", [])}
        for cid in (0, 1):
            x, y = self.cam_pos[cid]
            rect = pygame.Rect(x, y, *self.slot)
            if cid in self.surfaces:
                scr.blit(self.surfaces[cid], rect)
                self._draw_feats(cid, rect)
            else:
                pygame.draw.rect(scr, PANEL, rect)
                self._text("waiting for frames", (x + 12, y + 12), MUTED)
            with st.lock:
                c = st.cams.get(cid)
                fps = sum(1 for t in c.arrivals if now - t <= FPS_WINDOW_S) / FPS_WINDOW_S if c else 0.0
                age = now - c.last if c and c.last else None
                received, gaps = (c.received, c.gaps) if c else (0, 0)
            color = OK if target and fps >= 0.9 * target else WARN if fps > 0 else BAD
            label = f"cam{cid} {names.get(cid, '')}".strip()
            if self.slam and cid == self.slam.cam_id:
                label += " · SLAM"
            line = f"{label}   {fps:4.1f}" + (f" / {target}" if target else "") + " fps"
            self._text(line, (x, y + self.slot[1] + 6), color, self.big)
            stale = f"   no frame for {age:.1f} s" if age is not None and target and age > 3.0 / target else ""
            self._text(f"{received} frames · {gaps} long gaps{stale}", (x, y + self.slot[1] + 30),
                       BAD if stale else MUTED)

    def _draw_feats(self, cid, rect):
        """The corners SLAM tracks to pick keyframes, on the SLAM camera."""
        if not (self.slam and cid == self.slam.cam_id and self.slam.feats is not None):
            return
        w, h, pts = self.slam.feats
        if len(pts) == 0:
            return
        sx, sy = rect.w / w, rect.h / h
        for u, v in pts:
            pygame.draw.rect(self.screen, OK, (rect.x + u * sx - 1, rect.y + v * sy - 1, 3, 3))

    # ------------------------------------------------------------- map ----
    def _draw_map(self):
        sw, mv, r = self.slam, self.mapview, self.map_rect
        if sw.map_id != self.map_id and sw.map is not None:
            self.map_id = sw.map_id
            mv.set_map(*sw.map)
        snap = sw.snap
        if snap is not self._last_snap:
            self._last_snap = snap
            mv.dirty = True
        mv.update(snap)
        if mv.dirty:
            mv.draw(self.map_surf, snap)
        self.screen.blit(self.map_surf, r)
        pygame.draw.rect(self.screen, PANEL, r, 1)

        x, y = r.x + 10, r.y + 8
        if sw.error or snap is None:
            self._backdrop(pygame.Rect(r.x, r.y, r.w, 34))
        if sw.error:
            self._text(sw.error[:110], (x, y), BAD)
            return
        if snap is None:
            self._text(f"VGGT-SLAM · cam{sw.cam_id} · {sw.status}", (x, y), WARN)
            return
        st = snap["state"]
        imu = snap.get("imu") or {}
        imu_s = (f"calibrated (fit {imu['err_deg']}°)" if imu.get("status") == "calibrated"
                 else f"calibrating ({imu.get('samples', 0)} keyframes; turn and nod the head)"
                 if imu.get("status") == "calibrating" else imu.get("status", "off"))
        lines = [
            f"keyframes {snap['keyframes']} · map points {snap['points']:,}",
            f"next submap {snap['queued']}/{snap['target']} keyframes" + (" · GPU busy" if snap["gpu_busy"] else ""),
            f"submaps {snap['submaps']} · loops closed {snap['loops']} · {snap['submap_s']} s per submap",
            f"map resets {snap['resets']} · IMU up: {imu_s}",
        ]
        if snap["state"] == "INIT":
            lines.append("move the head to collect keyframes: the map starts after the first submap")
        width = max(self.font.size(s)[0] for s in lines) + 24
        self._backdrop(pygame.Rect(r.x, r.y, max(width, self.big.size("VGGT-SLAM · cam0 · TRACKING")[0] + 24),
                                   36 + 20 * len(lines)))
        self._text(f"VGGT-SLAM · cam{sw.cam_id} · {st}", (x, y), OK if st == "TRACKING" else WARN, self.big)
        for i, s in enumerate(lines):
            self._text(s, (x, y + 28 + 20 * i), MUTED)
        # legend and controls
        ly = r.bottom - 64
        self._backdrop(pygame.Rect(r.x, ly - 4, r.w, r.bottom - ly + 4))
        lx = x
        for color, name in ((TRAJ, "trajectory"), (KF, "keyframes"), (TEXT, "latest keyframe"), (PRED, "next 1 s")):
            pygame.draw.rect(self.screen, color, (lx, ly + 5, 10, 10))
            self._text(name, (lx + 14, ly + 1), MUTED)
            lx += 30 + self.font.size(name)[0]
        flags = ("follow on" if mv.follow else "follow off") + (" · height colours" if mv.color_height else "")
        self._text("drag: orbit · right-drag or shift-drag: pan · wheel: zoom", (x, ly + 22), MUTED)
        self._text(f"T top view · F follow · H height colours · V reset view · X reset map   [{flags}]",
                   (x, ly + 42), MUTED)

    def _map_event(self, ev):
        if not self.mapview:
            return
        mv = self.mapview
        if ev.type == pygame.MOUSEBUTTONDOWN and self.map_rect.collidepoint(ev.pos) and ev.button in (1, 3):
            shift = pygame.key.get_mods() & pygame.KMOD_SHIFT
            self.drag = "pan" if ev.button == 3 or shift else "orbit"
        elif ev.type == pygame.MOUSEBUTTONUP and ev.button in (1, 3):
            self.drag = None
        elif ev.type == pygame.MOUSEMOTION and self.drag:
            dx, dy = ev.rel
            if self.drag == "orbit":
                mv.orbit(dx, dy)
            else:
                mv.pan(dx, dy, self.map_rect.h)
        elif ev.type == pygame.MOUSEWHEEL and self.map_rect.collidepoint(pygame.mouse.get_pos()):
            mv.zoom(ev.y)
        elif ev.type == pygame.KEYDOWN:
            if ev.key == pygame.K_t:
                mv.top_view()
            elif ev.key == pygame.K_f:
                mv.follow = not mv.follow
            elif ev.key == pygame.K_h:
                mv.color_height = not mv.color_height
                mv.dirty = True
            elif ev.key == pygame.K_v:
                mv.reset_view()
            elif ev.key == pygame.K_x:
                self.slam.request_reset()
                mv.set_map(np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8))

    # -------------------------------------------------------- the rest ----
    def _draw_bar(self):
        st, scr = self.stream, self.screen
        y = scr.get_height() - BAR_H + 10
        pygame.draw.rect(scr, PANEL, (0, y - 10, scr.get_width(), BAR_H))
        link_color = OK if st.link in ("connected", "replay") else WARN
        self._text(f"link: {st.link}   {st.kbps():5.1f} KB/s", (M, y), link_color)
        if st.recording:
            self._text(f"recording to {st.recording}", (M, y + 24), BAD)
        ax = scr.get_width() // 2 - 120
        levels = st.audio_level if time.monotonic() - st.audio_last < 0.5 else [0.0, 0.0]
        for i, (name, level) in enumerate(zip(("L", "R"), levels)):
            yy = y + i * 20
            self._text(name, (ax, yy))
            pygame.draw.rect(scr, BG, (ax + 20, yy + 3, 160, 12))
            pygame.draw.rect(scr, OK, (ax + 20, yy + 3, min(160, int(level * 640)), 12))
        if st.audio_rate:
            lost = st.audio_lost_frames / st.audio_rate
            state = self.audio.error or ("muted" if self.audio.muted else f"volume {round(self.audio.volume * 100)} %")
            self._text(f"{st.audio_rate / 1000:g} kHz {'mono' if st.audio_ch == 1 else 'stereo'} · buffer "
                       f"{round(self.audio.buffered_s(st) * 1000)} ms · lost {lost:.1f} s · {state}",
                       (ax + 192, y), MUTED)
        else:
            self._text("no audio yet", (ax + 192, y), MUTED)
        p = st.pose
        if p is not None:
            self._text(f"IMU  yaw {p.yaw:7.1f}°  pitch {p.pitch:6.1f}°  roll {p.roll:6.1f}°", (ax, y + 44))
        self._text("M mute · +/- volume · S snapshot · Q quit", (M, scr.get_height() - 26), MUTED)

    def _snapshot(self):
        stamp = time.strftime("%Y%m%d-%H%M%S")
        for cid, img in self.frames.items():
            cv2.imwrite(f"snapshot-{stamp}-cam{cid}.png", img)
        pygame.image.save(self.screen, f"snapshot-{stamp}-window.png")
        log.info("saved snapshot-%s-*.png in %s", stamp, os.getcwd())

    def run(self):
        pygame.display.init()
        pygame.font.init()
        pygame.display.set_caption("Gladiolus")
        self.font = pygame.font.Font(None, 22)
        self.big = pygame.font.Font(None, 28)
        self._last_snap = None
        self._layout((320, 240))
        clock = pygame.time.Clock()
        t_end = time.monotonic() + self.args.run_for if self.args.run_for else None
        while t_end is None or time.monotonic() < t_end:
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    return
                if ev.type == pygame.KEYDOWN:
                    if ev.key in (pygame.K_q, pygame.K_ESCAPE):
                        return
                    if ev.key == pygame.K_m:
                        self.audio.muted = not self.audio.muted
                    elif ev.key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                        self.audio.volume = min(1.0, self.audio.volume + 0.1)
                    elif ev.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                        self.audio.volume = max(0.0, self.audio.volume - 0.1)
                    elif ev.key == pygame.K_s:
                        self._snapshot()
                self._map_event(ev)
            self._update_frames()
            self.audio.pump(self.stream)
            self.screen.fill(BG)
            self._draw_cameras()
            if self.slam:
                self._draw_map()
            self._draw_bar()
            pygame.display.flip()
            clock.tick(60)
        if self.args.save_frame:
            pygame.image.save(self.screen, self.args.save_frame)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("address", nargs="?", help="UNO Q Bluetooth MAC address")
    ap.add_argument("--channel", type=int, default=1)
    ap.add_argument("--replay", metavar="DIR", help="replay a recording instead of connecting")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed")
    ap.add_argument("--loop", action="store_true", help="replay forever")
    ap.add_argument("--record", metavar="DIR", help="also record live sessions here")
    ap.add_argument("--scale", type=float, help="window pixels per camera pixel (default 2, or 1.25 with --slam)")
    ap.add_argument("--no-audio", action="store_true", help="don't play audio")
    slam = ap.add_argument_group("SLAM (VGGT-SLAM on an NVIDIA GPU; install with setup_vggt_slam.sh)")
    slam.add_argument("--slam", action="store_true", help="run SLAM and show its map")
    slam.add_argument("--slam-cam", type=int, default=0, help="camera used for SLAM")
    slam.add_argument("--calib", help="camera calibration from calibrate.py (undistorts SLAM's input)")
    slam.add_argument("--hfov", type=float, default=75.0, help="field-of-view guess without --calib")
    slam.add_argument("--gpu", type=int, default=0, help="CUDA device")
    slam.add_argument("--submap-size", type=int, default=8, help="keyframes per submap")
    ap.add_argument("--run-for", type=float, help=argparse.SUPPRESS)  # for tests
    ap.add_argument("--save-frame", help=argparse.SUPPRESS)  # for tests: window screenshot at exit
    args = ap.parse_args()
    if not args.address and not args.replay:
        ap.error("give the UNO Q's Bluetooth address, or --replay DIR")
    if not args.replay:
        require_bluetooth()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")

    worker = None
    if args.slam:
        from slam import SlamConfig
        worker = SlamWorker(args.slam_cam, args.calib, args.hfov, SlamConfig(gpu=args.gpu, submap_size=args.submap_size))
        worker.start()
    stream, stop = Stream(worker), threading.Event()
    if args.replay:
        src = threading.Thread(target=replay_source, args=(args.replay, args.speed, args.loop, stream, stop), daemon=True)
    else:
        src = threading.Thread(target=bluetooth_source, args=(args.address, args.channel, stream, args.record, stop),
                               daemon=True)
    src.start()
    try:
        Gui(stream, args).run()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        sock = stream.sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)  # wakes the source thread so the recording is closed
            except OSError:
                pass
        src.join(timeout=3)
        pygame.quit()
        if worker is not None:
            worker.shutdown()
            logging.shutdown()
            # Skip interpreter teardown: PyTorch's CUDA threads can abort it.
            os._exit(0)


if __name__ == "__main__":
    main()
