"""Gladiolus live view: a local web page with both camera streams, live audio,
the headset's pose and the SLAM map.

    python live.py AA:BB:CC:DD:EE:FF            # live from the UNO Q over Bluetooth
    python live.py --replay recordings/<dir>     # replay a recording instead
    then open http://localhost:8080

Options:
    --record DIR      also record the live session (same format as receiver.py)
    --slam-cam N      camera used for SLAM (default 0); --no-slam to turn it off
    --calib FILE      camera calibration from calibrate.py (undistorts SLAM's input)
    --hfov DEG        field-of-view guess when there is no calibration (default 75)
    --gpu N           CUDA device for VGGT-SLAM (default 0)
    --submap-size N   keyframes per VGGT-SLAM submap (default 8)
    --viser-port N    VGGT-SLAM's dense 3D viewer (default 8081; 0 turns it off)
    --port N          web server port (default 8080)
"""
from __future__ import annotations

import argparse
import asyncio
import collections
import csv
import glob
import json
import logging
import math
import os
import struct
import threading
import time
import wave

import cv2
import numpy as np
from aiohttp import WSMsgType, web

from receiver import Receiver, Recorder, connect_rfcomm, require_bluetooth  # also puts protocol.py on the path
from slam import CameraModel, Slam, SlamConfig, camera_for

import protocol  # noqa: E402  (the UNO Q's protocol.py)

log = logging.getLogger("live")
WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")

# Binary WebSocket messages start with one type byte; JSON messages are text.
WS_IMAGE, WS_AUDIO, WS_MAP = 1, 2, 3


def finite(v):
    return None if v is None or not math.isfinite(v) else round(float(v), 5)


# --------------------------------------------------------------- the hub ----


class Client:
    def __init__(self, ws):
        self.ws = ws
        self.audio = False
        self.queue: asyncio.Queue = asyncio.Queue(maxsize=120)

    def offer(self, kind, data):
        if kind == "audio" and not self.audio:
            return
        try:
            self.queue.put_nowait(data)
        except asyncio.QueueFull:
            pass  # a slow browser drops messages instead of building up delay


class Hub:
    """Fans messages from the source and SLAM threads out to the browsers."""

    def __init__(self, loop):
        self.loop = loop
        self.clients: set[Client] = set()
        self.last: dict[str, object] = {}  # latest hello/status/slam/map for new clients
        self.pose = None
        self.pose_sent = None
        self.counts = collections.Counter()
        self.link = "starting"
        self.on_command = None

    # called from any thread
    def post(self, kind, data):
        self.loop.call_soon_threadsafe(self._broadcast, kind, data)

    def set_pose(self, pose):
        self.pose = pose

    def count(self, kind):
        self.counts[kind] += 1

    # event loop only
    def _broadcast(self, kind, data):
        if kind in ("hello", "status", "slam", "map"):
            self.last[kind] = data
        for c in self.clients:
            c.offer(kind, data)

    async def tick(self, slam_cam, source, recording):
        """Pose at up to 30 Hz, status once a second."""
        next_status = time.monotonic()
        last_counts = collections.Counter()
        while True:
            await asyncio.sleep(1 / 30)
            if self.pose is not None and self.pose is not self.pose_sent:
                self.pose_sent = self.pose
                self._broadcast("pose", json.dumps(self.pose))
            now = time.monotonic()
            if now >= next_status:
                rates = {k: self.counts[k] - last_counts[k] for k in ("pose", "audio", "cam0", "cam1")}
                last_counts = self.counts.copy()
                next_status = now + 1.0
                self._broadcast("status", json.dumps({
                    "type": "status", "link": self.link, "source": source, "rates": rates,
                    "recording": recording() if recording else None, "slam_cam": slam_cam,
                    "clients": len(self.clients)}))


# ------------------------------------------------------------------ SLAM ----


class SlamWorker(threading.Thread):
    """Runs SLAM on the newest frame of one camera; older frames are skipped
    if SLAM falls behind. VGGT-SLAM loads here, on the first frame, so that
    loading the models doesn't hold up the Bluetooth link."""

    def __init__(self, hub: Hub, cam_id: int, calib: str | None, hfov: float, cfg: SlamConfig):
        super().__init__(daemon=True, name="slam")
        self.hub = hub
        self.cam_id = cam_id
        self.calib = calib
        self.hfov = hfov
        self.cfg = cfg
        self.camera: CameraModel | None = None
        self.error: str | None = None
        self.slam: Slam | None = None
        self.cv = threading.Condition()
        self.slot = None
        self.reset_requested = False
        self.last_map_version = -1
        self.last_map_time = 0.0

    def configure(self, hello):
        if self.camera is None:
            self.camera = camera_for(hello, self.cam_id, self.calib, self.hfov)

    def _post_state(self, state, error=None):
        self.hub.post("slam", json.dumps({
            "type": "slam", "cam": self.cam_id, "state": state, "error": error, "keyframes": 0, "points": 0,
            "resets": 0, "imu": {"status": "off"}, "pose": None, "traj": [], "kfs": [], "pred": []}))

    def _load(self):
        self._post_state("LOADING")
        try:
            self.slam = Slam(self.camera, self.cfg)
        except Exception as e:  # no GPU, not installed, download failed...
            log.exception("SLAM is off")
            self.error = f"SLAM is off: {e}"
            self._post_state("ERROR", self.error)
            return
        log.info("SLAM on cam%d", self.cam_id)

    def submit(self, ts, jpeg):
        with self.cv:
            self.slot = (ts, jpeg)
            self.cv.notify()

    def add_imu(self, ts, q):
        if self.slam is not None:
            self.slam.add_imu(ts, q)

    def request_reset(self):
        self.reset_requested = True

    def run(self):
        while True:
            with self.cv:
                while self.slot is None:
                    self.cv.wait()
                ts, jpeg = self.slot
                self.slot = None
            if self.slam is None:
                if self.camera is None or self.error:
                    continue
                self._load()
                continue
            if self.reset_requested:
                self.reset_requested = False
                self.slam.reset()
            img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            try:
                kps, tracked = self.slam.process(img, ts)
            except Exception:  # keep the live view alive whatever SLAM does
                log.exception("SLAM failed on a frame; resetting the map")
                self.slam.reset()
                continue
            snap = self.slam.snapshot()
            snap["type"] = "slam"
            snap["cam"] = self.cam_id
            h, w = img.shape[:2]
            snap["feats"] = {"w": w, "h": h, "t": ts,
                             "pts": [[round(float(u), 1), round(float(v), 1), int(k)]
                                     for (u, v), k in zip(kps, tracked)]}
            self.hub.post("slam", json.dumps(snap))
            now = time.monotonic()
            if self.slam.map_version != self.last_map_version and now - self.last_map_time > 1.0:
                self.last_map_version = self.slam.map_version
                self.last_map_time = now
                X, col = self.slam.map_arrays()
                self.hub.post("map", struct.pack("<B3xI", WS_MAP, len(X)) + X.tobytes() + col.tobytes())


# --------------------------------------------------------------- sources ----


class Dispatcher:
    """Turns receiver messages into hub messages, SLAM input and recordings."""

    def __init__(self, hub: Hub, slam: SlamWorker | None, record_dir: str | None):
        self.hub = hub
        self.slam = slam
        self.record_dir = record_dir
        self.recorder: Recorder | None = None

    def start_session(self):
        self.stop_session()
        if self.record_dir:
            self.recorder = Recorder(self.record_dir)

    def stop_session(self):
        if self.recorder:
            self.recorder.close()
            self.recorder = None

    def recording(self):
        return self.recorder.dir if self.recorder else None

    def handle(self, kind, seq, t_host, obj):
        if self.recorder:
            self.recorder.handle(kind, seq, t_host, obj)
        if kind == "hello":
            self.hub.post("hello", json.dumps({"type": "hello", **obj}))
            if self.slam:
                self.slam.configure(obj)
        elif kind == "pose":
            self.hub.count("pose")
            q = [obj.qw, obj.qx, obj.qy, obj.qz]
            self.hub.set_pose({
                "type": "pose", "t": t_host,
                "ypr": [finite(obj.yaw), finite(obj.pitch), finite(obj.roll)],
                "q": [finite(v) for v in q],
                "acc": [finite(obj.ax), finite(obj.ay), finite(obj.az)],
                "gyro": [finite(obj.gx), finite(obj.gy), finite(obj.gz)],
                "accuracy": finite(obj.accuracy)})
            if self.slam and all(math.isfinite(v) for v in q):
                self.slam.add_imu(t_host, q)
        elif kind == "audio":
            self.hub.count("audio")
            self.hub.post("audio", struct.pack("<BBH", WS_AUDIO, obj.channels, obj.rate_hz) + obj.pcm)
        elif kind == "image":
            self.hub.count(f"cam{obj.cam}")
            self.hub.post("image", struct.pack("<BB", WS_IMAGE, obj.cam) + obj.jpeg)
            if self.slam and obj.cam == self.slam.cam_id:
                self.slam.submit(t_host, obj.jpeg)


def bluetooth_source(address, channel, hub: Hub, disp: Dispatcher):
    while True:
        try:
            hub.link = "connecting"
            log.info("connecting to %s channel %d", address, channel)
            with connect_rfcomm(address, channel) as sock:
                hub.link = "connected"
                disp.start_session()
                try:
                    for msg in Receiver(sock).messages():
                        disp.handle(*msg)
                finally:
                    disp.stop_session()
        except (OSError, ConnectionError, protocol.ProtocolError) as e:
            hub.link = "retrying"
            log.warning("link lost: %s; retrying in 3 s", e)
            time.sleep(3)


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


def replay_source(rec_dir, speed, loop_forever, hub: Hub, disp: Dispatcher):
    hello, events = load_replay(rec_dir)
    log.info("replaying %s: %d messages", rec_dir, len(events))
    while True:
        hub.link = "replay"
        disp.start_session()
        disp.handle("hello", 0, time.time(), hello)
        if events:
            t0, wall0 = events[0][0], time.monotonic()
            for seq, (t, kind, obj) in enumerate(events):
                delay = (t - t0) / speed - (time.monotonic() - wall0)
                if delay > 0:
                    time.sleep(delay)
                if kind == "image":
                    cam, path = obj
                    with open(path, "rb") as f:
                        obj = protocol.Image(cam, 0, 0, f.read())
                disp.handle(kind, seq, t, obj)
        disp.stop_session()
        if not loop_forever:
            hub.link = "replay finished"
            return
        if disp.slam:
            disp.slam.request_reset()


# ------------------------------------------------------------------- web ----


async def index(request):
    return web.FileResponse(os.path.join(WEB_DIR, "index.html"))


async def ws_handler(request):
    hub: Hub = request.app["hub"]
    ws = web.WebSocketResponse(heartbeat=20, max_msg_size=1 << 20)
    await ws.prepare(request)
    client = Client(ws)
    for kind in ("hello", "status", "slam", "map"):
        if kind in hub.last:
            client.offer(kind, hub.last[kind])
    hub.clients.add(client)

    async def sender():
        while True:
            msg = await client.queue.get()
            if isinstance(msg, bytes):
                await ws.send_bytes(msg)
            else:
                await ws.send_str(msg)

    task = asyncio.create_task(sender())
    try:
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            try:
                data = json.loads(msg.data)
            except ValueError:
                continue
            if "audio" in data:
                client.audio = bool(data["audio"])
            if data.get("cmd") and hub.on_command:
                hub.on_command(data)
    finally:
        hub.clients.discard(client)
        task.cancel()
    return ws


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("address", nargs="?", help="UNO Q Bluetooth MAC address")
    ap.add_argument("--channel", type=int, default=1)
    ap.add_argument("--replay", metavar="DIR", help="replay a recording instead of connecting")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed")
    ap.add_argument("--loop", action="store_true", help="replay forever")
    ap.add_argument("--record", metavar="DIR", help="also record live sessions here")
    ap.add_argument("--slam-cam", type=int, default=0)
    ap.add_argument("--no-slam", action="store_true")
    ap.add_argument("--calib")
    ap.add_argument("--hfov", type=float, default=75.0)
    ap.add_argument("--gpu", type=int, default=0, help="CUDA device for VGGT-SLAM")
    ap.add_argument("--submap-size", type=int, default=SlamConfig.submap_size)
    ap.add_argument("--viser-port", type=int, default=SlamConfig.viser_port,
                    help="VGGT-SLAM's dense 3D viewer; 0 turns it off")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()
    if not args.address and not args.replay:
        ap.error("give the UNO Q's Bluetooth address, or --replay DIR")
    if not args.replay:
        require_bluetooth()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")

    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    hub = Hub(loop)
    if not args.no_slam and args.viser_port == args.port:
        ap.error("--viser-port must differ from --port")
    slam_cfg = SlamConfig(gpu=args.gpu, submap_size=args.submap_size, viser_port=args.viser_port)
    slam = None if args.no_slam else SlamWorker(hub, args.slam_cam, args.calib, args.hfov, slam_cfg)
    disp = Dispatcher(hub, slam, args.record if not args.replay else None)

    def on_command(data):
        if data.get("cmd") == "slam_reset" and slam:
            slam.request_reset()

    hub.on_command = on_command
    if slam:
        slam.start()
    if args.replay:
        src = threading.Thread(target=replay_source, args=(args.replay, args.speed, args.loop, hub, disp), daemon=True)
        source = f"replay {os.path.basename(os.path.normpath(args.replay))}"
    else:
        src = threading.Thread(target=bluetooth_source, args=(args.address, args.channel, hub, disp), daemon=True)
        source = args.address
    src.start()

    app = web.Application()
    app["hub"] = hub
    app.router.add_get("/", index)
    app.router.add_get("/ws", ws_handler)
    app.router.add_static("/static/", WEB_DIR)

    async def start_tick(app):
        app["tick"] = asyncio.create_task(hub.tick(None if args.no_slam else args.slam_cam, source, disp.recording))

    app.on_startup.append(start_tick)
    log.info("open http://%s:%d", "localhost" if args.host in ("127.0.0.1", "0.0.0.0") else args.host, args.port)
    try:
        web.run_app(app, host=args.host, port=args.port, loop=loop, print=None)
    finally:
        disp.stop_session()


if __name__ == "__main__":
    main()
