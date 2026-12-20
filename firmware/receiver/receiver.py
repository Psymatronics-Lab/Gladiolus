"""Gladiolus receiver: connects to the UNO Q over Bluetooth RFCOMM and records
the streams. Works on Linux and Windows (Python's built-in AF_BLUETOOTH).

    python receiver.py AA:BB:CC:DD:EE:FF [--channel 1] [--out recordings] [--show]

Output per session: cam<N>/<seq>.jpg, pose.csv, audio.wav, hello.json.
For the downstream stack, use Receiver(sock).messages() directly.
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import logging
import os
import socket
import sys
import time
import wave

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "unoq", "python"))
import protocol  # noqa: E402  (shared with the UNO Q app)

POSE_FIELDS = [f.name for f in dataclasses.fields(protocol.Pose)]  # t_us, yaw, ...

log = logging.getLogger("receiver")


CONNECT_TIMEOUT_S = 20


def require_bluetooth() -> None:
    """Exits with an explanation if this Python was built without Bluetooth
    sockets (e.g. the Python builds uv downloads)."""
    if not hasattr(socket, "AF_BLUETOOTH"):
        raise SystemExit(f"This Python ({sys.executable}) has no Bluetooth sockets (socket.AF_BLUETOOTH). "
                         "Use the system Python: rm -rf .venv, then run firmware/receiver/setup_vggt_slam.sh "
                         "(or: uv venv --python-preference only-system).")


def connect_rfcomm(address: str, channel: int) -> socket.socket:
    sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
    sock.settimeout(CONNECT_TIMEOUT_S)  # without this a silent board blocks forever
    try:
        sock.connect((address, channel))
    except socket.timeout:
        sock.close()
        raise ConnectionError(
            f"no answer from {address} channel {channel} within {CONNECT_TIMEOUT_S} s: "
            "is main.py running on the UNO Q, and is this PC trusted there?") from None
    except BaseException:
        sock.close()
        raise
    sock.settimeout(None)  # the stream itself blocks normally
    return sock


class Receiver:
    """Decodes messages from a connected stream socket."""

    def __init__(self, sock: socket.socket):
        self.sock = sock

    def _read_exact(self, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("connection closed")
            buf += chunk
        return bytes(buf)

    def messages(self):
        """Yield (kind, seq, t_host, obj); obj is a dict for hello, else Pose/Audio/Image."""
        decoders = {
            protocol.HELLO: lambda p: json.loads(p.decode()),
            protocol.POSE: protocol.decode_pose,
            protocol.AUDIO: protocol.decode_audio,
            protocol.IMAGE: protocol.decode_image,
        }
        while True:
            mtype, seq, t_host, payload = protocol.read_message(self._read_exact)
            if mtype in decoders:
                yield protocol.NAMES[mtype], seq, t_host, decoders[mtype](payload)


class Recorder:
    """Writes a session to disk."""

    def __init__(self, root: str, show: bool = False):
        self.dir = os.path.join(root, time.strftime("%Y%m%d-%H%M%S"))
        os.makedirs(self.dir, exist_ok=True)
        self.pose_f = open(os.path.join(self.dir, "pose.csv"), "w", newline="")
        self.pose_w = csv.writer(self.pose_f)
        self.pose_w.writerow(["t_host", "t_nano_us", *POSE_FIELDS[1:]])
        self.wav = None
        self.next_frame = None
        self.counts = {}
        self.cv2 = None
        if show:
            import cv2
            import numpy as np
            self.cv2, self.np = cv2, np
        log.info("recording to %s", self.dir)

    def handle(self, kind, seq, t_host, obj):
        self.counts[kind] = self.counts.get(kind, 0) + 1
        if kind == "hello":
            with open(os.path.join(self.dir, "hello.json"), "w") as f:
                json.dump(obj, f, indent=2)
        elif kind == "pose":
            self.pose_w.writerow([f"{t_host:.6f}", *(getattr(obj, k) for k in POSE_FIELDS)])
        elif kind == "audio":
            self._audio(obj)
        elif kind == "image":
            cam_dir = os.path.join(self.dir, f"cam{obj.cam}")
            os.makedirs(cam_dir, exist_ok=True)
            with open(os.path.join(cam_dir, f"{seq:08d}_{t_host:.3f}.jpg"), "wb") as f:
                f.write(obj.jpeg)
            if self.cv2:
                img = self.cv2.imdecode(self.np.frombuffer(obj.jpeg, self.np.uint8), self.cv2.IMREAD_COLOR)
                self.cv2.imshow(f"cam{obj.cam}", img)
                self.cv2.waitKey(1)

    def _audio(self, a: protocol.Audio):
        if self.wav is None:
            self.wav = wave.open(os.path.join(self.dir, "audio.wav"), "wb")
            self.wav.setnchannels(a.channels)
            self.wav.setsampwidth(2)
            self.wav.setframerate(a.rate_hz)
            self.next_frame = a.frame_idx
        gap = (a.frame_idx - self.next_frame) & 0xFFFFFFFF
        if 0 < gap < a.rate_hz * 5:  # fill dropped packets with silence
            self.wav.writeframes(b"\x00" * gap * a.channels * 2)
        self.wav.writeframes(a.pcm)
        self.next_frame = (a.frame_idx + len(a.pcm) // (2 * a.channels)) & 0xFFFFFFFF

    def close(self):
        self.pose_f.close()
        if self.wav:
            self.wav.close()
        log.info("saved %s: %s", self.dir, self.counts)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("address", help="UNO Q Bluetooth MAC address")
    ap.add_argument("--channel", type=int, default=1)
    ap.add_argument("--out", default="recordings")
    ap.add_argument("--show", action="store_true", help="display camera frames (needs opencv)")
    args = ap.parse_args()
    require_bluetooth()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    while True:  # reconnect forever; each connection is a new session
        try:
            log.info("connecting to %s channel %d", args.address, args.channel)
            with connect_rfcomm(args.address, args.channel) as sock:
                rec = Recorder(args.out, args.show)
                try:
                    for msg in Receiver(sock).messages():
                        rec.handle(*msg)
                finally:
                    rec.close()
        except KeyboardInterrupt:
            break
        except (OSError, ConnectionError, protocol.ProtocolError) as e:
            log.warning("link lost: %s; retrying in 3 s", e)
            time.sleep(3)


if __name__ == "__main__":
    main()
