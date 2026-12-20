"""Captures, levels (undoes fixed roll tilt), resizes and JPEG-encodes frames."""
from __future__ import annotations

import logging
import threading
import time

import cv2

log = logging.getLogger("camera")


class Camera(threading.Thread):
    """Background thread: calls on_frame(cam_id, width, height, jpeg) at up to `fps`."""

    def __init__(self, cam_cfg: dict, capture_size, output_size, jpeg_quality: int, fps: float, on_frame,
                 capture_fps: float = 15, capture_fourcc: str = "MJPG"):
        super().__init__(daemon=True, name=f"cam{cam_cfg['id']}")
        self.cfg = cam_cfg
        self.capture_size = tuple(capture_size)
        self.capture_fps = capture_fps
        self.fourcc = cv2.VideoWriter_fourcc(*capture_fourcc)
        self.wanted = f"{capture_fourcc} {capture_size[0]}x{capture_size[1]} @ {capture_fps:g} fps"
        self.output_size = tuple(output_size)
        self.encode_params = [cv2.IMWRITE_JPEG_QUALITY, int(jpeg_quality)]
        self.period = 1.0 / fps
        self.on_frame = on_frame
        self.stop_event = threading.Event()
        self._rot = None  # cached affine matrix for leveling

    def _open(self):
        cap = cv2.VideoCapture(self.cfg["device"], cv2.CAP_V4L2)
        if not cap.isOpened():
            return None
        # Two cameras share one USB hub, and each reserves USB bandwidth when it
        # starts streaming. MJPG at a low capture rate keeps that reservation
        # small; uncompressed YUYV at 30 fps would leave no room for the second.
        cap.set(cv2.CAP_PROP_FOURCC, self.fourcc)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.capture_size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.capture_size[1])
        cap.set(cv2.CAP_PROP_FPS, self.capture_fps)
        cap.set(cv2.CAP_PROP_FOURCC, self.fourcc)  # some drivers reset it on resize
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # always grab the freshest frame
        return cap

    @staticmethod
    def describe(cap) -> str:
        """The format the driver actually agreed to, e.g. 'MJPG 640x480 @ 15 fps'."""
        code = int(cap.get(cv2.CAP_PROP_FOURCC))
        fourcc = "".join(chr((code >> 8 * i) & 0xFF) for i in range(4)).strip("\0") or "?"
        w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        return f"{fourcc} {w}x{h} @ {cap.get(cv2.CAP_PROP_FPS):g} fps"

    def process(self, frame):
        frame = cv2.resize(frame, self.output_size, interpolation=cv2.INTER_AREA)
        roll = float(self.cfg.get("roll_deg", 0.0))
        if roll:
            if self._rot is None:
                w, h = self.output_size
                # cv2 angles are counter-clockwise; rotate back by -roll.
                self._rot = cv2.getRotationMatrix2D((w / 2, h / 2), -roll, 1.0)
            frame = cv2.warpAffine(frame, self._rot, self.output_size)
        ok, jpeg = cv2.imencode(".jpg", frame, self.encode_params)
        return jpeg.tobytes() if ok else None

    def run(self) -> None:
        name = f"{self.cfg['name']} ({self.cfg['device']})"
        while not self.stop_event.is_set():
            cap = self._open()
            if cap is None:
                log.warning("camera %s not available, retrying", name)
                time.sleep(2)
                continue
            got = self.describe(cap)
            log.info("camera %s opened: %s", name, got)
            if got != self.wanted:
                log.warning("camera %s ignored the requested mode (%s): pick one it lists in "
                            "`v4l2-ctl -d <device> --list-formats-ext`", name, self.wanted)
            next_t = time.monotonic()
            got_frame = False
            while not self.stop_event.is_set():
                ok = cap.grab()  # keep draining so frames are fresh
                if not ok:
                    if got_frame:
                        log.warning("camera %s read failed", name)
                    else:
                        log.warning("camera %s opened but gave no frame; usually not enough USB "
                                    "bandwidth for both cameras (try a lower capture_fps or "
                                    "capture_size, or check `dmesg | tail`)", name)
                    break
                got_frame = True
                now = time.monotonic()
                if now < next_t:
                    continue
                next_t = max(next_t + self.period, now)
                ok, frame = cap.retrieve()
                if not ok:
                    continue
                jpeg = self.process(frame)
                if jpeg:
                    self.on_frame(self.cfg["id"], *self.output_size, jpeg)
            cap.release()
            time.sleep(1)

    def stop(self) -> None:
        self.stop_event.set()
