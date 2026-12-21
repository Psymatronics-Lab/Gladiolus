"""Gladiolus UNO Q app (runs on the Linux MPU).

Nano (USB serial: pose + audio) --\
                                   >-- Outbox --> Bluetooth RFCOMM --> receiver
Cameras (USB UVC: JPEG frames) ---/

Run inside Arduino App Lab, or directly: `python3 main.py`.
"""
import collections
import logging
import time

import protocol
from bt_link import BtServer, Outbox
from cameras import Camera
from config import CONFIG
from nano_link import NanoLink

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
log = logging.getLogger("main")


STATUS_PERIOD_S = 10
counts = collections.Counter()  # messages received per stream since the last status line


def build():
    outbox = Outbox()

    def on_nano(ptype, payload):
        if ptype in (protocol.POSE, protocol.AUDIO):
            counts[protocol.NAMES[ptype]] += 1
            if ptype == protocol.AUDIO and CONFIG.get("audio_mono"):
                payload = protocol.downmix_audio(payload)
            outbox.put_stream(ptype, payload)  # otherwise forwarded verbatim

    def on_frame(cam, w, h, jpeg):
        counts[f"cam{cam}"] += 1
        outbox.put_image(cam, protocol.encode_image(cam, w, h, jpeg))

    hello = {
        "app": "gladiolus",
        "cameras": CONFIG["cameras"],
        "output_size": CONFIG["output_size"],
        "capture_size": CONFIG["capture_size"],  # lets SLAM work out the pixel aspect ratio
        "fps": CONFIG["fps"],
    }
    workers = [
        BtServer(outbox, CONFIG["rfcomm_channel"], hello),
        NanoLink(on_nano, CONFIG["nano_port"]),
        *[
            Camera(c, CONFIG["capture_size"], CONFIG["output_size"], CONFIG["jpeg_quality"], CONFIG["fps"], on_frame,
                   CONFIG.get("capture_fps", 15), CONFIG.get("capture_fourcc", "MJPG"))
            for c in CONFIG["cameras"]
        ],
    ]
    return outbox, workers


def main():
    outbox, workers = build()
    for w in workers:
        w.start()

    bt = workers[0]
    expected = ["pose", "audio"] + [f"cam{c['id']}" for c in CONFIG["cameras"]]

    def status():
        time.sleep(STATUS_PERIOD_S)
        snap = {k: counts.pop(k, 0) for k in expected}
        rates = " ".join(f"{k}={v / STATUS_PERIOD_S:.1f}/s" for k, v in snap.items())
        img_drop, audio_drop, pose_drop, sent, writes = outbox.take_stats()
        p = STATUS_PERIOD_S
        log.info("%s | receiver=%s sent=%.1fKB/s in %.1f writes/s backlog=%d dropped/s: images=%.1f audio=%.1f "
                 "pose=%.1f", rates, "connected" if bt.connected.is_set() else "waiting", sent / 1024 / p,
                 writes / p, len(outbox.stream), img_drop / p, audio_drop / p, pose_drop / p)
        silent = [k for k, v in snap.items() if v == 0]
        if silent:
            log.warning("no data from: %s", ", ".join(silent))

    try:
        from arduino.app_utils import App  # present when launched by App Lab
    except ImportError:
        App = None

    try:
        if App:
            App.run(user_loop=status)
        else:
            while True:
                status()
    except KeyboardInterrupt:
        pass
    finally:
        for w in workers:
            w.stop()
        # Let camera threads leave OpenCV before the interpreter exits;
        # otherwise Ctrl-C ends in "terminate called ... Aborted".
        for w in workers:
            if isinstance(w, Camera):
                w.join(timeout=2)


if __name__ == "__main__":
    main()
