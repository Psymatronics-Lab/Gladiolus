"""Gladiolus UNO Q app (runs on the Linux MPU).

Nano (USB serial: pose + audio) --\
                                   >-- Outbox --> Bluetooth RFCOMM --> receiver
Cameras (USB UVC: JPEG frames) ---/

Run inside Arduino App Lab, or directly: `python3 main.py`.
"""
import logging
import time

import protocol
from bt_link import BtServer, Outbox
from cameras import Camera
from config import CONFIG
from nano_link import NanoLink

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
log = logging.getLogger("main")


def build():
    outbox = Outbox()

    def on_nano(ptype, payload):
        if ptype in (protocol.POSE, protocol.AUDIO):
            outbox.put_stream(ptype, payload)  # forwarded verbatim

    def on_frame(cam, w, h, jpeg):
        outbox.put_image(cam, protocol.encode_image(cam, w, h, jpeg))

    hello = {
        "app": "gladiolus",
        "cameras": CONFIG["cameras"],
        "output_size": CONFIG["output_size"],
        "fps": CONFIG["fps"],
    }
    workers = [
        BtServer(outbox, CONFIG["rfcomm_channel"], hello),
        NanoLink(on_nano, CONFIG["nano_port"]),
        *[
            Camera(c, CONFIG["capture_size"], CONFIG["output_size"], CONFIG["jpeg_quality"], CONFIG["fps"], on_frame)
            for c in CONFIG["cameras"]
        ],
    ]
    return outbox, workers


def main():
    outbox, workers = build()
    for w in workers:
        w.start()

    def status():
        time.sleep(10)
        log.info("backlog=%d images_dropped=%d", len(outbox.stream), outbox.dropped_images)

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


if __name__ == "__main__":
    main()
