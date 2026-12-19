"""Settings for the UNO Q side. Edit here, or override any key with a JSON
file passed as GLADIOLUS_CONFIG=/path/to/config.json."""
import json
import os

CONFIG = {
    # Nano 33 BLE on the USB hub. None = auto-detect by USB VID/PID.
    "nano_port": None,

    # Cameras. Prefer stable /dev/v4l/by-id/... or /dev/v4l/by-path/... paths
    # (run `ls -l /dev/v4l/by-id`), since /dev/videoN order can change.
    # roll_deg: how far the camera image appears rotated counter-clockwise;
    # each frame is rotated back by this amount. Flip the sign if it gets worse.
    "cameras": [
        {"id": 0, "name": "left", "device": "/dev/video0", "roll_deg": 0.0},
        {"id": 1, "name": "right", "device": "/dev/video2", "roll_deg": 0.0},
    ],
    "capture_size": [640, 480],   # requested from the OV2735 (MJPG)
    "output_size": [320, 240],    # sent over Bluetooth
    "jpeg_quality": 70,
    "fps": 5,                     # per camera, sent over Bluetooth

    # Bluetooth RFCOMM server. The receiver connects to this channel.
    "rfcomm_channel": 1,
}

_override = os.environ.get("GLADIOLUS_CONFIG")
if _override:
    with open(_override) as f:
        CONFIG.update(json.load(f))
