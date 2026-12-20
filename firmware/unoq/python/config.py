"""Settings for the UNO Q side. Edit here, or override any key with a JSON
file passed as GLADIOLUS_CONFIG=/path/to/config.json."""
import json
import os

CONFIG = {
    # Nano ESP32 on the USB hub. None = auto-detect by USB VID/PID.
    "nano_port": None,

    # Cameras. Both OV2735 modules report the same USB serial number, so
    # /dev/v4l/by-id cannot tell them apart. These by-path names follow the
    # physical USB hub port instead (run `ls -l /dev/v4l/by-path`): keep each
    # camera plugged into the same port. /dev/videoN order can change.
    # roll_deg: how far the camera image appears rotated counter-clockwise;
    # each frame is rotated back by this amount. Flip the sign if it gets worse.
    "cameras": [
        {"id": 0, "name": "left",
         "device": "/dev/v4l/by-path/platform-xhci-hcd.2.auto-usb-0:1.2:1.0-video-index0",
         "roll_deg": 0.0},
        {"id": 1, "name": "right",
         "device": "/dev/v4l/by-path/platform-xhci-hcd.2.auto-usb-0:1.3:1.0-video-index0",
         "roll_deg": 0.0},
    ],
    # Requested camera mode. It must be one the camera lists in
    # `v4l2-ctl -d /dev/video0 --list-formats-ext`, or the driver picks
    # another one. These cameras offer:
    #   MJPG 1920x1080 / 1280x720 @ 30 fps
    #   YUYV 1920x1080 @ 5 fps, 1280x720 @ 10 or 5 fps
    # Both cameras share one USB hub. MJPG reserves nearly all of it, so only
    # one camera can stream. YUYV fits both once uvcvideo reserves only what
    # the mode needs, via the uvcvideo quirks=0x80 option (see the README,
    # UNO Q section). Use 10 fps, not 5: the cameras send each frame in a
    # burst, and the reservation for 5 fps is too small for it, so frames
    # arrive mostly empty (green with only the top line). 10 fps reserves
    # twice as much; "fps" below still sends only 5 per camera.
    "capture_fourcc": "YUYV",
    "capture_size": [1280, 720],
    "capture_fps": 10,
    "output_size": [320, 240],    # sent over Bluetooth
    "jpeg_quality": 50,
    "fps": 5,                     # per camera, sent over Bluetooth

    # Average the Nano's stereo microphones into one channel before sending:
    # halves the audio's share of the Bluetooth link (62.5 -> 31 KB/s).
    "audio_mono": True,

    # Bluetooth RFCOMM server. The receiver connects to this channel.
    "rfcomm_channel": 1,
}

_override = os.environ.get("GLADIOLUS_CONFIG")
if _override:
    with open(_override) as f:
        CONFIG.update(json.load(f))
