# Gladiolus

Cat-ear headset: each ear has a camera and a microphone, and there is one IMU.

```
Nano ESP32 ───USB serial──┐
 (BNO085 + 2x ICS-43434)  │
                          ├─► Arduino UNO Q (Linux, Python) ──Bluetooth RFCOMM──► receiver PC
2x OV2735 USB cameras ────┘
```

| Folder | Runs on | What it does |
|---|---|---|
| `nano/gladiolus_nano/` | Nano ESP32 | Reads pose (BNO085, full UART/SHTP) and stereo audio (I2S), sends framed packets over USB |
| `unoq/` | UNO Q (App Lab app) | Reads the Nano and both cameras, levels and JPEG-encodes frames, streams everything over Bluetooth |
| `receiver/` | Other computer | Connects over Bluetooth, records `cam*/`, `pose.csv`, `audio.wav` |

The ear motors are not handled yet. The cameras are assumed to face forward with a fixed roll tilt, which is corrected in software.

## 1. Nano ESP32

* Board package: **Arduino ESP32 Boards**, board **Arduino Nano ESP32** (Espressif's `esp32` 3.x package also works). Library: **Adafruit BNO08x** (only for `IMU_MODE_SHTP`); install its dependencies when asked.
* **BNO085 over UART:** wire BNO SDA (its TX) → Nano D0 (RX) and BNO SCL (its RX) → Nano D1 (TX). `IMU_MODE` at the top of the sketch must match the sensor's mode pins. The sensor reads them only at power-up, so power-cycle it after changing them.
  * `IMU_MODE_RVC` (default): P0 = HIGH, P1 = LOW. 115200 baud, 100 Hz, yaw/pitch/roll and acceleration. Simple and robust. The quaternion is computed from the angles; gyro and accuracy are sent as NaN.
  * `IMU_MODE_SHTP`: P0 = LOW, P1 = HIGH. Full protocol at 3 Mbaud through the **Adafruit BNO08x** library. Adds the sensor's own quaternion, calibrated gyro and a heading-accuracy estimate, at up to 400 Hz (`POSE_INTERVAL_US`). Keep the wires short. Not yet confirmed on this hardware: the breakout's SDA/SCL level shifters and 10 kΩ pull-ups may be too slow for 3 Mbaud. `USE_MAGNETOMETER 0` uses the Game Rotation Vector (yaw relative to start-up); 1 gives an absolute compass heading, which nearby magnets and motors can disturb.
  * Both modes send the same POSE packet, so nothing else changes.
* **Microphones:** BCLK → D8, DOUT → D6, LRCL → D4. Tie the left mic's SEL to GND and the right mic's SEL to 3V3. The sketch sets these as raw GPIO numbers (17, 9, 7), because the ESP-IDF I2S driver does not use Arduino pin numbers.
* Audio leaves the Nano as 16-bit stereo at 16 kHz: the I2S samples at 32 kHz with 64 BCLK per frame, as the ICS-43434 datasheet asks, and the firmware decimates by 2.
* If left and right are swapped in `audio.wav`, set `SWAP_CHANNELS` to 1 in the sketch.
* ⚠️ **Right mic currently out of service:** `RIGHT_MIC_MODE` is `RIGHT_MIC_SILENCE`, so the right channel is sent as zeros. Use `RIGHT_MIC_COPY_L` to duplicate the left channel instead, and set it back to `RIGHT_MIC_REAL` once the mic is replaced.

## 2. UNO Q

The MCU is not used: everything runs in Python on the Linux side. `sketch/` is an empty placeholder, reserved for the ear servos later.

```bash
# on the UNO Q (SSH or the board's terminal)
cd unoq/python
pip install -r requirements.txt
ls -l /dev/v4l/by-path/        # put the two camera paths in config.py (by-id can't tell the cameras apart)
python3 main.py                # or launch the app from Arduino App Lab
```

* **`config.py`:** camera devices, per-camera `roll_deg` tilt correction, resolution, fps and JPEG quality. You can also override any setting with a JSON file: `GLADIOLUS_CONFIG=my.json`.
* **Bandwidth:** Bluetooth Classic gives roughly 150–250 KB/s in practice. Audio uses about 64 KB/s and pose about 8 KB/s. The defaults (two cameras at 320×240, 5 fps, quality 70) fit in what remains. Pose and audio are always sent first. If the link falls behind, only the newest frame per camera is kept, so video drops frames instead of building up latency.
* **Bluetooth pairing (one time):** run `bluetoothctl`, then `power on`, `discoverable on`, `pairable on`. Pair from the receiver PC. Run `bluetoothctl show` to get the UNO Q's MAC address.
* **Two cameras on one USB hub (one-time setup):** a UVC camera reserves USB bandwidth when it starts streaming. In MJPG these cameras reserve nearly the whole hub, so the second one is refused. The config therefore captures YUYV 1280×720 at 10 fps (5 fps is then sent per camera), and the `uvcvideo` driver needs the `quirks=0x80` option (FIX_BANDWIDTH) so that it reserves only what each stream needs. Don't lower `capture_fps` to 5: the cameras send each frame in a burst, the smaller 5 fps reservation can't hold it, and frames arrive mostly empty (green, with only the top line of pixels):
  ```bash
  echo 'options uvcvideo quirks=0x80' | sudo tee /etc/modprobe.d/uvcvideo.conf
  sudo reboot                    # or, with no camera in use: sudo rmmod uvcvideo && sudo modprobe uvcvideo
  cat /sys/module/uvcvideo/parameters/quirks   # should print 128
  ```
* **App Lab:** If the app cannot reach `/dev/video*`, `/dev/ttyACM*` or Bluetooth from inside App Lab, run `main.py` directly on the board instead.

## 3. Receiver

All receiver tools are in `firmware/receiver/`. Set them up once with uv, from the repo root:

```bash
uv venv
uv pip install -r firmware/receiver/requirements.txt
```

This works on Linux and Windows using Python's built-in Bluetooth sockets; macOS is not supported.

### Live view (web page)

```bash
uv run firmware/receiver/live.py AA:BB:CC:DD:EE:FF                     # live from the UNO Q
uv run firmware/receiver/live.py AA:BB:CC:DD:EE:FF --record recordings # live, and record too
uv run firmware/receiver/live.py --replay recordings/<dir> --loop      # replay a recording
```

Then open http://localhost:8080. The page shows:

* **Both camera streams.** The SLAM camera has its features drawn on top: green dots are tracked map points, yellow dots are unmatched features.
* **Live audio.** Playback is off until you press Play (browsers require a click). Audio is only sent to the page while it plays.
* **The headset pose from the IMU,** as a 3D model. **Zero** shows the orientation relative to the moment you pressed it.
* **The SLAM map:** coloured map points, the camera trajectory, keyframes, the current camera, and a constant-velocity forecast of the next second. Drag to orbit, shift-drag or right-drag to pan, scroll to zoom, double-click to reset the view.

Options:

* `--slam-cam 1` runs SLAM on the right camera instead.
* `--no-slam` turns SLAM off.
* `--calib calib.json` uses a camera calibration (see below).
* `--hfov 75` sets the field-of-view guess used when there is no calibration.
* `--port` changes the web port.

### Recording only

```bash
uv run firmware/receiver/receiver.py AA:BB:CC:DD:EE:FF --out recordings --show
```

Each connection is saved to `recordings/<timestamp>/`. If audio packets are dropped, the receiver fills the gaps with silence so the audio stays aligned. To feed data into the downstream stack, iterate `Receiver(sock).messages()`.

### SLAM

`slam.py` is a monocular keyframe SLAM:

* ORB features
* two-view initialisation
* PnP tracking against the whole map
* triangulation between keyframes
* local bundle adjustment

It runs on one camera at 5 fps, at about 50–100 ms per frame.

* **The IMU is optional.** After enough head turns, SLAM estimates the rotation between the IMU and the camera on its own; the page shows "IMU calibrated". From then on the IMU predicts rotation between frames, keeps tracking through fast turns, constrains rotation in bundle adjustment, and makes the map's "up" real up.
* **Limits:**
  * Monocular SLAM has no absolute scale: map units are arbitrary, and scale drifts.
  * There is no loop closure.
  * The map starts only after some sideways head movement; pure turning doesn't start it.
  * On the synthetic test the drift is roughly 5–8% of the distance travelled.
  * If tracking is lost for more than 5 s, the map is reset.
* **Offline run with a report:** `uv run firmware/receiver/slam.py recordings/<dir> [--calib calib.json] [--no-imu]`.
* **Synthetic test data:** `uv run firmware/receiver/synth.py recordings/synth` renders a textured room seen from a walking head. It writes ground truth, so `slam.py` also prints the trajectory error.

### Camera calibration (recommended for SLAM)

Without a calibration, SLAM guesses the lens from `--hfov` and the capture size. To calibrate instead:

1. Print a checkerboard and measure one square.
2. Record while moving the board in front of the camera: near and far, in every part of the image, tilted.
3. Run:

```bash
uv run firmware/receiver/calibrate.py recordings/<dir> --cam 0 --board 9x6 --square 0.025
```

This writes `calib.json`. Pass it to the live view with `--calib calib.json`. Calibrate again if you change `output_size` on the UNO Q.

## Wire protocols

Both links are defined in `unoq/python/protocol.py`, which the receiver imports.

* **Nano → UNO Q:** `A5 5A | type u8 | len u16 | payload | crc16-CCITT`.
  * POSE (0x01) payload: `t_us, yaw, pitch, roll [deg], ax, ay, az [m/s²], qw, qx, qy, qz, gx, gy, gz [rad/s], accuracy [rad]`.
  * AUDIO (0x02) payload: `t_us, frame_idx, rate, channels, int16 PCM`.
* **UNO Q → receiver:** `"GL" | ver=2 | type | seq u32 | t_host f64 | len u32 | payload | crc32`.
  * Message types: HELLO (JSON config), POSE and AUDIO (Nano payloads passed through unchanged), IMAGE (`cam u8, w u16, h u16, JPEG`).
  * `t_host` is the UNO Q's clock. `t_us` is the Nano's `micros()`.
