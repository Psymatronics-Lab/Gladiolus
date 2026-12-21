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
| `firmware/nano/gladiolus_nano/` | Nano ESP32 | Reads pose (BNO085, full UART/SHTP) and stereo audio (I2S), sends framed packets over USB |
| `firmware/unoq/` | UNO Q (App Lab app) | Reads the Nano and both cameras, levels and JPEG-encodes frames, streams everything over Bluetooth |
| `firmware/receiver/` | Other computer | Connects over Bluetooth, records `cam*/`, `pose.csv`, `audio.wav`; the live viewer |
| `software/slam/` | Other computer (NVIDIA GPU) | VGGT-SLAM mapping, its installer, camera calibration, synthetic test data |
| `software/conversion/` | Other computer | Turns recordings into usable media: louder audio, MP4 video |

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

* **`config.py`:** camera devices, per-camera `roll_deg` tilt correction, resolution, fps, JPEG quality and `audio_mono`. You can also override any setting with a JSON file: `GLADIOLUS_CONFIG=my.json`.
* **Bandwidth:** the link has carried about 120 KB/s in practice, and it also manages only about 70 writes a second, however small each one is. The defaults need about 90 KB/s:
  * audio averaged to mono on the UNO Q (`audio_mono`), about 31 KB/s instead of 62.5;
  * pose at 100 Hz, about 8 KB/s;
  * two cameras at 320×240, 5 fps, quality 50, about 50 KB/s.
* **How the UNO Q sends:**
  * Pose and audio go first.
  * Messages waiting together go out in one write of up to 16 KB, so the 100 pose messages a second don't use up the write limit.
  * Pose or audio that has waited more than 0.3 s is dropped, not sent late. A queue of old data would otherwise hold back every image.
  * Only the newest frame per camera is kept, so when the link falls behind, video drops frames instead of building up latency.
* **Status line:** every 10 s the UNO Q logs the rate of each input, then what actually went out:
  ```
  pose=100.1/s audio=62.5/s cam0=5.0/s cam1=5.0/s | receiver=connected sent=88.0KB/s in 30.0 writes/s backlog=0 dropped/s: images=0.0 audio=0.0 pose=0.0
  ```
  How to read it:
  * **Healthy:** `sent` around 90 KB/s, `backlog` near 0, drops near 0.
  * **Link too slow:** `sent` far below that, with drops.
  * **Camera problem:** `cam0`/`cam1` below `fps`. Bluetooth isn't the cause.
* **Turn off Bluetooth audio (one-time setup, before pairing).** By default the board advertises speaker, headset and media-control profiles. Windows then installs the board as headphones and a hands-free headset, and those connect again on every reconnect. Their traffic, especially a hands-free voice link, can starve the data link: it carries data for a second or two, then stalls. The app doesn't use any of these profiles. Turn them off in two places:
  ```bash
  # 1. bluetoothd: no A2DP, AVRCP or SIM Access. Check the bluetoothd path with: systemctl cat bluetooth | grep ExecStart
  sudo mkdir -p /etc/systemd/system/bluetooth.service.d
  sudo tee /etc/systemd/system/bluetooth.service.d/no-audio.conf <<'EOF'
  [Service]
  ExecStart=
  ExecStart=/usr/libexec/bluetooth/bluetoothd --noplugin=a2dp,avrcp,sap
  EOF
  sudo systemctl daemon-reload && sudo systemctl restart bluetooth

  # 2. WirePlumber 0.5 (as the arduino user, no sudo): no Hands-Free/Headset profiles
  mkdir -p ~/.config/wireplumber/wireplumber.conf.d
  cat > ~/.config/wireplumber/wireplumber.conf.d/80-no-bluetooth.conf <<'EOF'
  wireplumber.profiles = {
    main = {
      monitor.bluez = disabled
      monitor.bluez-midi = disabled
    }
  }
  EOF
  systemctl --user restart wireplumber

  bluetoothctl show | grep UUID   # no Audio Sink/Source, Handsfree, Headset, A/V Remote Control or SIM Access
  ```
  Restart `main.py` afterwards, because restarting Bluetooth closes its channel. If the board was already paired, remove it on the PC and pair again: Windows only reads the list of services when pairing. Unticking the services in Windows doesn't last, because they come back whenever Windows pairs with the board again.
* **Bluetooth pairing (one time):** run `bluetoothctl`, then `power on`, `discoverable on`, `pairable on`. Pair from the receiver PC. Run `bluetoothctl show` to get the UNO Q's MAC address.
* **Two cameras on one USB hub (one-time setup):** a UVC camera reserves USB bandwidth when it starts streaming. In MJPG these cameras reserve nearly the whole hub, so the second one is refused. The config therefore captures YUYV 1280×720 at 10 fps (5 fps is then sent per camera), and the `uvcvideo` driver needs the `quirks=0x80` option (FIX_BANDWIDTH) so that it reserves only what each stream needs. Don't lower `capture_fps` to 5: the cameras send each frame in a burst, the smaller 5 fps reservation can't hold it, and frames arrive mostly empty (green, with only the top line of pixels):
  ```bash
  echo 'options uvcvideo quirks=0x80' | sudo tee /etc/modprobe.d/uvcvideo.conf
  sudo reboot                    # or, with no camera in use: sudo rmmod uvcvideo && sudo modprobe uvcvideo
  cat /sys/module/uvcvideo/parameters/quirks   # should print 128
  ```
* **App Lab:** If the app cannot reach `/dev/video*`, `/dev/ttyACM*` or Bluetooth from inside App Lab, run `main.py` directly on the board instead.

## 3. Receiver

The receiver and viewer are in `firmware/receiver/`. SLAM and the conversion tools are PC software, in `software/`. Set them up once with uv, from the repo root:

```bash
uv venv --python-preference only-system --python 3.12
uv pip install -r firmware/receiver/requirements.txt -r software/requirements.txt
```

This works on Linux and Windows using Python's built-in Bluetooth sockets; macOS is not supported.

SLAM additionally needs an NVIDIA GPU (Ampere or newer recommended, about 6 GB of free memory) and VGGT-SLAM, installed once with:

```bash
software/slam/setup_vggt_slam.sh
```

The script creates `.venv` from the system Python 3.12 if it doesn't exist yet, clones VGGT-SLAM 2.0, its VGGT fork and SALAD into `third_party/` at pinned commits, and installs them with CUDA PyTorch 2.3.1. It skips VGGT-SLAM's optional open-set object detection (SAM 3, Perception Encoder). Model weights (about 5 GB) download into `~/.cache/torch/hub` on the first run. For GPUs that CUDA 12.1 doesn't support, such as the RTX 50 series, pick a newer PyTorch: `TORCH_PKGS="torch==2.7.1 torchvision==0.22.1" TORCH_INDEX=https://download.pytorch.org/whl/cu128 software/slam/setup_vggt_slam.sh`. Without the GPU stack, everything except SLAM still works: run the viewer without `--slam`.

### Pairing with the UNO Q (Linux, one time)

The viewer opens a plain RFCOMM socket to channel 1, so the PC only needs to be paired with the UNO Q and trust it. Don't "connect" it in the system's Bluetooth settings: that would start audio profiles instead of the data link.

1. **On the UNO Q** (over SSH), start `main.py` and make the board pairable. Keep this `bluetoothctl` open until pairing is done, because it answers the pairing request:
   ```
   bluetoothctl
   [bluetooth]# remove 50:EE:32:85:60:0D      # this PC's old pairing, if any (run `bluetoothctl show` on the PC for its address)
   [bluetooth]# agent NoInputNoOutput
   [bluetooth]# default-agent
   [bluetooth]# power on
   [bluetooth]# pairable on
   [bluetooth]# discoverable on
   ```
2. **On this PC:**
   ```
   bluetoothctl
   [bluetooth]# remove 14:B5:CD:EA:D6:2D      # an old pairing, if any ("not available" is fine)
   [bluetooth]# agent on
   [bluetooth]# default-agent
   [bluetooth]# scan on                       # wait until the UNO Q's address appears
   [bluetooth]# scan off
   [bluetooth]# pair 14:B5:CD:EA:D6:2D        # answer "yes" if asked to confirm a passkey, on either side
   [bluetooth]# trust 14:B5:CD:EA:D6:2D
   [bluetooth]# info 14:B5:CD:EA:D6:2D        # Paired: yes, Trusted: yes; no Audio Sink, Handsfree or Headset UUIDs
   [bluetooth]# quit
   ```
3. **On the UNO Q:** `discoverable off`, then `quit`.
4. **Test:** `uv run firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D`. The bottom bar should say `link: connected` within a few seconds, and the UNO Q's status line `receiver=connected`.

If `pair` fails with `AuthenticationFailed`, one side still holds an old key: run `remove` on both sides and pair again. If `info` lists audio UUIDs, the board's Bluetooth audio is still on: turn it off (see UNO Q above), then `remove` and pair again, because the list of services is read only when pairing. `Connection refused` from the viewer means `main.py` isn't running on the UNO Q, or Bluetooth was restarted after it started (restart `main.py`).

### Viewer

One native window with both cameras, live audio, the IMU and, with `--slam`, the VGGT-SLAM map. No browser.

```bash
uv run firmware/receiver/viewer.py AA:BB:CC:DD:EE:FF                      # live from the UNO Q
uv run firmware/receiver/viewer.py AA:BB:CC:DD:EE:FF --slam               # ... with SLAM on the GPU
uv run firmware/receiver/viewer.py AA:BB:CC:DD:EE:FF --record recordings  # ... and record too
uv run firmware/receiver/viewer.py --replay recordings/<dir> --loop        # replay a recording (add --slam for the map)
```

* **Keys:** M mute, + / - volume, S snapshot (both cameras and the whole window, as PNGs), Q or Esc quit.
* **Under each camera:** frames per second received against the rate the UNO Q sends (green when they match), the frame count, and how often the gap between frames was more than twice the expected one.
* **Bottom bar:** link state and throughput, left/right audio levels, the audio buffer and any audio lost on the way, and the IMU's yaw, pitch and roll.
* **With `--slam`:** the cameras stack on the left and the map fills a panel on the right:
  * coloured map points (a sample of the dense map), the keyframe trajectory, the latest keyframe's camera, and a constant-velocity forecast of the next second;
  * VGGT-SLAM's state, keyframes waiting for the next submap, submaps and loop closures, GPU time per submap and the IMU calibration;
  * the SLAM camera shows the corners used to pick keyframes;
  * drag to orbit, right-drag or shift-drag to pan, wheel to zoom; T top view, F follow the camera, H colour by height, V reset the view, X reset the map.
  * SLAM runs in its own thread: video and audio keep going while the GPU works. The models load on the first frame (the window shows the progress), and the first run downloads about 5 GB.
* **SLAM options:** `--slam-cam 1` uses the right camera, `--gpu 1` the second GPU, `--submap-size 8` the keyframes per submap (smaller updates the map more often, larger gives VGGT more context), `--calib calib.json` a camera calibration.
* **Finding dropped frames:** if the viewer shows fewer frames than the UNO Q's `fps`, they were lost before reaching this PC. Read the UNO Q's status line (see UNO Q above):
  * `dropped/s: images` above 0 with low `sent`: Bluetooth is falling behind. Check that the board's Bluetooth audio is off, then lower `fps`, `output_size` or `jpeg_quality` in `config.py`.
  * `cam0`/`cam1` below `fps`: the cameras are delivering fewer frames.
* **Stalls:** once connected, the viewer keeps the link open through a stall instead of reconnecting; the camera labels show "no frame for … s" meanwhile. If the data link connects but then stalls every time, the board's Bluetooth audio profiles are probably still on (see UNO Q above).
* `--scale 3` makes the window bigger; `--no-audio` turns playback off.

### Recording only

```bash
uv run firmware/receiver/receiver.py AA:BB:CC:DD:EE:FF --out recordings --show
```

Each connection is saved to `recordings/<timestamp>/`. If audio packets are dropped, the receiver fills the gaps with silence so the audio stays aligned. To feed data into the downstream stack, iterate `Receiver(sock).messages()`.

`audio.wav` is very quiet, around −55 to −75 dBFS, because the Nano applies no gain. That's audible on headphones but not on laptop speakers. To make a louder copy, run `uv run software/conversion/enhance_audio.py recordings/<dir>`. It cuts the rumble below 80 Hz, boosts the loudest peak to −1 dBFS and writes `audio_enhanced.wav` next to the original. Use `--gain-db 30` for a fixed boost instead, and `--highpass 0` to keep the low frequencies.

To turn a recording into a video, run `uv run software/conversion/make_video.py recordings/<dir>`. It writes `video.mp4` into the recording folder, with both cameras side by side and the audio added:
* **Audio:** uses `audio_enhanced.wav` if it exists, otherwise `audio.wav`. Run `enhance_audio.py` first for audible sound.
* **Timing:** frames are placed by the time the UNO Q stamped on them, so a dropped frame shows as the previous one held, and the video stays in step with the audio.
* **Options:** `--cam 0` for one camera, `--fps`, `--scale`, `--no-audio`.

ffmpeg comes with the `imageio-ffmpeg` package, so nothing else needs installing.

### SLAM

`slam.py` runs [VGGT-SLAM 2.0](https://github.com/MIT-SPARK/VGGT-SLAM) (MIT SPARK, RSS 2026) on an NVIDIA GPU, on one camera:

* **Keyframes:** optical flow on the CPU makes a frame a keyframe once the view has moved about 8% of the image width.
* **Submaps:** every 8 new keyframes, plus one shared with the previous submap, go through the VGGT transformer in one batch. It predicts the cameras and a dense depth map for each keyframe, in about 0.6–1.3 s on an RTX A4500.
* **Pose graph:** submaps are joined in an SL(4) pose graph (GTSAM). SALAD image retrieval detects revisited places and closes loops, which corrects the whole trajectory.
* **The IMU is optional** and only sets "up": after enough head turns, the rotation between the IMU and the camera is estimated from the keyframes, the viewer shows "IMU up: calibrated", and the map is shown gravity-aligned.
* **Square pixels:** the UNO Q squeezes the 16:9 capture into 320×240. SLAM stretches each frame back to 16:9 before VGGT, using `capture_size` from the UNO Q's hello message (or the calibration). VGGT estimates the focal length itself, so no calibration is needed. A calibration still helps by undistorting the image.
* **Limits:**
  * The pose updates in steps, once per submap (every few seconds while walking), not every frame.
  * Monocular SLAM has no absolute scale: map units are arbitrary.
  * The map grows only while the head moves; standing still adds no keyframes.
  * If the GPU falls behind, the oldest waiting keyframes are skipped.
  * If a submap fails (for example, the GPU runs out of memory), the map is reset.
* **Synthetic test** (60 s figure-eight walk, `synth.py`): one continuous map of 126 keyframes over the whole 17.5 m path, 8 loop closures, 0.56 m RMS error after scale alignment, no resets. The previous ORB SLAM tracked 162 of the 300 frames on the same data, with 4 resets, and its longest map covered 5.3 m.
* **Offline run with a report:** `uv run software/slam/slam.py recordings/<dir> [--calib calib.json] [--no-imu] [--gpu 0]`. To watch the map being built instead, replay the recording in the viewer with `--slam`.
* **Synthetic test data:** `uv run software/slam/synth.py recordings/synth` renders a textured room seen from a walking head. It writes ground truth, so `slam.py` also prints the trajectory error.

### Camera calibration (optional)

SLAM doesn't need a calibration, but with one it undistorts the images before VGGT. To calibrate:

1. Print a checkerboard and measure one square.
2. Record while moving the board in front of the camera: near and far, in every part of the image, tilted.
3. Run:

```bash
uv run software/slam/calibrate.py recordings/<dir> --cam 0 --board 9x6 --square 0.025
```

This writes `calib.json`. Pass it to the viewer with `--slam --calib calib.json`. Calibrate again if you change `output_size` on the UNO Q.

## Wire protocols

Both links are defined in `unoq/python/protocol.py`, which the receiver imports.

* **Nano → UNO Q:** `A5 5A | type u8 | len u16 | payload | crc16-CCITT`.
  * POSE (0x01) payload: `t_us, yaw, pitch, roll [deg], ax, ay, az [m/s²], qw, qx, qy, qz, gx, gy, gz [rad/s], accuracy [rad]`.
  * AUDIO (0x02) payload: `t_us, frame_idx, rate, channels, int16 PCM`.
* **UNO Q → receiver:** `"GL" | ver=2 | type | seq u32 | t_host f64 | len u32 | payload | crc32`.
  * Message types: HELLO (JSON config), POSE and AUDIO (Nano payloads passed through unchanged, except that with `audio_mono` the audio is averaged to one channel and `channels` is 1), IMAGE (`cam u8, w u16, h u16, JPEG`).
  * Several messages can arrive in one write; read it as a byte stream, not message by message.
  * `t_host` is the UNO Q's clock. `t_us` is the Nano's `micros()`.
