# Gladiolus Firmware
The firmware runs on three devices: the Nano ESP32 reads the IMU and microphones, the UNO Q adds the cameras and streams everything over Bluetooth, and the receiver on a PC shows and records the stream.

```text
Nano ESP32 ───USB serial──┐
 (BNO085 + 2x ICS-43434)  │
                          ├──► Arduino UNO Q (Linux, Python) ──Bluetooth RFCOMM──► receiver PC
2x USB cameras ───────────┘
```

| **Folder**             | **Runs on**         | **What it does**                                                                      |
| ---------------------- | ------------------- | ------------------------------------------------------------------------------------- |
| `nano/gladiolus_nano/` | Nano ESP32          | Reads pose (BNO085) and stereo audio (I2S), sends framed packets over USB             |
| `unoq/`                | UNO Q (App Lab app) | Reads the Nano and both cameras, JPEG-encodes frames, streams everything over Bluetooth |
| `receiver/`            | PC                  | Connects over Bluetooth, shows the live stream, records `cam*/`, `pose.csv`, `audio.wav` |

## Nano ESP32
Install the **Arduino ESP32 Boards** package and select **Arduino Nano ESP32**. Then flash [`gladiolus_nano.ino`](nano/gladiolus_nano/gladiolus_nano.ino).

**Wiring:**
| **Part**          | **Connection**                                                                 |
| ----------------- | ------------------------------------------------------------------------------ |
| BNO085 (UART)     | BNO SDA (its TX) → D0 (RX), BNO SCL (its RX) → D1 (TX)                          |
| Both microphones  | BCLK → D8, DOUT → D6, LRCL → D4                                                 |
| Left microphone   | SEL → GND                                                                       |
| Right microphone  | SEL → 3V3                                                                       |

**IMU mode.** `IMU_MODE` at the top of the sketch must match the BNO085's mode pins. The sensor reads them only at power-up, so power-cycle it after changing them. Both modes send the same pose packet.
- `IMU_MODE_RVC` (default): P0 = HIGH, P1 = LOW. 100 Hz yaw, pitch, roll, and acceleration. Simple and robust.
- `IMU_MODE_SHTP`: P0 = LOW, P1 = HIGH. Needs the **Adafruit BNO08x** library. Adds the sensor's own quaternion, gyro, and heading accuracy at up to 400 Hz. It runs at 3 Mbaud, which is not yet confirmed to work through the breakout's level shifters.

**Audio** leaves the Nano as 16-bit stereo at 16 kHz, with no gain applied, so recordings are quiet (see [`enhance_audio.py`](../Software/README.md#conversion)). If left and right are swapped, set `SWAP_CHANNELS` to 1.

> [!WARNING]
> The right microphone is currently out of service. `RIGHT_MIC_MODE` is `RIGHT_MIC_SILENCE`, so the right channel is sent as zeros. Use `RIGHT_MIC_COPY_L` to duplicate the left channel instead, and set it back to `RIGHT_MIC_REAL` once the mic is replaced.

## UNO Q
Everything runs in Python on the UNO Q's Linux side. The MCU [`sketch/`](unoq/sketch/) is an empty placeholder, reserved for the ear servos.

```bash
# on the UNO Q (SSH or the board's terminal)
cd unoq/python
pip install -r requirements.txt
ls -l /dev/v4l/by-path/        # put the two camera paths in config.py
python3 main.py                # or launch the app from Arduino App Lab
```

Settings are in [`config.py`](unoq/python/config.py): camera devices, per-camera `roll_deg` tilt correction, resolution, frame rate, JPEG quality, and `audio_mono`. Any setting can also be overridden with a JSON file: `GLADIOLUS_CONFIG=my.json python3 main.py`.

> [!NOTE]
> Use the `/dev/v4l/by-path/` names for the cameras, and keep each camera in the same hub port. Both cameras report the same serial number, so `/dev/v4l/by-id/` cannot tell them apart. If the app cannot reach the cameras, the Nano, or Bluetooth from inside App Lab, run `main.py` directly on the board instead.

### Camera Setup (One Time)
Both cameras share one USB hub, and each reserves USB bandwidth when it starts streaming. In MJPG, one camera reserves nearly the whole hub. The config therefore captures YUYV 1280×720 at 10 fps, and the `uvcvideo` driver needs `quirks=0x80` so it reserves only what each stream needs:

```bash
echo 'options uvcvideo quirks=0x80' | sudo tee /etc/modprobe.d/uvcvideo.conf
sudo reboot
cat /sys/module/uvcvideo/parameters/quirks   # should print 128
```

Don't lower `capture_fps` to 5. The cameras send each frame in a burst that the smaller reservation can't hold, and frames arrive mostly green.

### Bluetooth Setup (One Time)
By default, the UNO Q advertises speaker, headset, and media-control profiles. Windows then installs the board as a headset, reconnects those profiles on every connection, and their traffic starves the data link: data flows for a second or two, then stalls. The app doesn't use them, so turn them off before pairing:

```bash
# 1. bluetoothd: no A2DP, AVRCP, or SIM Access (check the path with: systemctl cat bluetooth | grep ExecStart)
sudo mkdir -p /etc/systemd/system/bluetooth.service.d
sudo tee /etc/systemd/system/bluetooth.service.d/no-audio.conf <<'EOF'
[Service]
ExecStart=
ExecStart=/usr/libexec/bluetooth/bluetoothd --noplugin=a2dp,avrcp,sap
EOF
sudo systemctl daemon-reload && sudo systemctl restart bluetooth

# 2. WirePlumber 0.5 (as the arduino user, no sudo): no Hands-Free or Headset profiles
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

bluetoothctl show | grep UUID   # no Audio Sink/Source, Handsfree, Headset, A/V Remote Control, or SIM Access
```

Restart `main.py` afterwards. If the PC was already paired, remove the pairing and pair again (see [Pairing](#pairing-one-time)), because the PC reads the board's services only when pairing.

### Bandwidth
The Bluetooth link carries about 120 KB/s in practice, and only about 70 writes per second, however small each write is. The defaults need about 90 KB/s:

| **Stream**                                      | **Rate**     |
| ----------------------------------------------- | -----------: |
| Audio, averaged to mono on the UNO Q            | ~31 KB/s     |
| Pose at 100 Hz                                  | ~8 KB/s      |
| Two cameras at 320×240, 5 fps, JPEG quality 50  | ~50 KB/s     |

Pose and audio are sent first, and messages waiting together go out in a single write. Pose or audio older than 0.3 s is dropped rather than sent late, and only the newest frame per camera is kept, so when the link falls behind, video drops frames instead of building up latency.

Every 10 seconds, the UNO Q logs what came in and what went out:
```text
pose=100.1/s audio=62.5/s cam0=5.0/s cam1=5.0/s | receiver=connected sent=88.0KB/s in 30.0 writes/s backlog=0 dropped/s: images=0.0 audio=0.0 pose=0.0
```
- **Healthy:** `sent` is around 90 KB/s, and `backlog` and drops are near 0.
- **Link too slow:** `sent` is well below that, with drops. Check the Bluetooth setup and the distance to the PC, or lower `fps`, `output_size`, or `jpeg_quality`.
- **Camera problem:** `cam0` or `cam1` is below `fps`. Bluetooth isn't the cause.

## Receiver
The receiver runs on Linux or Windows, using Python's built-in Bluetooth sockets (macOS is not supported). Set it up once with [uv](https://docs.astral.sh/uv/), from the repository root:

```bash
uv venv --python-preference only-system --python 3.12
uv pip install -r Firmware/receiver/requirements.txt -r Software/requirements.txt
```

### Pairing (One Time)
The receiver opens a plain RFCOMM socket to channel 1, so the PC only needs to pair with the UNO Q and trust it. Don't "connect" the board in the system's Bluetooth settings.

1. **On the UNO Q**, start `main.py`, and keep this `bluetoothctl` open until pairing is done:
   ```text
   bluetoothctl
   [bluetooth]# agent NoInputNoOutput
   [bluetooth]# default-agent
   [bluetooth]# power on
   [bluetooth]# pairable on
   [bluetooth]# discoverable on
   ```
2. **On the PC**, pair with the UNO Q's address, which `bluetoothctl show` prints on the UNO Q. On Linux:
   ```text
   bluetoothctl
   [bluetooth]# scan on                       # wait until the UNO Q's address appears
   [bluetooth]# pair 14:B5:CD:EA:D6:2D
   [bluetooth]# trust 14:B5:CD:EA:D6:2D
   [bluetooth]# info 14:B5:CD:EA:D6:2D        # Paired: yes, Trusted: yes, and no audio UUIDs
   ```
   On Windows, pair the board from **Settings > Bluetooth & devices**.
3. **On the UNO Q**, run `discoverable off`, then `quit`.

If pairing fails with `AuthenticationFailed`, one side still holds an old key: `remove` the pairing on both sides and pair again. `Connection refused` from the receiver means `main.py` isn't running, or Bluetooth was restarted after it started.

### Viewer
One native window shows both cameras, live audio, and the IMU, and the [SLAM map](../Software/README.md#slam) with `--slam`.

```bash
uv run Firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D                      # live from the UNO Q
uv run Firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D --record recordings  # live, and record
uv run Firmware/receiver/viewer.py --replay recordings/<dir> --loop        # replay a recording
```

- **Keys:** M mute, + / - volume, S snapshot, Q or Esc quit.
- **Under each camera:** frames per second received against the rate the UNO Q sends (green when they match), and the number of long gaps between frames.
- **Bottom bar:** link state and throughput, audio levels and buffer, and the IMU's yaw, pitch, and roll.
- **Stalls:** the viewer keeps the link open through a stall, and the camera labels show "no frame for … s". If every connection stalls, the UNO Q's Bluetooth audio profiles are probably still on.
- **Options:** `--scale 3` for a bigger window, `--no-audio` to turn off playback.

### Recording Only
```bash
uv run Firmware/receiver/receiver.py 14:B5:CD:EA:D6:2D --out recordings
```

Each connection is saved to `recordings/<timestamp>/`. Dropped audio packets are filled with silence, so the audio stays aligned with the frames.

## Wire Protocols
Both links are defined in [`protocol.py`](unoq/python/protocol.py), which the receiver imports.

- **Nano → UNO Q:** `A5 5A | type u8 | len u16 | payload | crc16-CCITT`
  - `POSE` (0x01): `t_us, yaw, pitch, roll [deg], ax, ay, az [m/s²], qw, qx, qy, qz, gx, gy, gz [rad/s], accuracy [rad]`
  - `AUDIO` (0x02): `t_us, frame_idx, rate, channels, int16 PCM`
- **UNO Q → receiver:** `"GL" | ver=2 | type | seq u32 | t_host f64 | len u32 | payload | crc32`
  - `HELLO` (JSON settings), `POSE` and `AUDIO` (Nano payloads, with audio averaged to one channel when `audio_mono` is on), and `IMAGE` (`cam u8, w u16, h u16, JPEG`).
  - Several messages can arrive in one write, so read the link as a byte stream.
  - `t_host` is the UNO Q's clock, and `t_us` is the Nano's `micros()`.
