# Gladiolus

Cat-ear headset: each ear has a camera and a microphone, and there is one IMU.

```
Nano 33 BLE ──USB serial──┐
 (BNO085 + 2x ICS-43434)  │
                          ├─► Arduino UNO Q (Linux, Python) ──Bluetooth RFCOMM──► receiver PC
2x OV2735 USB cameras ────┘
```

| Folder | Runs on | What it does |
|---|---|---|
| `nano/gladiolus_nano/` | Nano 33 BLE | Reads pose (BNO085, UART-RVC) and stereo audio (I2S), sends framed packets over USB |
| `unoq/` | UNO Q (App Lab app) | Reads the Nano and both cameras, levels and JPEG-encodes frames, streams everything over Bluetooth |
| `receiver/` | Other computer | Connects over Bluetooth, records `cam*/`, `pose.csv`, `audio.wav` |

The ear motors are not handled yet. The cameras are assumed to face forward with a fixed roll tilt, which is corrected in software.

## 1. Nano 33 BLE

* Board package: **Arduino Mbed OS Nano Boards**. No extra libraries.
* **BNO085 in UART-RVC mode:** PS0 = HIGH, PS1 = LOW. The sensor's SDA pin is its RVC TX line, so wire it to the Nano's RX (D0). RVC runs at 115200 baud and outputs yaw, pitch, roll and acceleration at 100 Hz. The full SHTP-UART mode needs 3 Mbaud, which the nRF52840 cannot do.
* **Microphones:** BCLK → D8, DOUT → D6, LRCL → D4. Tie the left mic's SEL to GND and the right mic's SEL to 3V3.
* Audio leaves the Nano as 16-bit stereo at about 15.9 kHz: the I2S samples at 31.7 kHz and the firmware decimates by 2.
* ⚠️ **Mic clocking:** The ICS-43434 datasheet asks for 64 BCLK cycles per frame. The nRF52840's I2S master can only produce 48. `MIC_CLOCK_MODE` in the sketch selects how to handle this:
  * `MIC_CLOCK_I2S_MASTER` (default) uses 48 clocks. Many setups work this way, but it is out of spec.
  * `MIC_CLOCK_PWM_SLAVE` (experimental) has PWM0 generate a correct 64-clock frame on the same pins while the I2S peripheral runs as a slave.

  If the audio is silent or noisy, try the other mode.

## 2. UNO Q

The MCU is not used: everything runs in Python on the Linux side. `sketch/` is an empty placeholder, reserved for the ear servos later.

```bash
# on the UNO Q (SSH or the board's terminal)
cd unoq/python
pip install -r requirements.txt
ls -l /dev/v4l/by-id/          # put the two camera paths in config.py
python3 main.py                # or launch the app from Arduino App Lab
```

* **`config.py`:** camera devices, per-camera `roll_deg` tilt correction, resolution, fps and JPEG quality. You can also override any setting with a JSON file: `GLADIOLUS_CONFIG=my.json`.
* **Bandwidth:** Bluetooth Classic gives roughly 150–250 KB/s in practice. Audio uses about 64 KB/s and pose about 3 KB/s. The defaults (two cameras at 320×240, 5 fps, quality 70) fit in what remains. Pose and audio are always sent first. If the link falls behind, only the newest frame per camera is kept, so video drops frames instead of building up latency.
* **Bluetooth pairing (one time):** run `bluetoothctl`, then `power on`, `discoverable on`, `pairable on`. Pair from the receiver PC. Run `bluetoothctl show` to get the UNO Q's MAC address.
* **App Lab:** If the app cannot reach `/dev/video*`, `/dev/ttyACM*` or Bluetooth from inside App Lab, run `main.py` directly on the board instead.

## 3. Receiver

```bash
pip install opencv-python numpy        # only needed for --show
python receiver/receiver.py AA:BB:CC:DD:EE:FF --out recordings --show
```

This works on Linux and Windows using Python's built-in Bluetooth sockets; macOS is not supported. Each connection is saved to `recordings/<timestamp>/`. If audio packets are dropped, the receiver fills the gaps with silence so the audio stays aligned. To feed data into the downstream stack, iterate `Receiver(sock).messages()`.

## Wire protocols

Both links are defined in `unoq/python/protocol.py`, which the receiver imports.

* **Nano → UNO Q:** `A5 5A | type u8 | len u16 | payload | crc16-CCITT`.
  * POSE (0x01) payload: `t_us, yaw, pitch, roll [deg], ax, ay, az [m/s²]`.
  * AUDIO (0x02) payload: `t_us, frame_idx, rate, channels, int16 PCM`.
* **UNO Q → receiver:** `"GL" | ver | type | seq u32 | t_host f64 | len u32 | payload | crc32`.
  * Message types: HELLO (JSON config), POSE and AUDIO (Nano payloads passed through unchanged), IMAGE (`cam u8, w u16, h u16, JPEG`).
  * `t_host` is the UNO Q's clock. `t_us` is the Nano's `micros()`.
