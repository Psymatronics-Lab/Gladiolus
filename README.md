<p align="center">
  <img src="Extras/gladiolus_logo.png" alt="Gladiolus Logo" width="70">
</p>

# Gladiolus
**Gladiolus** is an open-source, wearable sensing platform that adds two cat-ear inspired sensory units to an existing headset, extending the wearer's vision and hearing beyond where they are looking.
<p align="center">
  <img src="Extras/gladiolus_wireframe.png" alt="Gladiolus Wireframe" width="500">
</p>

Each ear carries a camera and a microphone. A head-mounted IMU tracks head pose, and a computing unit streams everything wirelessly to a PC for live viewing, recording, and mapping. The goal of the project is to enhance human perception, assist with multitasking, and enable real-time tracking of the environment: observing directions the wearer is not focused on, building maps of the surroundings, and eventually responding to the wearer's commands.

This repository contains the hardware, firmware, and software for Gladiolus, organized as follows:
```text
Gladiolus/
├── Hardware/                     # Printed parts for the sensory units, stands, and Nano box
├── Firmware/
│   ├── nano/gladiolus_nano/      # Nano ESP32 sketch: IMU pose and I2S microphones
│   ├── unoq/                     # Arduino App Lab app for the UNO Q
│   │   ├── python/               # Camera capture, Nano link, and Bluetooth streaming
│   │   └── sketch/               # MCU placeholder, reserved for the ear servos
│   └── receiver/                 # PC-side Bluetooth receiver, recorder, and live viewer
├── Software/
│   ├── slam/                     # VGGT-SLAM mapping, installer, calibration, and synthetic test data
│   └── conversion/               # Audio enhancement and recording-to-video tools
└── Extras/                       # Logo and other media
```

## Design, Stack, and BOM
The full CAD design for Gladiolus was created in OnShape. All editable CAD files are available on the [OnShape Document](https://cad.onshape.com/documents/5bbc5bebcc765ec55b0f4b9a/w/3cddc9dce94aa054201d9826/e/87513f10a3e48ac0fcc293db), and printable `.step` files are in [`Hardware/`](Hardware/README.md).

Gladiolus mounts flexibly but securely on a headband or headset. A central computing unit connects to two rotating sensory units, one on each side. When combined, the two sensory units allow for multi-directional perception, as well as stereo vision and directional audio when synchronized. A separate, waist-mounted battery pack powers the system. The full design rationale, risks, and mitigations are described in the [project specification](docs/PROJECT_SPEC.md).

The electronics are split across three devices:
- **Arduino Nano ESP32** reads the BNO085 IMU (head pose at 100 Hz) and both I2S MEMS microphones (16 kHz), and sends them as framed packets over USB serial.
- **Arduino UNO Q** runs the main app on its Linux side. It reads the Nano and both USB cameras through a USB-C hub, levels and JPEG-encodes the frames, and streams everything over Bluetooth Classic (RFCOMM).
- **A PC** (Linux or Windows) receives the stream, shows it live, records it, and runs SLAM on an NVIDIA GPU.

USB-C cameras were chosen over MIPI CSI ribbon cables because USB-C cables are flexible and wear-resistant enough to route through the rotating ear housings, and the cameras handle most image processing on-board.

A full bill of materials for the platform is listed below. *Note that common hardware (wires, M2 screws, USB-C cables) are not included.*

>[!IMPORTANT]
> We strongly encourage using [this USB-C cable](https://www.amazon.com/dp/B0DQS6FTX3?ref=ppx_yo2ov_dt_b_fed_asin_title&th=1) or a similar low-profile cable for the two camera wires (the Arduino Nano cable can be arbitrary). This allows for smooth assembly.

| **Component**                     | **Link**                                                                                                   | **Units** | **Price (at time)** | **Total Price** |
| --------------------------------- | ---------------------------------------------------------------------------------------------------------- | --------: | ------------------: | --------------: |
| Arduino UNO Q                     | [Arduino](https://www.arduino.cc/product-uno-q/)                                                           |         1 |              $79.00 |          $79.00 |
| Arduino Nano ESP32                | [Arduino](https://store-usa.arduino.cc/products/nano-esp32)                                                |         1 |              $18.30 |          $18.30 |
| USB-C Hub                         | [Amazon](https://www.amazon.com/dp/B0DKT8BB4M)                                                             |         1 |              $19.99 |          $19.99 |
| TK-S037 3g 360° Servo             | [AliExpress](https://www.aliexpress.us/item/3256807606318944.html)                                         |         2 |               $3.56 |           $7.12 |
| Adafruit I2S MEMS Microphone      | [Adafruit](https://www.adafruit.com/product/6049)                                                          |         2 |               $8.95 |          $17.90 |
| OV2735 2MP USB Camera             | [Waveshare](https://www.waveshare.com/ov2735-2mp-usb-camera-a.htm)                                         |         2 |              $14.99 |          $29.98 |
| BNO085 IMU                        | [Adafruit](https://www.adafruit.com/product/4754)                                                          |         1 |              $29.50 |          $29.50 |
| 20000 mAh Power Bank              | [Amazon](https://www.amazon.com/INIU-Portable-Upgraded-P512-20000mAh/dp/B0FX7T4H7D/)                       |         1 |              $32.99 |          $32.99 |
|                                   |                                                                                                            |           |     **Total Cost:** |     **$234.78** |
> [!IMPORTANT]
> We recommend purchasing 270° or 360°, **non-continuous rotation** servos, for decent FOV coverage while maintaining closed-loop servo positioning. The current continuous rotation design requires more manual resetting.

> [!NOTE]
> Buying wider FOV cameras is a good way to boost the overlap of the camera images at close range. Keep in mind the image size, however, to not overwhelm the bandwidth of the Arduino UNO Q.

## Assembly and Setup
Assembly and setup have four parts, each documented in detail in its folder:
1. **Print and assemble the hardware** from the `.step` files in [`Hardware/`](Hardware/README.md): two sensory units with their stands, and the Nano box.
2. **Flash the Nano ESP32** with the sketch in [`Firmware/nano/gladiolus_nano`](Firmware/README.md#nano-esp32), and wire the IMU and microphones to it.
3. **Install the UNO Q app** in [`Firmware/unoq`](Firmware/README.md#uno-q). Connect the Nano and both cameras to the UNO Q through the USB-C hub, set the camera paths in `config.py`, and complete the one-time Bluetooth and camera bandwidth setup.
4. **Set up the PC** with the [receiver](Firmware/README.md#receiver) and pair it with the UNO Q. Then, optionally, install [VGGT-SLAM and the conversion tools](Software/README.md).

All hardware, firmware, and software needed to build, stream, record, and map is provided in the repository. Refer to the [hardware README](Hardware/README.md), [firmware README](Firmware/README.md), and [software README](Software/README.md) for detailed instructions.

> [!IMPORTANT]
> Before pairing, turn off the UNO Q's Bluetooth audio profiles as described in the [firmware README](Firmware/README.md#bluetooth-setup-one-time). Otherwise Windows installs the board as a headset, and its audio traffic starves the data link.

## Usage
Once the hardware is connected and the UNO Q app is running, the stream can be viewed live, recorded, converted to video, or mapped with SLAM from the PC.

```text
  BNO085 IMU + 2x mics ──► Nano ESP32 ──USB serial──┐
                                                    ├──► UNO Q (main.py) ──Bluetooth RFCOMM──► PC: viewer.py / receiver.py
  2x USB cameras ─────────────────USB hub───────────┘                                              │
                                                                     recordings/ ◄─────────────────┤
                                                                         │                         ▼
                                                    make_video.py, enhance_audio.py, slam.py     live SLAM map (--slam)
```

### Viewing the Stream
The viewer shows both cameras, live audio, and the IMU in one native window. Run it from the repository root with the UNO Q's Bluetooth address:

```bash
uv run Firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D                      # live from the UNO Q
uv run Firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D --record recordings  # live, and record
uv run Firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D --slam               # live, with the SLAM map
uv run Firmware/receiver/viewer.py --replay recordings/<dir> --loop        # replay a recording
```

| **Key**     | **Effect**                                         |
| ----------- | -------------------------------------------------- |
| M           | Mute or unmute the audio                           |
| + / -       | Raise or lower the volume                          |
| S           | Save a snapshot of both cameras and the window     |
| Q or Esc    | Quit                                               |

### Recording and Converting
Recordings are saved to `recordings/<timestamp>/`, with one folder of JPEG frames per camera, `pose.csv`, `audio.wav`, and `hello.json` with the stream settings. The conversion tools turn a recording into media that plays anywhere:

```bash
uv run Software/conversion/enhance_audio.py recordings/<dir>   # louder, filtered audio_enhanced.wav
uv run Software/conversion/make_video.py recordings/<dir>      # video.mp4 with both cameras and audio
```

### Mapping with SLAM
[VGGT-SLAM 2.0](https://github.com/MIT-SPARK/VGGT-SLAM) builds a dense 3D map from one camera, on an NVIDIA GPU. It runs live in the viewer with `--slam`, or offline on a recording with a trajectory report:

```bash
uv run Software/slam/slam.py recordings/<dir>
```

See the [software README](Software/README.md) for installation, calibration, and limits.

### Developing with Gladiolus
The UNO Q streams a simple framed protocol, defined in [`protocol.py`](Firmware/unoq/python/protocol.py) and shared by the UNO Q and the PC. New software can read it live with `Receiver(sock).messages()` from [`receiver.py`](Firmware/receiver/receiver.py), or work from the files in a recording.

| **Message** | **Contents**                                                                        |
| ----------- | ----------------------------------------------------------------------------------- |
| `HELLO`     | JSON stream settings: cameras, output and capture size, frame rate                  |
| `POSE`      | IMU time, yaw, pitch, roll, acceleration, quaternion, gyro, and heading accuracy    |
| `AUDIO`     | Time, sample index, rate, channel count, and 16-bit PCM samples                     |
| `IMAGE`     | Camera ID, width, height, and a JPEG frame                                          |

A few starting points in the repository:
- **Stream settings.** Frame rate, resolution, JPEG quality, and mono audio are set in the UNO Q's [`config.py`](Firmware/unoq/python/config.py), within the Bluetooth bandwidth budget described in the [firmware README](Firmware/README.md#bandwidth).
- **Ear servos.** The UNO Q's MCU [`sketch`](Firmware/unoq/sketch/) is reserved for driving the ear rotation servos.
- **Perception.** Recordings and the live message stream can feed object detection, tracking, or range estimation alongside the [SLAM pipeline](Software/slam/).
- **Testing without hardware.** [`synth.py`](Software/slam/synth.py) writes a synthetic recording with ground truth, for testing the viewer and SLAM.

## Notes and Acknowledgements
Gladiolus was designed in part for the "Build the Autodesk University 2027 Product" contest, hosted by [Hackster.io](https://www.hackster.io/contests/autodesk-university-2027-product). Thank you to Hackster.io for providing the Arduino UNO Q hardware that was used to design and construct the project.

Gladiolus is in active development. The current firmware and software cover the minimal capabilities from the [project specification](docs/PROJECT_SPEC.md) (capturing, streaming, and storing images and audio) and SLAM from the basic capabilities.

> [!NOTE]
> The ear servos are not handled yet: the cameras are assumed to face forward, with a fixed roll tilt corrected in software. Planned work includes commanding the ears with audiovisual cues, object detection and tracking, range estimation, and eventually autonomous responses to the wearer's task commands.

Gladiolus is released under the [MIT License](LICENSE).
