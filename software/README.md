# Gladiolus Software
The software runs on a PC and works with the stream from the [receiver](../Firmware/README.md#receiver), either live or from recordings: VGGT-SLAM builds a 3D map of the surroundings, and the conversion tools turn recordings into media that plays anywhere.

| **Folder**     | **What it does**                                                                    |
| -------------- | ----------------------------------------------------------------------------------- |
| `slam/`        | VGGT-SLAM mapping, its installer, camera calibration, and synthetic test data       |
| `conversion/`  | Louder, filtered audio and MP4 videos from recordings                               |

## Setup
Set up the receiver environment first (see the [firmware README](../Firmware/README.md#receiver)). It installs these requirements too:

```bash
uv pip install -r Firmware/receiver/requirements.txt -r Software/requirements.txt
```

SLAM also needs an NVIDIA GPU (Ampere or newer recommended, with about 6 GB of free memory) and VGGT-SLAM, installed once from the repository root:

```bash
Software/slam/setup_vggt_slam.sh
```

The script clones VGGT-SLAM 2.0, its VGGT fork, and SALAD into `third_party/` at pinned commits, and installs them with CUDA PyTorch 2.3.1. It creates `.venv` from the system Python 3.12 if it doesn't exist yet. The model weights (about 5 GB) download on the first run.

> [!NOTE]
> For GPUs that CUDA 12.1 doesn't support, such as the RTX 50 series, choose a newer PyTorch:
> `TORCH_PKGS="torch==2.7.1 torchvision==0.22.1" TORCH_INDEX=https://download.pytorch.org/whl/cu128 Software/slam/setup_vggt_slam.sh`.
> Without the GPU stack, everything except SLAM still works.

## SLAM
[`slam.py`](slam/slam.py) runs [VGGT-SLAM 2.0](https://github.com/MIT-SPARK/VGGT-SLAM) (MIT SPARK) on one camera. Run it live in the viewer, or offline on a recording:

```bash
uv run Firmware/receiver/viewer.py 14:B5:CD:EA:D6:2D --slam    # live map in the viewer
uv run Firmware/receiver/viewer.py --replay recordings/<dir> --slam
uv run Software/slam/slam.py recordings/<dir>                  # offline, with a trajectory report
```

| **Option**          | **Effect**                                                                     |
| ------------------- | ------------------------------------------------------------------------------ |
| `--slam-cam 1`      | Map with the right camera instead of the left (`--cam 1` for `slam.py`)        |
| `--calib calib.json`| Undistort the images with a [camera calibration](#camera-calibration-optional) |
| `--submap-size 8`   | Keyframes per submap: smaller updates the map more often, larger gives VGGT more context |
| `--gpu 1`           | Run on the second GPU                                                          |
| `--no-imu`          | Ignore the IMU (`slam.py` only)                                                |
| `--save traj.csv`   | Write the keyframe trajectory to a CSV file (`slam.py` only)                   |

**How it works:**
- **Keyframes.** Optical flow on the CPU makes a frame a keyframe once the view has moved about 8% of the image width.
- **Submaps.** Every 8 new keyframes, plus one shared with the previous submap, go through the VGGT transformer in one batch. It predicts the camera poses and a dense depth map for each keyframe, in about 0.6–1.3 s on an RTX A4500.
- **Pose graph.** Submaps are joined in a pose graph. SALAD image retrieval recognizes revisited places and closes loops, which corrects the whole trajectory.
- **IMU.** Optional, and only used to find "up": after enough head turns, the rotation between the IMU and the camera is estimated, and the map is shown gravity-aligned.
- **Aspect ratio.** The UNO Q squeezes the 16:9 capture into 320×240. SLAM stretches each frame back to 16:9 before VGGT, using the capture size from the stream settings.

**In the viewer**, the cameras stack on the left and the map fills a panel on the right. It shows the map points, the keyframe trajectory, the latest camera, and a forecast of the next second, along with the SLAM state, loop closures, and GPU time per submap. SLAM runs in its own thread, so video and audio keep going while the GPU works.

| **Control**                  | **Effect**                 |
| ---------------------------- | -------------------------- |
| Drag                         | Orbit                      |
| Right-drag or Shift-drag     | Pan                        |
| Wheel                        | Zoom                       |
| T / F / H                    | Top view, follow the camera, colour by height |
| V / X                        | Reset the view, reset the map |

> [!IMPORTANT]
> **Limits.** The pose updates once per submap (every few seconds while walking), not every frame. Monocular SLAM has no absolute scale, so map units are arbitrary. The map only grows while the head moves. If the GPU falls behind, the oldest waiting keyframes are skipped, and if a submap fails (for example, the GPU runs out of memory), the map is reset.

### Synthetic Test Data
[`synth.py`](slam/synth.py) renders a textured room seen from a head walking a figure-eight, with ground truth, so SLAM and the viewer can be tested without hardware. `slam.py` then also prints the trajectory error.

```bash
uv run Software/slam/synth.py recordings/synth
uv run Software/slam/slam.py recordings/synth
```

On the 60 s synthetic walk, VGGT-SLAM builds one continuous map of 126 keyframes over the whole 17.5 m path, with 8 loop closures and 0.56 m RMS error after scale alignment.

### Camera Calibration (Optional)
SLAM doesn't need a calibration, since VGGT estimates the focal length itself, but with one it undistorts the images first.

1. Print a checkerboard, and measure one square.
2. Record while moving the board in front of the camera: near and far, in every part of the image, and tilted.
3. Run the calibration, which writes `calib.json`:
   ```bash
   uv run Software/slam/calibrate.py recordings/<dir> --cam 0 --board 9x6 --square 0.025
   ```

Pass it to SLAM with `--calib calib.json`. Calibrate again if you change `output_size` on the UNO Q.

## Conversion
Recordings store audio as a WAV file and video as one JPEG per frame. These tools turn them into media that plays anywhere. Both write new files into the recording folder and leave the originals unchanged.

```bash
uv run Software/conversion/enhance_audio.py recordings/<dir>   # writes audio_enhanced.wav
uv run Software/conversion/make_video.py recordings/<dir>      # writes video.mp4
```

**[`enhance_audio.py`](conversion/enhance_audio.py)** makes the audio audible on laptop speakers. The Nano applies no gain, so `audio.wav` sits around −55 to −75 dBFS. The tool cuts the rumble below 80 Hz, then boosts the loudest peak to −1 dBFS.
- `--gain-db 30` applies a fixed boost instead.
- `--highpass 0` keeps the low frequencies.

**[`make_video.py`](conversion/make_video.py)** writes an MP4 with both cameras side by side and the audio added, using `audio_enhanced.wav` if it exists (run `enhance_audio.py` first for audible sound). Frames are placed by the time the UNO Q stamped on them, so a dropped frame shows as the previous one held, and the video stays in step with the audio. ffmpeg comes with the `imageio-ffmpeg` package.
- `--cam 0` makes a video of one camera.
- `--fps` and `--scale` set the frame rate and size.
- `--no-audio` leaves the audio out.

Both tools accept several recordings at once, such as `recordings/*/`.
