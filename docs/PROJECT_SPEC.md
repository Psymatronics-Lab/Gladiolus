# Project Specifications

# Overview

We propose **Gladiolus**, a sensing platform that enhances human perception abilities, assists in multitasking, and enables real-time information tracking. It is an add-on accessory to an existing headset, consisting of a computing unit and two cat ear inspired sensing units that provide visual and auditory perception.

![](assets/uP8Mi16aDHf6Bp9LGvQwXUGMMXSrdKk3FTFbWlNunx8=.jpeg)

Above is a rough design diagram of the Gladiolus platform. It is designed to mount flexibly but securely on a wearable headband or headset and consists of a central computing unit connected to two rotating sensory units on the sides. Each sensing unit consists of a servo to drive rotation, as well as a camera for vision and omni-directional microphone for audio. When combined, the two sensory units allow for multi-directional perception, and stereo vision and directional audio detection when synchronized. The computing unit consists of a computing board, an IMU for head pose tracking, and a thermal camera for temperature sensing. A separate, waist-mounted or similarly carried battery pack is used for power.

# Bill of Materials

| **Component**                     | **Link**                                                                                              | **Units** | **Unit Cost** | **Total Cost** |
| --------------------------------- | ----------------------------------------------------------------------------------------------------- | --------- | ------------- | -------------- |
| Arduino UNO Q                     | https://www.arduino.cc/product-uno-q/                                                                 | 1         | 79.00         | 79.00          |
| USB-C Hub                         | https://www.amazon.com/UGREEN-Ports-Multiple-USB-C-Power/dp/B0D9Q9WCLX/                               | 1         | 17.99         | 17.99          |
| TK-S037 3g 360° Servo             | https://www.aliexpress.us/item/3256807606318944.html                                                  | 2         | 3.56          | 7.12           |
| Adafruit I2S MEMS Microphone      | https://www.adafruit.com/product/6049                                                                 | 2         | 8.95          | 17.90          |
| OV4689 4MP USB2.0 Camera, 92° FOV | https://www.waveshare.com/product/modules/cameras-audio-video/usb-cameras/ov4689-4mp-usb-camera-a.htm | 2         | 17.99         | 35.98          |
| BNO085 IMU                        | https://www.adafruit.com/product/4754                                                                 | 1         | 29.50         | 29.50          |
| MLX90640 FOV-55 Thermal Camera    | https://www.waveshare.com/mlx90640-d55-thermal-camera.htm                                             | 1         | 54.99         | 54.99          |
| 20000 mAh Power Bank              | https://www.amazon.com/INIU-Portable-Upgraded-P512-20000mAh/dp/B0FX7T4H7D/                            | 1         | 32.99         | 32.99          |
|                                   |                                                                                                       |           | **TOTAL**     | **275.47**     |

Common hardware components (i.e., wires, screws, USB-C cables, etc.) are not listed in detail until a design can be finalized. In general, M2 screws will be used for mounting.

# Risks and Mitigations

We address some potential risks of the design and development process, and suggest potential mitigations of these risks that we would take to rectify the design or have already included as a design decision.

* **Cost of design is too high.&#x20;**&#x49;t is possible to reduce the design cost significantly (\~\$55) by excluding the thermal camera module, which does not impact core capabilities.
* **Mount is unstable or causes module wobble.&#x20;**&#x57;e have designed for a flexible mounting system with two points of contact, and stabilize each module together with linkages to reduce individual movement. Additionally, the flexibility of the TPU base can be adjusted based on testing.
* **Servo vibrations could impact IMU or microphone readings.** We separately place the IMU onto the computing unit, thus reducing vibrations it can feel from the servos. Additionally, we place microphones at the tip of the sensory units to reduce noise from servo rotations. An insulative material could be placed around the servo mounts to prevent vibrations and noise.
* **Design is too heavy to be worn comfortably.&#x20;**&#x4D;ost electrical components are as light as possible, and heavy motors or metallic components are deliberately excluded. 3D printed housing and components will be made with the minimum walls and infill to ensure structural strength while reducing material use.
* **Camera rotation causes cabling issues.&#x20;**&#x54;his was a major issue that warranted a design rework. Instead of using MIPI CSI style cabling, with 22-pin FFCs, we instead opt for USB-C integrated cameras, while also abstracting most of the image processing steps to the on-camera hardware. USB-C cables are much more dynamically flexible and wear resistant, and thus can be routed more aggressively through the rotating housing. This however does require the use of a USB hub instead of the native Arduino UNO Q CSI-pin interface.
  * Calculated data throughput is reasonable for 4MP cameras operating at 30fps on 1080p or 1280p quality with MJPEG compression.

# Capability Goals

We list capability goals in a milestone format for the project. Since the main goal of the device is to extend human perception abilities and improving multitasking, most basic capabilities should center around passive functionality (i.e., observing audio and visual data from directions where the user is not engaged in, creating environment maps), and advanced capabilities will focus more on active functionality (i.e., estimating distance and temperature, selective listening and visual recording, task-aligned observation).

**Minimal Capabilities**

* Capture, stream, and store images and audio from the sensory and computing units to an external service.
* Manually operate sensory units to observe different targets.

**Basic Capabilities**

* Command sensory units to observe targets with audiovisual cues (i.e., hand gestures, vocal commands).
  * Issue different commands to control both sensory units asynchronously or synchronously.
* Utilize sensory unit data for SLAM.
* Utilize sensory unit data for object detection and object tracking.
* Utilize sensory unit data for range estimation.

**Advanced Capabilities**

* Respond autonomously to user task commands (i.e., find the required point of interest, collect data, and generate audio output for the user).
* Provide passive detection audio output for the user (i.e., passively identified points of interest, safety warnings).
* Utilize thermal camera data for low-light operations, temperature-related tasks, and enhanced object tracking.

# Changelog

* Considering a change from a head-mounted computing unit to a waist-mounted computing unit near the battery holder. This is to prevent excess weight from accumulating at the headset mounting points and head in general. Additionally, this allows for better size constraints when designing the computing unit case.
  * Requires the design of a head-mounted sub-station unit to collect sensor unit microphone wires and previously computing unit mounted sensor wires into a single information wire bundle for ease of handling.
  * Consideration of potential wire-information passing problems for longer wire lengths, and electromagnetic interference.
