# Gladiolus Hardware
All the `.step` files needed to print Gladiolus are included in this section of the repository: the two sensory units (ears) with their stands, and the box that houses the Nano ESP32.

The full, editable CAD design is available on the [OnShape Document](https://cad.onshape.com/documents/5bbc5bebcc765ec55b0f4b9a/w/3cddc9dce94aa054201d9826/e/87513f10a3e48ac0fcc293db), except for sensory module CD designs, which are uneditable as they were designed with Autodesk Fusion.

All CADed components were printed using a BambuLab A1 Mini printer, using roughly 100 grams of PLA material at 10% infill with supports.

## Printed Parts
| **Assembly**     | **Files**                                                        | **Notes**                                    |
| ---------------- | ---------------------------------------------------------------- | -------------------------------------------- |
| Sensory unit     | `Sensory Top`, `Sensory Base`, `Servo Horn`                      | Print two sets, one per ear                  |
| Sensory stand    | `Sensory Stand`, `Stand Connector`                               | Holds each ear to the headset, 4 of each are needed                |
| Nano box         | `Nano Box`, `Nano Box Lid`, `Box Stand`                          | Houses the Nano ESP32, two box stands are needed                        |

## Components
| **Component**                  | **Units** | **Purpose**                                                                 |
| ------------------------------ | --------: | --------------------------------------------------------------------------- |
| OV2735 2MP USB camera          |         2 | One per ear, mounted in the sensory top                                     |
| Adafruit I2S MEMS microphone   |         2 | One per ear, for directional audio                                          |
| TK-S037 3g 360° servo          |         2 | One per ear, rotates the sensory unit (not yet driven by the firmware)      |
| BNO085 IMU                     |         1 | Head pose tracking                                                          |
| Arduino Nano ESP32             |         1 | Reads the IMU and microphones, in the Nano box                              |
| Arduino UNO Q                  |         1 | Reads the Nano and cameras, and streams everything over Bluetooth           |
| USB-C hub                      |         1 | Connects the Nano and both cameras to the UNO Q                             |
| 20000 mAh power bank           |         1 | Powers the system, carried at the waist                                     |

### Assembly
Once all printed parts and components are obtained, take the following steps for assembly.

**Electronic Assembly**
1. Solder the header pins onto the microphones and IMU, ensuring that the pins are on the opposite side of the microphone and on the same side as the IMU chips.
2. Attach jumper wires to the microphone and IMU header pins, then cut and combine the wires as follows.
3. For the microphones, solder together the left microphone's `SEL` wire to its `GND` wire and the right microphone's `SEL` wire to its `3V` wire.
4. For the IMU, attach its wires to the Arduino Nano ESP32 either with the Full UART configuration, as detailed in this [guide](https://cdn-learn.adafruit.com/downloads/pdf/adafruit-9-dof-orientation-imu-fusion-breakout-bno085.pdf), or the UART-RVC configuration, as detailed in this [guide](https://learn.adafruit.com/adafruit-9-dof-orientation-imu-fusion-breakout-bno085/uart-rvc-for-arduino). Full UART is generally better for fidelity.

**Sensory Module Assembly**
1. Mount the 3.7g servo into the sensory base using included screws, ensuring that the servo wire is accessible through the side hole. Attach the 3D printed servo horn to the servo using a screw.
2. Attach the sensory top to the servo horn using two 4mm M2 screws. Mount one microphone board on the top of the sensory top, threading the attached jumper wires through the slot, between the standoffs for the camera mount, and out through the front hole of the sensory base.
3. Thread one low-profile USB-C cable through the front hole of the sensory base, then plug a OV2735 camera into it on the other side. Then mount the camera onto the four standoffs on the sensory top.

Once finished with electronic assembly and both sensory modules, proceed to wiring.

## Wiring
```text
  BNO085 IMU ──UART──┐
  Left mic ───I2S────┼──► Nano ESP32 ──USB──┐
  Right mic ──I2S────┘                      │
  Left camera ──USB─────────────────────────┼──► USB-C hub ──► UNO Q ◄── power bank
  Right camera ─USB─────────────────────────┘
  Servos ──► (not yet connected)
```

### IMU and Microphones
The IMU and both microphones connect to the Nano ESP32, as set in [`gladiolus_nano.ino`](../Firmware/nano/gladiolus_nano/gladiolus_nano.ino):

| **Part**          | **Pin**   | **Nano ESP32** | **Notes**                                   |
| ----------------- | --------- | -------------- | ------------------------------------------- |
| BNO085            | SDA (TX)  | D0 (RX)        | UART mode: TX and RX are crossed            |
| BNO085            | SCL (RX)  | D1 (TX)        | UART mode: TX and RX are crossed            |
| Both microphones  | BCLK      | D8             | Shared                                      |
| Both microphones  | DOUT      | D6             | Shared                                      |
| Both microphones  | LRCL      | D4             | Shared                                      |
| Left microphone   | SEL       | GND            | Selects the left channel                    |
| Right microphone  | SEL       | 3V3            | Selects the right channel                   |

The BNO085's P0 and P1 mode pins must match `IMU_MODE` in the sketch (P0 = HIGH and P1 = LOW for the default RVC mode), and are read only at power-up. See the [firmware README](../Firmware/README.md#nano-esp32) for details.

### Cameras and USB
Both cameras and the Nano connect to the UNO Q through the USB-C hub. Keep each camera in the same hub port, since the UNO Q identifies them by port (see [`config.py`](../Firmware/unoq/python/config.py)). USB-C cables are flexible enough to route through the rotating ear housings.

### Servos
The ear servos are not yet driven by the firmware. The UNO Q's MCU [`sketch`](../Firmware/unoq/sketch/) is reserved for them.

### Mounting
Attach the sensory unit stands to each side of each sensory module using M2 screws, then attach them onto a headset using the connecting pieces, where snug. Finally, attach the Nano box to a headset using the nano stands ass mounting brackets.