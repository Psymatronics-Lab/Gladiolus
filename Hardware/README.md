# Gladiolus Hardware
All the `.step` files needed to print Gladiolus are included in this section of the repository: the two sensory units (ears) with their stands, and the box that houses the Nano ESP32.

The full, editable CAD design is available on the [OnShape Document](https://cad.onshape.com/documents/5bbc5bebcc765ec55b0f4b9a/w/3cddc9dce94aa054201d9826/e/87513f10a3e48ac0fcc293db). Export updated `.step` files from there when the design changes.

<!-- TODO: print settings (material, layer height, infill, supports) and the approximate amount of filament needed. -->

## Printed Parts
| **Assembly**     | **Files**                                                        | **Notes**                                    |
| ---------------- | ---------------------------------------------------------------- | -------------------------------------------- |
| Sensory unit     | `Sensory Top`, `Sensory Base`, `Servo Horn`                      | Print two sets, one per ear                  |
| Sensory stand    | `Sensory Stand`, `Stand Connector`                               | Holds each ear to the headset                |
| Nano box         | `Nano Box`, `Nano Box Lid`, `Box Stand`                          | Houses the Nano ESP32                        |

<!-- TODO: quantities of Sensory Stand, Stand Connector, and Box Stand; what Box Stand attaches to; which parts hold the camera, microphone, and servo. -->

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
| MLX90640 thermal camera        |         1 | Optional, not yet supported by the firmware                                 |

See the BOM in the [main README](../README.md#design-stack-and-bom) for purchase links and prices.

<!-- TODO: fasteners (M2 screw sizes and counts, heat-set inserts if any). -->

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

<!-- TODO: cable routing through the sensory units and stands. -->

### Servos
The ear servos are not yet driven by the firmware. The UNO Q's MCU [`sketch`](../Firmware/unoq/sketch/) is reserved for them.

<!-- TODO: servo signal pins and power once the servo firmware is written. -->
