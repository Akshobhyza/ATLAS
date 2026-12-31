# ATLAS

ATLAS is a small mobile robot built to explore a space, find objects on the floor, and move its arm toward a possible grasp. It combines a camera, a two wheel base, an arm, and a web control page.

**Project status:** The files originally in this repository are an older build. A later Raspberry Pi 3B+ build used an L298N motor driver and a PCA9685 servo board. The later design is described in the project record. Its full final source and newer CAD exports are not included here. The owner plans to add those from the Pi later.

## What is in this repository

| Location | Contents |
| --- | --- |
| [CAD](CAD/) | Older arm STEP file and a ZIP containing a STEP export |
| [Firmware](Firmware/) | Older Pi vision scripts and Arduino code |
| [Firmware/archive](Firmware/archive/) | Available direct GPIO mission control file, kept as received |
| [Wiring](Wiring/) | Older KiCad schematic |
| [Hardware notes](docs/hardware.md) | Later build, connections, and open checks |
| [Software history](docs/software-history.md) | Version changes and source availability |
| [Setup guide](docs/setup.md) | How to review the available code and prepare a safe test |
| [CAD notes](docs/cad.md) | Existing exports and original Onshape links |
| [Test checklist](docs/testing.md) | Checks to complete before trying autonomous pickup |
| [Troubleshooting](docs/troubleshooting.md) | Problems, tests, and observed fixes |
| [Price notes](docs/prices.md) | Price sources and limits |

## Two builds

### Older repository build

The original design used a Raspberry Pi for camera processing and an Arduino UNO R4 WiFi for motion commands. An UNO R3 was considered and then removed from that design. The original firmware includes a Pi script that sends commands over serial and Arduino code that calculates arm angles. The original parts list also records BTS7960 motor drivers and a display and distance sensors. The exact final use of each listed item is not confirmed.

### Later build

The later build ran control on the Raspberry Pi 3B+. An L298N drove two base motors. Six physical servos moved five arm functions because the shoulder pair moved together. The PCA9685 generated the servo signals after direct GPIO control caused visible shaking on the larger servos. The camera was tilted about 15 degrees down.

The later mission control design included manual driving, arm controls, a live camera feed, views of the arm, and vision modes. The last described version also included a pickup sequence and checks against the floor and body. The base and servos worked after wiring and signal changes. The final pickup sequence had only offline testing in the project record. Real robot measurements and channel calibration were still needed.

## How the later design works

1. The Pi captures camera frames and looks for areas that differ from the floor color.
2. The control page shows the video and lets an operator send drive and arm commands.
3. In the proposed pickup sequence, the robot searches, centers on a candidate, and approaches it.
4. The arm planner checks the proposed pose and path before moving toward a grasp.
5. After closing and lifting, the camera checks whether the object is still visible at its previous floor location.

The robot has no weight or grip sensor. Size and reach checks cannot tell whether the arm can lift an object's mass. A missing object in the camera view does not prove it is held. The camera also has a blind area near the robot.

## Getting started

Read the [setup guide](docs/setup.md) and [test checklist](docs/testing.md) before running any code. Some files start hardware or background control loops as soon as they are loaded. Keep the robot supported with its wheels clear of the surface and have a physical way to cut motor and servo power.

The older Pi scripts use Python, OpenCV, Picamera2, NumPy, and Flask. The older README named Python 3.11. The archived direct GPIO file uses a different web server and may use gpiozero, lgpio, or RPi.GPIO on the Pi. These files belong to different builds and cannot be assumed to share wiring.

## CAD and wiring

CAD Demo Link:
https://cad.onshape.com/documents/8344d425af85321919fd70ba/w/e938afa8e847260ac57abb2e/e/849c61a34d9bbbbca970fb94

Wiring current schematic layout:
<img width="1512" height="982" alt="Screenshot 2026-12-31 at 11 47 12 AM" src="https://github.com/user-attachments/assets/acd88f54-eb6e-4f71-9ad9-c7e557ae975e" />

This robot is not controlled or does include a custom PCB due to the many different components that are required to be at different places on the robot which would make one PCB too big to design and simply not possible to manufacture due to the locations of certain components.


## Current limits

- The later robot dimensions in the last described software were placeholders. Measure the links, shoulder mount, chassis, and camera height before trusting reach or collision checks.
- The shoulder travel and pulse limits still needed calibration.
- The full PCA9685 mission control files and newer CAD exports are still on the owner's Pi or in the owner's files. They are not included in this record.
- No simulator was built. A PyBullet model was discussed as a possible future step.

## Project image

<img width="1512" height="982" alt="Screenshot 2026-12-31 at 11 33 31 AM" src="https://github.com/user-attachments/assets/890276cb-f32b-492c-b487-4f12b7fb6a9c" />
<img width="1512" height="982" alt="Screenshot 2026-12-31 at 10 39 41 AM" src="https://github.com/user-attachments/assets/d3a286a5-fc1b-4509-8c25-b086fc480052" />
<img width="1512" height="982" alt="Screenshot 2026-12-31 at 10 40 07 AM" src="https://github.com/user-attachments/assets/4b7640c4-a27d-4616-ac2b-b01c96a67a0b" />
<img width="1512" height="982" alt="Screenshot 2026-12-31 at 10 39 35 AM" src="https://github.com/user-attachments/assets/a8cb7704-b455-4b54-8228-9016c4417a32" />


## Credits

The project used Raspberry Pi hardware, Arduino hardware in the older design, OpenCV for vision, and KiCad for the schematic. The older project also credits TensorFlow, MobileNet SSD, COCO, and Onshore for hardware design. See the [software history](docs/software-history.md) for the difference between the older design and the later floor color detector.
