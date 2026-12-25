# Hardware notes

These notes describe the later Pi build in the project summary. The [older schematic](../Wiring/) belongs to the earlier repository build. Check the physical robot before using either as a wiring guide.

## Base and controller

The Raspberry Pi 3B+ ran the web server and control code. An L298N drove the left and right DC motors. ENA and ENB were tied high in the reported setup. The drive code used BCM GPIO numbers.

| Function | BCM GPIO |
| --- | --- |
| Left back | 5 |
| Left forward | 6 |
| Right back | 13 |
| Right forward | 19 |

Both motor pairs had reversed wires during testing. One channel also had a loose or incorrect connection. The owner corrected the wiring. The summary reports that the software direction map was correct.

## Arm

| Function | Servo | Notes |
| --- | --- | --- |
| Gripper, s1 | MG90S | One physical servo |
| Wrist roll, s2 | MG90S | One physical servo |
| Wrist pitch, s3 | MG90S | One physical servo |
| Elbow, s4 | MG996R | One physical servo |
| Left shoulder, s5 | MG996R | One physical servo |
| Right shoulder, s6 | MG996R | Mirrored with 180 minus the s5 angle |

There are six physical servos and five logical controls. The Pi sends commands to the PCA9685 over I2C. The board generates the servo signals. The summary reports address 0x40 and an all call address of 0x70. The Pi uses physical pin 3 for SDA and pin 5 for SCL. Physical pin 6, 9, or 14 can provide ground. Physical pin 1 is 3.3 V and pin 2 is 5 V. Check pin numbers before connecting power.

The summary does not give the final PCA9685 channel map. An earlier test tool had the gripper and pitch channels swapped. Trace and label each channel before testing.

## Power and camera

The servo rail used a buck converter rated at 12 A. A shared ground connected the Pi and servo supply. The exact converter model, output setting, battery connection, and final power layout need to be checked on the robot. A current rating alone does not prove that the supply can handle every load. Do not power the servos from the Pi GPIO pins.

The Pi camera was mounted about 15 degrees down. Its exact model and height were not recorded. Camera position matters to the ground distance estimate.

## Servo shaking

The larger servos shook when driven from the Pi GPIO path. The same servos ran smoothly after the PCA9685 was connected. The owner did not install the four spare MG995 servos to get this result. Signal timing or quality was the likely cause. No scope trace was captured to prove the exact cause.

The investigation also found a release bug, repeated pulse writes, and a possible wrist angle range mismatch. These were separate issues. The shoulder travel still needs calibration. Use the [test checklist](testing.md) before trying full travel.
