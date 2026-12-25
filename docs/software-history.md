# Software history

The versions below come from the project summary. A name in this list does not mean its source is included. The owner will add the missing Pi files later.

## Files available here

| File | Build and purpose |
| --- | --- |
| [Object-Recognition.py](../Firmware/Object-Recognition.py) | Older Pi camera and vision page with serial commands to the R4 |
| [Calibration.py](../Firmware/Calibration.py) | Older camera calibration page |
| [Arduino Code](../Firmware/Arduino%20Code) | Older Arduino sketch with arm angle calculations |
| [atlas_gemini_web.py](../Firmware/archive/atlas_gemini_web.py) | Available direct GPIO mission control file, kept as received |

The archived Python file has a v3 label in its opening text, but it uses direct GPIO servo control. Its name does not prove it is the Gemini branch. It is separate from the PCA9685 v3 described below. It has not been run on the robot as part of this documentation work.

## Later server versions

| Version | Changes recorded in the summary | Source here |
| --- | --- | --- |
| atlas_server.py | Camera stream, direct GPIO arm control, drive watchdog, floor color approach and explore modes, joystick and 2D arm view | No |
| atlas_gemini.py | Separate experiment with cloud advice for gestures and hazards, plus a chat command layer. Request limits, timeouts, and error messages were revised | No |
| atlas_server_v2.py | Limited release to wrist roll, locked the arm during autonomy, parked before driving, improved escape and floor learning, added speed ramps and turn commitment | No |
| atlas_server_v3.py | Added a live 3D view, arm and base controls, keyboard input, detection sensitivity and mask view | No |
| atlas_server_v4.py | Changed elbow angle meaning, aligned 2D and 3D geometry, added individual hold controls and jog feedback | No |
| atlas_server_v5.py | Wrote servo pulses only when values changed. Shaking improved slightly but remained | No |
| atlas_mission_control.py | Moved servo signals to PCA9685 using smbus2, kept mirrored shoulders, added speed and acceleration limits per joint | No |
| atlas_mission_control_v2.py | Corrected PARK to shoulder 0, elbow 180, pitch 4, roll 90, gripper 4. Combined keyboard and joystick drive input and added a page error banner | No |
| atlas_mission_control_v3.py | Added pose and path checks, a pickup state machine, and error handling for background work and requests | No |

## Diagnostic tools

The summary also names these tools. Their source is not included here.

| Tool | Purpose |
| --- | --- |
| elbow_only.py | Hold one direct GPIO pulse for observation |
| servo_calibrate.py | Direct GPIO pulse sweep page, port 8090 |
| pca_one_servo.py | First single channel PCA9685 test |
| servo_pca_tester.py | PCA9685 pulse sweep page, port 8092 |
| servo_pca_multi.py | Multiple channel test page, port 8093 |
| servo_pca_multi_v2.py | Corrected the gripper and pitch channel swap |
| motor_test.py | Identify the motor input and direction mapping |

## Limits of the record

The last described version was tested offline with 40,000 random poses and a sustained jog toward the floor. The summary reports no accepted violations in that test. The test code and results are not included. These checks do not establish physical safety.

PICK searches for candidates, centers, approaches, then tries a hover, descent, close, lift, and camera check. It can abort and ignore a failed candidate for a time. The last version used placeholder robot dimensions and had not completed an end to end pickup test on the physical robot.

The older repository describes an Arduino based inverse kinematics path and credits a trained object detector. The later server used floor color segmentation because a fixed background image changes as the robot moves. Treat these as separate approaches.
