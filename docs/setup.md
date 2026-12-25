# Setup guide

## Review the build first

1. Identify whether the robot has the older Arduino setup or the later Pi and PCA9685 setup.
2. Read the matching code and trace the wiring. The older KiCad schematic does not show the later servo board.
3. Keep the wheels off the ground, support the arm, and arrange a physical power cutoff before any live test.
4. Stop other control programs before running a hardware test. Two programs can compete for the same pins or I2C bus.

## Older repository code

The old README specified Python 3.11. The Pi scripts import Flask, OpenCV, NumPy, and Picamera2. Object-Recognition.py also imports pyserial as serial and expects the R4 at /dev/ttyACM0 at 115200 baud. Check the device name on the Pi. The Arduino Code file is a sketch using Arduino and Servo libraries. Open it in the Arduino IDE and select the actual board before compiling.

Picamera2 depends on the Raspberry Pi camera stack. Use the packages supported by the installed Raspberry Pi OS release. Do not assume a desktop Python environment can access the camera.

## Direct GPIO archive

The archived file uses the standard Python HTTP server and can use OpenCV, NumPy, Picamera2, gpiozero, lgpio, or RPi.GPIO depending on the available hardware paths. It binds to port 8080 and may initialize hardware when loaded. Read the pin definitions and the arm range settings first. Its 360 degree wrist settings need review against the actual servos.

After checking the hardware and dependencies, the file can be started from the repository root with

    python3 Firmware/archive/atlas_gemini_web.py

The page is at http://PI_ADDRESS:8080 on the local network. Replace PI_ADDRESS with the Pi address. The server listens on all interfaces and has no login in the available file. Keep it on a trusted isolated network. Do not expose it to the internet. Stop it with Ctrl+C and cut power if motion does not stop.

## Later PCA9685 build

The full later server is not included. The summary records smbus2 for I2C and a PCA9685 at 0x40. It also records that I2C was enabled in /boot/firmware/config.txt and the Pi was rebooted. On the matching Pi, check the OS documentation for the correct I2C setup. With i2c-tools installed, i2cdetect -y 1 can show the bus addresses. The 0x70 entry can be the PCA9685 all call address.

Before running the later server, confirm channel mapping, pulse limits, measured dimensions, and power wiring. Follow the [test checklist](testing.md).
