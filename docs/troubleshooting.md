# Troubleshooting record

## Base direction

Both wheels ran in the opposite direction from the expected commands. One channel also lost power until a loose or incorrect connection was fixed. The owner swapped the motor wires and corrected the connection. The software mapping did not need to change.

Check physical direction with the wheels lifted. Record which motor lead goes to each output before changing code.

## Large servo shaking

The three MG996R servos shook or buzzed on the direct GPIO path. The three MG90S servos did not show the same behavior. The investigation found several issues.

| Check | Result |
| --- | --- |
| Release logic | The old release function let go of load bearing joints. It was changed to release only wrist roll. Shaking remained. |
| Zero pulse | The installed lgpio build rejected a zero width servo pulse. The release path was changed to use zero PWM with a GPIO fallback. Shaking remained. |
| Repeated writes | Writing only when the value changed gave a small improvement. |
| Pulse range | A wrist setting of 360 degrees did not match the expected range of a standard positional MG90S. The actual wrist variant still needs confirmation. Pulse sweeps did not remove the large servo shaking. |
| Power | A separate supply and capacitors were tried. Neither removed the shaking. The supply rating alone did not establish signal quality. |
| Wiring | Direct connections reduced some shaking compared with the breadboard. A shared ground was checked. A ground wire briefly touched the 3.3 V pin and the Pi restarted. |
| Servo swap | Different large servos still shook on the same direct GPIO setup, even with the horn removed. The owner bought four spare MG995 units. |
| PCA9685 | The original MG996R servos ran smoothly when the PCA9685 supplied their signals. The spares were not installed. |

The observed fix points to signal timing or quality on the direct GPIO path. No scope trace was captured, so the exact cause remains unconfirmed. The shoulder still needs its travel and pulse limits checked.

## I2C setup

The first attempt could not open /dev/i2c-1. In the reported Pi setup, the I2C setting in /boot/firmware/config.txt was commented out. Enabling it and rebooting made the device available. The scan then showed 0x40 and the PCA9685 all call address 0x70.

## Vision and motion

A fixed background image becomes stale when the robot moves. The later design sampled the floor color from each frame instead. A guard was added to keep a wall from slowly becoming the floor model.

Early avoidance could spin or drive toward a blockage. Later versions added a reverse escape, a committed turn, and a counter for repeated turns. Drive commands also gained a speed ramp and timeout. These changes still need testing in the real space.

## Cloud experiment

The separate Gemini branch used cloud advice for gestures and hazards and a chat command layer. An eight second timeout was below the service minimum reported at the time. Frequent polling also exceeded the reported request limit. The branch added a request budget, backoff, and clearer errors. It was set aside when the project moved toward local vision. Current service limits were not checked.
