# Test checklist

The later server's last reported tests were offline. Complete the following checks on the actual robot before using autonomous pickup.

## Before power

- Support the arm and lift the wheels clear of the surface.
- Check the power rails, polarity, shared ground, and current ratings against the actual parts.
- Trace the motor wires and PCA9685 channels. Check the gripper and wrist pitch in particular.
- Keep a physical power cutoff within reach. A web button cannot replace it.

## Controlled checks

- Run only one hardware program at a time.
- Check one motor at a time and confirm its direction with the wheels lifted.
- Check one servo at a time using small moves. Stop if it binds, heats up, or draws abnormal current.
- Record safe pulse limits for each servo. Check the mirrored shoulder pair together only after checking each side.
- Measure the arm, chassis, and camera. Replace placeholder values in the later server before trusting its geometry checks.
- Check manual stop, command timeout, and behavior when the control page disconnects.
- Test the floor detector in the intended light and on the intended surface. Check that walls are not learned as floor.

## Pickup checks

Start with a light, soft object and a clear area. Observe each stage before allowing a full sequence. The camera has a blind area near the robot, and there is no force or weight sensor. A camera check that no longer sees the object does not prove a successful grasp. Stop the test if the object is moved, the arm binds, or the base becomes unstable.

Record measurements, software version, test conditions, results, and any failures before calling a test complete.
