# BioBuzz PlayStation controls

[Print both controller sheets](playstation-controls.pdf) on US Letter in landscape orientation, one page per driver.

Select the correct Red or Blue OpMode, press INIT, and check for **Dec 14 - explicit shot presets** on the Driver Station. Earlier builds handle the feed buttons differently.

## Gamepad 1 · Drive and intake

[![Gamepad 1. Left stick drives and strafes, right stick turns, Triangle toggles field-centric drive, and Share resets heading. L1 and R1 limit speed to 20% and 40%. R2 intakes and L2 reverses. Square re-zeros the turret during INIT.](gamepad-1-drive.svg)](gamepad-1-drive.svg)

## Gamepad 2 · Shooter and turret

[![Gamepad 2. Hold L2 and tap D-pad Up for the tag preset. Release L2 before pressing Cross to feed one ball or Circle to feed two. Square decreases power and Triangle increases it. Share cancels the feed and stops the wheels.](gamepad-2-operator.svg)](gamepad-2-operator.svg)

### Before a shot

1. Hold **L2** and tap **D-pad Up**. Either order works while the buttons overlap. Pressing L2 first avoids running the intake. A steady rumble means a matching tag is visible.
2. Check **Shot preset** and **Shooter RPM R/L** on the Driver Station. The preset can use the last tag seen, even if the robot has moved. If no matching tag has been seen, the wheels stop and the gate closes. Retry with a visible tag or choose a manual preset such as **R3**.
3. Release L2 and Up, then tap **Cross** for one ball or **Circle** for two. Both require an active preset. If you pressed a feed button early, release it and tap again. The feed waits for wheel speed.
4. **Square** lowers the tag power multiplier and **Triangle** raises it in steps of 0.05 in either layer. Changes apply immediately to an active tag preset. **Share** stops the wheels and intake, clears a waiting feed, closes a tag-held gate and resets the multiplier to 1.00. Choose a new preset before feeding again.

If the feed is waiting for wheel speed, Gamepad 1’s intake triggers yield. While the tag preset holds the gate open, Gamepad 1’s R2 stays blocked. Press Gamepad 2 **Share** before collecting again. Steering should still respond. If both drivers lose control, record the time and any Driver Station warning. Look for `BioBuzzTeleOp` in the Robot Controller log.

The PlayStation face buttons Cross, Circle, Square and Triangle correspond to FTC A, B, X and Y. Share maps to Back and Options maps to Start. L3 and R3 mean pressing the sticks inward. This build has the ramp, slide, Flower lockout and automatic chassis turn disabled.

See the [full control guide](../TeamCode/TELEOP_CONTROLS.md), [button handling](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BioBuzzTeleOp.java) and [enabled features and preset values](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RobotConfig.java).
