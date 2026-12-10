# BioBuzz TeamCode

See [ROBOT_SYSTEM.md](ROBOT_SYSTEM.md) for the in-depth robot, software, calibration, and
commissioning reference.

## Official FTC rules and resources

Use [FTC Resources](https://ftc-resources.firstinspires.org/) to look up the current season's rules,
game manuals, and official competition resources. Check the applicable season and manual before
making rule-dependent robot changes.

## Hardware names

The existing TeleOp and Tuning OpModes require these exact names in the Robot Configuration:
`frontLeft`, `frontRight`, `backLeft`,
`backRight`, `intake`, `turret`, `backboardSlide`, `launcher`, `rampLeft`, `rampRight`,
`launcherGate`, `hood`, `odometryLeft`, `odometryRight`, and `imu`. The eight motors are mapped as
`DcMotorEx`; the ramp, gate, and hood are positional `Servo` devices. The odometry names are mapped
as digital inputs, but pod encoder counts are not decoded yet. The hood starts at
`RobotConfig.HOOD_POSITION` and can be adjusted in TeleOp or Tuning within the current 0.0-1.0
software range; check the linkage travel before relying on either endpoint. If any required name is
missing, init stops with one error listing all of them. The Limelight is optional during bring-up; when
configured, name the Limelight 3A `limelight` to enable tag aiming.

See [ROBOT_SYSTEM.md](ROBOT_SYSTEM.md#recorded-hub-port-layout) for the stored hub, port, and
device-name layout. The optional odometry reader still expects pod encoders connected through motor
encoder ports, configured in
`RobotConfig.FORWARD_POD_MOTOR_NAME` / `STRAFE_POD_MOTOR_NAME`.

### Axon turret calibration bring-up

For `Turret Feedback Calibration`, configure Control Hub servo port 3 as a **CR Servo** named
`turretServo`, and Control Hub analog input 0 as `turretAngle`. This OpMode maps only those two
devices, so it can read the Axon feedback without initializing the old motor-based turret code.

Hold Gamepad 1 `LB` for a negative jog or `RB` for a positive jog; releasing both stops the Axon.
The jog power starts at 0.10 and can be adjusted from 0.05 to 0.20 with D-pad up/down. D-pad
left/right sets the known-angle label (1 degree per tap, or 10 degrees while holding `Y`). Press
`X` while stopped to set the current position as zero, `A` to save a voltage sample at the current
angle label, and `B` to clear saved samples. The mode reports raw voltage and does not apply angle
conversion or automatic travel limits.

The existing TeleOp and Tuning OpModes still expect the old `turret` motor and `launcher` motor
names. They remain unchanged until the later hardware-map update.

The controller assumes the slide is fully retracted and turret is at its known home angle the
first time an OpMode initializes after the app starts, and zeroes both encoders then. Later OpModes
keep that zero. To zero them again, put both at home and press Gamepad 1 `X` during TeleOp init.
The IMU orientation in `RobotHardware` matches the installed Hub: logo facing the robot's left,
USB facing up.

## Driver controls

The small badge beside an OpMode name in the Driver Station indicates which programming tool
created it. `OBJ` means OnBot Java; it does not change what the OpMode does.

See [TELEOP_CONTROLS.md](TELEOP_CONTROLS.md) for the complete Gamepad 1 and Gamepad 2 mapping,
including INIT actions, the Gamepad 2 trigger layer, and control priorities/cancel behavior. It is
the standalone quick reference for the current `BioBuzz TeleOp` implementation.

When the Limelight 3A is configured, the turret starts by aiming at the alliance's scoring HIVE
tags. Field-pose aiming is enabled with the accepted forward/strafe scales, a 72-inch start-to-
midfield distance, and the updated camera transform. Crossing midfield switches to the audience
HIVE tags; crossing back switches to scoring again. A fresh tag pose is combined with drive encoder
distance and IMU heading so the turret can keep pointing at the last observed target until it
reacquires a tag or switches HIVE groups. Verify pose signs and drift on the foam tile before
relying on dropout prediction. Set the Red and Blue pipeline indexes to match the Limelight
configuration.

## Build and deploy with ADB

From the repository root, run `.\deploy.ps1` to build the APK, find the Control Hub, install it,
and relaunch Robot Controller. The script checks the device model before installing, uses a
temporary Driver Hub USB relay when the computer cannot reach the Control Hub directly, and asks you
to stop the active OpMode before installation. Use `-ControlHubAddress host:port` if the Control
Hub's ADB address differs from the default `192.168.43.1:5555`; use `-DriverHubSerial` if multiple
Driver Hubs are connected. `-SkipBuild` installs an existing APK, and `-SkipLaunch` leaves Robot
Controller closed after installation.

This project deploys the Android Studio Robot Controller APK to the Control Hub. Stop the active
OpMode first. In PowerShell at the repository root, build and install the debug APK:

```powershell
.\gradlew.bat :TeamCode:assembleDebug
$adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe"
& $adb connect 192.168.43.1:5555
& $adb devices -l
& $adb -s 192.168.43.1:5555 install -r .\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
& $adb -s 192.168.43.1:5555 shell monkey -p com.qualcomm.ftcrobotcontroller 1
```

Replace `192.168.43.1:5555` with the Control Hub device ID shown by `adb devices -l` if it differs.
ADB can connect over USB or Wi-Fi. Android Studio's **Run** button performs the same build and ADB
install steps through its UI; using the commands above does not require running Android Studio.

The first move from the stock FTC-signed app to this project's debug-signed app requires a
one-time uninstall because their signing keys differ. Only do that if `adb install -r` reports a
signature conflict; it removes the app's private settings. Then install the APK without `-r`:

```powershell
& $adb -s 192.168.43.1:5555 uninstall com.qualcomm.ftcrobotcontroller
& $adb -s 192.168.43.1:5555 install .\TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
& $adb -s 192.168.43.1:5555 shell monkey -p com.qualcomm.ftcrobotcontroller 1
```

Future APKs signed with the same project key install with `-r` and preserve the app installation.
The `monkey` command launches Robot Controller after install; confirm it reaches its normal screen
and reconnect the Driver Station if needed.
During the first replacement on this robot, the SSID remained `20037-RC` and ADB stayed connected;
check the network after an app replacement rather than assuming its credentials reset.

## Calibration

Run `Motor Test` first with the wheels off the ground to check each drive motor's direction.

Run `BioBuzz Tuning` with the slide retracted and turret at home. Init resets both encoders, so home
both mechanisms before every start. It uses Gamepad 1 only. D-pad up/down selects a setting and
left/right edits it; hold Square (FTC X) for fine steps or Triangle (FTC Y) for coarse steps. Hold R2
plus D-pad left/right to step the turret target; R2 plus D-pad up returns it to zero. R2 plus Circle
flips between targets 60 degrees inside the exact software limits: -150 and +120 degrees. The limits
remain -210 and +180 degrees.

Hold the left stick button while moving the left stick to jog the slide. Hold the right stick button
while moving right stick X to directly power the turret motor. Hold LB or RB and move right stick Y
to set the ramp to level or stow; hold left trigger with right stick Y to jog the hood. Hold Cross
(FTC A) to run the launcher in velocity mode for diagnostics; hold Circle (FTC B) without R2 to
test the gate at any RPM. TeleOp uses open-loop power presets instead.

Keep maximum velocity at 360 degrees/second, speed-up acceleration at 720 degrees/second-squared,
and Kp at 0.0058. Braking acceleration is 190 degrees/second-squared. At 360 degrees/second, its
planned stopping distance is about 341 degrees. A 270-degree flip should peak near 285 degrees/second
and brake without a cruise segment. If it still overshoots, record its peak angle,
measured speed, profile speed, and power request before changing another setting. D-pad
changes it by 10 per tap, Square fine mode by 1, and Triangle coarse mode by 100. Keep
`TURRET_MIN_POWER` at 0.08; it is the measured breakaway value. Telemetry shows profile and measured
turret speed. Copy the displayed Java assignment into `RobotConfig`; tuner edits reset when the
Robot Controller app restarts. See
[`ROBOT_SYSTEM.md`](ROBOT_SYSTEM.md) for the full commissioning procedure.

The initial encoder counts, turret ratio, Flower positions, launch RPM, and timing values are bring
up estimates. Calibrate slide full extension, turret output-shaft counts per revolution, motor
encoder ticks per launcher revolution, and launch/feed timing with the mechanism clear. The
the ramp uses positional servos again. For 75 degrees at the 48T gear, the 12T servo gear needs to
rotate 300 degrees. On the configured 300-degree range, that uses the full 0.0-to-1.0 command
travel for both servos. Init commands both to stow position 0.0; the left servo's software reversal
makes its physical direction opposite while keeping the same logical target. Index the horns so both
sides physically align at stow, then verify the level endpoints in Tuning without binding.

`Pedro Localization Check` is a manual encoder/IMU calibration mode, not path following. It starts
at local pose `(0, 0, 0)` using the accepted forward, strafe, and turn scales; field-pose tracking
uses IMU heading. The check also reports an IMU-fused pose, holds heading while translating by
default (R3 toggles the hold; right-stick X overrides it). It keeps separate encoder totals for
forward/reverse and left/right strafe, then fits turn scale from pure clockwise/counterclockwise
turns using IMU yaw deltas across angle wraps. A mixed route is for validating the combined pose.
The input command and estimated pose are shown together. Encoders plus IMU still do not provide
independent x/y ground truth, so use tape marks to measure endpoint error.
Use Triangle to drive forward, X/Cross backward, Square to strafe left, Circle right, and right-stick
X to turn. Straight forward/reverse runs reduce left-side power by the adjustable `Left side trim`
factor (default 0.95); strafe and turning are unchanged. Hold Gamepad 1 `R1` with D-pad left/right to decrease or
increase that factor by 0.01 (`L3` held for 0.005); `Options+Triangle` resets it to 0.95. D-pad
up/down adjusts the drive power cap in 5% steps (`L3` held for 1%); `Share/Back` resets to 15%, and
`L1` temporarily caps power at 8%. The range is 5-100%; high power can cause wheel slip and spoil
distance readings. First verify all four Pedro-normalized encoder signs, then tune the left-side
factor at low power before measuring forward, strafe, and turn scales. Try forward and reverse,
left and right strafe, clockwise and counterclockwise turns, then a mixed diagonal/curved route. The
estimated turn scale is
reported as both inches/tick and ticks/inch; it is a suggested value to compare against the configured
scale, not an automatic edit to the source constant. Keep autonomous disabled until
those calibrations pass; retune on the official field. The user has accepted the current scales for
enabled field-pose tracking; verify signs and drift on the foam tile.

PedroPathing 3.0.2 is available through the Dairy Foundation Maven repository as
`com.pedropathing:revhub:3.0.2`, with the optional AutoTune package
`com.pedropathing:tuning:1.0.0`. This workspace remains on `com.pedropathing:ftc:2.1.2` for now;
the 3.x release has a new API and needs a deliberate migration. The autonomous shell remains
disabled and contains no movement path.
