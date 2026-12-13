# BioBuzz TeamCode

See [ROBOT_SYSTEM.md](ROBOT_SYSTEM.md) for the in-depth robot, software, calibration, and
commissioning reference.

## Official FTC rules and resources

Use [FTC Resources](https://ftc-resources.firstinspires.org/) to look up the current season's rules,
game manuals, and official competition resources. Check the applicable season and manual before
making rule-dependent robot changes.

## Hardware names

The TeleOp, Tuning, and Shot Tuning OpModes require these exact names in the Robot Configuration:
`frontLeft`, `frontRight`, `backLeft`, `backRight`, `intake`, `turretServo`, `turretAngle`,
`backboardSlide`, `shooterRight`, `shooterLeft`, `rampLeft`, `rampRight`,
`launcherGate`, `hood`, `odometryLeft`, `odometryRight`, and `imu`. The eight motors are mapped as
`DcMotorEx`; the ramp, gate, and hood are positional `Servo` devices. The odometry names are mapped
as digital inputs, but pod encoder counts are not decoded yet. The hood starts at
`RobotConfig.HOOD_POSITION` and can be adjusted in TeleOp or Tuning within the current 0.0-0.6
software range; check the linkage travel before relying on either endpoint. If any required name is
missing, init stops with one error listing all of them. The Limelight is optional during bring-up; when
configured, name the Limelight 3A `limelight` to enable tag aiming.

See [ROBOT_SYSTEM.md](ROBOT_SYSTEM.md#recorded-hub-port-layout) for the stored hub, port, and
device-name layout. The optional odometry reader still expects pod encoders connected through motor
encoder ports, configured in
`RobotConfig.FORWARD_POD_MOTOR_NAME` / `STRAFE_POD_MOTOR_NAME`.

### Axon turret calibration bring-up

For `Turret Feedback Calibration`, `BioBuzz TeleOp`, and `BioBuzz Tuning`, configure Control Hub
servo port 3 as a **CR Servo** named `turretServo`, and Control Hub analog input 0 as `turretAngle`.
The former turret motor port is now `shooterRight`; the former launcher motor port is `shooterLeft`.
Configure both as `DcMotorEx` devices using those exact names.

Hold Gamepad 1 `LB` for a negative jog or `RB` for a positive jog; releasing both stops the Axon.
The jog power starts at 0.10 and can be adjusted from 0.05 to 0.20 with D-pad up/down. D-pad
left/right sets the known-angle label (1 degree per tap, or 10 degrees while holding `Y`). Press
`X` while stopped to set the current position as zero, `A` to save a voltage sample at the current
angle label, and `B` to clear saved samples. The mode reports raw voltage and does not apply angle
conversion or automatic travel limits.

The Axon output shaft drives the intermediate 50T gear through a 3.2:1 speed-up, and that gear
drives the turret's 128T gear. This gives 0.8 Axon turns per turret turn, or 450 turret degrees per
Axon turn; the reported 390-degree travel spans about 0.87 Axon turns. TeleOp and Tuning unwrap the
analog voltage cycle and use the current position at OpMode init as zero. The feedback-voltage cycle
defaults to 3.3 V per Axon turn; BioBuzz Tuning exposes this value and both direction signs.

The controller assumes the slide is fully retracted the first time an OpMode initializes after the
app starts and zeroes its encoder. The turret's current angle is zeroed at each OpMode init. Press
Gamepad 1 `X` during TeleOp init to re-zero both references.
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
and relaunch Robot Controller. The script checks the device model before installing, restarts the
local ADB server once if Windows returns socket error 10013 with no devices attached, and uses a
temporary Driver Hub USB relay if direct access still fails. Stop the active OpMode on the Driver
Station before running it; installation proceeds without a Y confirmation. Use
`-ControlHubAddress host:port` if the Control Hub's ADB address differs from the default
`192.168.43.1:5555`; use `-DriverHubSerial` if multiple
Driver Hubs are connected. `-SkipBuild` installs an existing APK, and `-SkipLaunch` leaves Robot
Controller closed after installation.

For the paired QCat `lab` peer, use `.\deploy.ps1 -QCat`. It starts a temporary local forward
on port 15555 to `192.168.43.1:5555`, verifies the forwarded device is a Control Hub, then
builds and installs as usual. The peer's QCat server must already be running and allow access to
that address. The script uses the official v0.0.10 executable in `%LOCALAPPDATA%\Programs\qcat-v0.0.10`
and `.config\qcat` from the user profile, and stops its forward afterward. Use `-QCatPath`, `-QCatConfigDir`, `-QCatPeer`,
`-QCatLocalPort`, or `-ControlHubAddress` to override those defaults. Stop an existing forward
on the selected local port before using `-QCat`.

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

Use `BioBuzz Shot Tuning` to drive, adjust the hood, and collect shot data. Gamepad 1 sticks drive;
when chassis Limelight aiming is enabled, the robot turns from filtered `tx` and the turret stays at
its init zero; automatic turn pauses while the driver commands translation. Gamepad 2 D-pad up/down
adjusts the shooter RPM reference by 100 per press; right/left adjusts the hood by 0.005 per press.
Triangle/Y toggles the shooter wheels, left trigger runs intake, and right trigger runs outtake.
A/B/X queue one/two/three balls while the wheels are on; Back stops the shooter and intake. The
reference sets approximate open-loop power, not closed-loop RPM; use the measured RPM telemetry.
The gate stays open throughout Shot Tuning and closes when the OpMode stops. Turret bumper jog is
disabled during chassis aiming.
Telemetry shows each wheel's measured RPM and power, along with their difference,
plus aim status, turret angle/target/output, hood command, Limelight `ta` to six decimal places, filtered/raw
`tx`, the paired TA-to-hood-and-RPM estimate, each flywheel RPM, and the power sent to both motors.
`ShotCalibrationModel.java` stores paired `(ta, hood, RPM reference)` measurements;
Shot Tuning displays interpolated pairs for a visible tag and labels estimates outside the recorded
range as nearest endpoints. Estimates are telemetry-only; the RPM values are open-loop references,
not measured wheel speeds.

Run `Motor Test` first with the wheels off the ground to check each drive motor's direction.

Run `BioBuzz Tuning` with the slide retracted. The turret's current position becomes zero at init.
It uses Gamepad 1 only. D-pad up/down selects a setting and
left/right edits it; hold Square (FTC X) for fine steps or Triangle (FTC Y) for coarse steps. Hold RT
plus D-pad left/right to step the turret target; R2 plus D-pad up returns it to zero. R2 plus Circle
flips between targets 60 degrees inside the exact software limits: -150 and +120 degrees. The limits
remain -210 and +180 degrees.

Hold the left stick button while moving the left stick to jog the slide. Hold the right stick button
while moving right stick X to directly jog the turret CR servo. Hold LB or RB and move right stick Y
to set the ramp to level or stow; hold left trigger with right stick Y to jog the hood. Hold Cross
(FTC A) to run both shooter motors at the selected RPM; hold Circle (FTC B) without R2 to test the
gate at any RPM. Tuning reports each wheel's measured RPM and turret voltage, relative angle, and
multi-turn estimate. First use the low-speed direct jog and confirm the displayed angle follows the
physical turret direction before trying target steps or Limelight aiming.

The turret uses a profiled P controller (no I or D terms). Its aggressive starting profile is Kp
0.004, zero minimum-power kick, 0.35 automatic power cap, 360 degrees/second maximum velocity, 720
degrees/second-squared acceleration, and 1080 degrees/second-squared braking. Manual jog remains
capped at 0.15; Limelight tracking uses 0.04 power per degree, capped at 0.18. These values have
not been physically tuned; stop if it
overshoots, and record its peak angle,
measured speed, profile speed, and power request before changing another setting. D-pad
changes it by 10 per tap, Square fine mode by 1, and Triangle coarse mode by 100. Keep
`TURRET_MIN_POWER` at its conservative starting value and tune only after confirming the servo
deadband. Telemetry shows profile and measured
turret speed. Copy the displayed Java assignment into `RobotConfig`; tuner edits reset when the
Robot Controller app restarts. See
[`ROBOT_SYSTEM.md`](ROBOT_SYSTEM.md) for the full commissioning procedure.

The slide, Flower positions, launch RPM, and feed timing still need physical calibration. Confirm
the analog feedback voltage span and direction signs with the turret clear. The ramp uses five-turn
positional servos. For 115 degrees at the 48T gear, the 12T servo gear needs to rotate 460 degrees.
On the nominal 1800-degree range, the starting level command is about 0.256 for both servos. Init
commands both to stow position 0.0; the left servo's software reversal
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
X to turn. Straight forward/reverse runs reduce right-side power by the adjustable `Right side trim`
factor (default 0.95); strafe and turning are unchanged. Hold Gamepad 1 `R1` with D-pad left/right to decrease or
increase that factor by 0.01 (`L3` held for 0.005); `Options+Triangle` resets it to 0.95. D-pad
up/down adjusts the drive power cap in 5% steps (`L3` held for 1%); `Share/Back` resets to 15%, and
`L1` temporarily caps power at 8%. The range is 5-100%; high power can cause wheel slip and spoil
distance readings. First verify all four Pedro-normalized encoder signs, then tune the right-side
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
the 3.x release has a new API and needs a deliberate migration. Four visualizer parking paths are
preserved in `TeamCode/paths/visualizer` and translated into `BioBuzzParkingPaths.java` for Pedro
2.1.2. They are parking-only paths, not complete scoring routines. Four `Park - ...` autonomous
test OpModes run them using a shared follower, the accepted drive-encoder scales and motor directions,
and a 50% initial power cap. Pedro's default follower gains and dynamics are **untuned** for this
robot. Verify wheel directions and localization at low power, tune the follower, and check each
route in a clear area before competition. Driver Station Stop or Gamepad 1 Back stops the path; it
also stops after 28 seconds. These OpModes use wheel encoders for heading (not the IMU), reset the
drive encoders and do not run the shooter,
intake, or other mechanisms. Red Garden and Blue Loading use approximately 270 degrees as their
starting heading based on their first path's heading, even though the project start-point metadata
says 90; verify the physical starting orientation before using either path.
The autonomous follower reverses the wheel-derived heading sign after a Red Loading test showed
the displayed heading turning opposite the robot. This sign change is unverified on hardware and
does not change `Pedro Localization Check` or TeleOp localization.
The autonomous drivetrain also reverses Pedro's heading-correction output after the robot turned
away from its heading target; this does not invert its translation commands. Verify both turn
directions and straight/strafe movement during the first test.
