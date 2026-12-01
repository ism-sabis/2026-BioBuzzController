# BioBuzz TeamCode

See [ROBOT_SYSTEM.md](ROBOT_SYSTEM.md) for the in-depth robot, software, calibration, and
commissioning reference.

## Official FTC rules and resources

Use [FTC Resources](https://ftc-resources.firstinspires.org/) to look up the current season's rules,
game manuals, and official competition resources. Check the applicable season and manual before
making rule-dependent robot changes.

## Hardware names

Create these exact names in the Robot Configuration: `frontLeft`, `frontRight`, `backLeft`,
`backRight`, `intake`, `turret`, `backboardSlide`, `launcher`, `rampLeft`, `rampRight`,
`launcherGate`, `hood`, `odometryLeft`, `odometryRight`, and `imu`. The eight motors are mapped as
`DcMotorEx`; `rampLeft` and `rampRight` are `CRServo` devices, and the gate and hood are positional
`Servo` devices. The odometry names are mapped
as digital inputs, but pod encoder counts are not decoded yet. The hood is mapped and can be jogged
in Tuning, but no startup position is stored until calibrated. If any required name is missing,
init stops with one error listing all of them. The Limelight is optional during bring-up; when
configured, name the Limelight 3A `limelight` to enable tag aiming.

See [ROBOT_SYSTEM.md](ROBOT_SYSTEM.md#recorded-hub-port-layout) for the stored hub, port, and
device-name layout. The optional odometry reader still expects pod encoders connected through motor
encoder ports, configured in
`RobotConfig.FORWARD_POD_MOTOR_NAME` / `STRAFE_POD_MOTOR_NAME`.

The controller assumes the slide is fully retracted and turret is at its known home angle the
first time an OpMode initializes after the app starts, and zeroes both encoders then. Later OpModes
keep that zero. To zero them again, put both at home and press Gamepad 1 `X` during TeleOp init.
The IMU orientation in `RobotHardware` matches the installed Hub: logo facing the robot's left,
USB facing up.

## Driver controls

The small badge beside an OpMode name in the Driver Station indicates which programming tool
created it. `OBJ` means OnBot Java; it does not change what the OpMode does.

Gamepad 1 sticks drive. Hold `RB` for slow mode. `Y` switches between field and robot centric
drive, and `Back` resets the field centric heading to the way the robot is facing. During init,
D-pad left selects Red and right selects Blue, D-pad down marks the ramp at its physical stow
reference, and `X` re-zeroes the slide and turret. Hold `Start` to override the Flower lockout.

Gamepad 2 `A`, `B`, `X`, and `Y` request one, two, three, and four balls. `LB` toggles Flower mode;
`RB` runs the calibrated timed ramp movement; timing must be set in `RobotConfig` first. Hold the
left stick button to enable manual control: the left stick moves the slide, right stick X directly
controls turret motor power, D-pad up/down jogs the ramp at low power, and D-pad right/left
opens/closes the gate. Manual turret power is capped at
`TURRET_MANUAL_MAX_POWER`; releasing manual control rebases automatic hold to the current angle.
Flower presets use the profiled angle controller; Limelight tracking uses capped direct power from
the camera's horizontal error. The gate opens only
while launcher speed is ready. Any manual mechanism input cancels queued
feeds. `Back` cancels feeding and switches the launcher off.

Flower activation is locked until the final 60 seconds of a 120-second TeleOp by default. Set
`RobotConfig.FLOWER_LOCKOUT_ENABLED` false to disable that lockout. Ramp movement is independent of
Flower mode.

When the Limelight 3A is configured, the turret starts by aiming at the alliance's scoring HIVE
tags. If field pose aiming is calibrated and enabled, crossing midfield switches it to the
audience HIVE tags; crossing back switches to scoring again. A fresh tag pose is combined with
drive encoder distance and IMU heading so the turret can keep pointing at the last observed target
until it reacquires a tag or switches HIVE groups. The field-pose mode stays off until its drive scale,
start-to-midfield distance, and camera-on-turret transform are calibrated in `RobotConfig` and
`PedroPathingConfig`. With that mode off, live `tx` aiming works as before and a lost tag holds the
current turret angle. Set the Red and Blue pipeline indexes to match the Limelight configuration.

## Build and deploy with ADB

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
to jog both ramps at up to 0.20 power; hold left trigger with right stick Y to jog the hood. Use
Back/Share to try one timed ramp movement after `RAMP_MOVE_SECONDS` has been calibrated. Hold Cross (FTC A) to spin
the launcher; hold Circle (FTC B) without R2 to test the gate at any RPM.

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
continuous ramp servos have no position feedback: jog from a known stow mark, measure the time for
the 48T gear to rotate 75 degrees, then store that duration and movement power in `RobotConfig`.
In `BioBuzz Tuning`, tap Options/Start while the mechanism is physically at stow to mark the
reference before timed tests.

`Pedro Localization Check` is a low-power manual mode for collecting drive-encoder deltas from the
foam tile. It starts at the local pose `(0, 0, 0)`, with raw tick-equivalent position units and
heading scale disabled until measured. It does not follow a path. Keep autonomous disabled until the
tile scale, wheel signs, robot geometry, and turn scale are calibrated; retune on the official field.

PedroPathing 3.0.2 is available through the Dairy Foundation Maven repository as
`com.pedropathing:revhub:3.0.2`, with the optional AutoTune package
`com.pedropathing:tuning:1.0.0`. This workspace remains on `com.pedropathing:ftc:2.1.2` for now;
the 3.x release has a new API and needs a deliberate migration. The autonomous shell remains
disabled and contains no movement path.
