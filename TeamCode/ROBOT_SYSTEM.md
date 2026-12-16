# BioBuzz Robot System Reference

This document records the robot's current hardware contract, control behavior, calibration model,
and known gaps. It is intended to let future work start from the actual implementation rather than
reconstructing the assumptions from OpMode code.

The project targets FTC SDK 12.0.0. The control implementation lives in `TeamCode`; the four-wheel
drive is mecanum. Hardware measurements, motor models, most encoder ratios, servo PWM endpoints,
and the Limelight's field configuration have not yet been confirmed on the assembled robot. Values
called *starting estimates* below must be measured before relying on them near a mechanism limit.

## Robot overview

| Mechanism | Current role in the code | Main control concept |
| --- | --- | --- |
| Mecanum drive | Four independently driven wheels | Field centric or robot centric open-loop mixing, slow mode, stick deadband |
| Backboard slide | Disabled; its former motor port is now `intakeMain` | No slide control is active in the current hardware map |
| Turret | Axon MAX CR servo on servo port 3 with analog feedback on Control Hub input 0 | Unwrapped analog position with 3.2:1 servo-to-50T overdrive and 50T:128T output gearing; current position is zero at OpMode init |
| Shooter | `shooterRight` and `shooterLeft` motors | Open-loop power with cross-wheel RPM matching; max-power mode captures both wheels for feed readiness |
| Intake and gate | `intakeMain` feeds the first three rows; `intake` feeds the last row | Manual stage controls or both-motor feed pulses into the paired shooter wheels |
| Ramp | Two mirrored five-turn positional servos | Zero stow targets; paired level targets represent 115 degrees at the 48T gears |
| Hood | One servo | TeleOp and Tuning jog within the 0-to-0.6 software range |
| Odometry | Left and right pods configured as digital devices | Inputs are mapped; pod encoder counts are not decoded yet |
| IMU and optional Limelight | Heading and fiducial sensing | Yaw for field centric drive; default TeleOp uses goal-tag `tx` to turn the chassis while the turret stays at zero outside Flower |

The Flower mechanism is a coordinated slide and turret target. Flower mode does not own the ramp;
the ramp remains an independent mechanism.

## Source map

| File | Responsibility |
| --- | --- |
| [`RobotHardware.java`](src/main/java/org/firstinspires/ftc/teamcode/RobotHardware.java) | Device lookup, motor modes and directions, bulk reads, encoder zeroing, startup servo positions, and IMU orientation |
| [`RobotConfig.java`](src/main/java/org/firstinspires/ftc/teamcode/RobotConfig.java) | Shared calibration values and behavior switches |
| [`AllianceSelection.java`](src/main/java/org/firstinspires/ftc/teamcode/AllianceSelection.java) | Red/Blue preference persisted on the Control Hub for TeleOp and future autonomous |
| [`TODO.md`](../TODO.md) | Remaining physical calibration and validation tasks |
| [`BioBuzzTeleOp.java`](src/main/java/org/firstinspires/ftc/teamcode/BioBuzzTeleOp.java) | Driver inputs only: maps the gamepads onto the mechanism classes below |
| [`Drive.java`](src/main/java/org/firstinspires/ftc/teamcode/Drive.java), [`Slide.java`](src/main/java/org/firstinspires/ftc/teamcode/Slide.java), [`Turret.java`](src/main/java/org/firstinspires/ftc/teamcode/Turret.java), [`Shooter.java`](src/main/java/org/firstinspires/ftc/teamcode/Shooter.java), [`Ramp.java`](src/main/java/org/firstinspires/ftc/teamcode/Ramp.java) | One class per mechanism, shared by TeleOp, the tuner, and a future autonomous |
| [`MecanumMath.java`](src/main/java/org/firstinspires/ftc/teamcode/MecanumMath.java), [`TurretMath.java`](src/main/java/org/firstinspires/ftc/teamcode/TurretMath.java), [`FeedSequencer.java`](src/main/java/org/firstinspires/ftc/teamcode/FeedSequencer.java) | Pure logic with no hardware in it, covered by the unit tests in `src/test` |
| [`RobotTuning.java`](src/main/java/org/firstinspires/ftc/teamcode/RobotTuning.java) | Bring-up OpMode for live numeric changes and guarded mechanism movement |
| [`MotorTest.java`](src/main/java/org/firstinspires/ftc/teamcode/MotorTest.java) | Spins one drive wheel per button to check wiring and directions |
| [`EncoderCheck.java`](src/main/java/org/firstinspires/ftc/teamcode/EncoderCheck.java) | Displays all eight motor encoder counts and applies short, one-at-a-time test pulses |
| [`PedroLocalizationCheck.java`](src/main/java/org/firstinspires/ftc/teamcode/PedroLocalizationCheck.java) | Low-power manual drive-encoder calibration using PedroPathing |
| [`PedroPathingConfig.java`](src/main/java/org/firstinspires/ftc/teamcode/PedroPathingConfig.java) | Foam-tile origin and user-accepted encoder scales |
| [`PedroAutoShell.java`](src/main/java/org/firstinspires/ftc/teamcode/PedroAutoShell.java) | Disabled autonomous placeholder with no movement path |
| [`TeamCode/build.gradle`](build.gradle) | TeamCode module dependencies |

`RobotConfig` is the source of truth used by both TeleOp and the tuner. The tuner changes static
fields while the app process is running; changes are lost when the Robot Controller app restarts.
Copy useful values from the tuner's telemetry back into `RobotConfig.java` to keep them.

## Bring-up record

**2026-11-24 — Motor Test:** The observed result was clarified: with the original direction setup
and each wheel commanded forward, back left spun forward while front left, front right, and back
right spun backward. The workspace direction settings have been changed for those three motors
and the updated OnBotJava source built successfully. In the raised-wheel retest, the user reported
all four wheels spinning forward with their assigned controls. The drive direction check passes;
first floor driving should still begin at low power.

**2026-11-25 — Software build:** Uploaded the PedroPathing 2.1.2 libraries and updated
`RobotConfig`, `RobotTuning`, `Turret`, and `TurretMath`, plus the new Pedro localization check, to
OnBotJava. The Control Hub's **Build Everything** succeeded. Local `:TeamCode:testDebugUnitTest`
and `:TeamCode:assembleDebug` also passed. These checks verify compilation and unit tests; no new
mechanism or localization calibration values had been measured at this point.

**2026-11-25 — Turret first motion check:** With the tuner settings unchanged at their defaults,
the user reported that a small target moved the turret, but response was delayed, slightly jerky,
and appeared to speed up. The battery was reported at about 12 V; whether that was at rest or under
load is unknown, so voltage may have affected the response. The reported `Turret target / error`
row was `1.0 / 1.0`, so the encoder angle had not registered movement at that reading. At the current
537.7 ticks/revolution estimate, one degree is only about 1.5 ticks; the separate encoder tick count
still needs to be checked. No minimum-power threshold was measured. Repeat on a charged battery,
then validate settings at a realistic low voltage. Keep `TURRET_MIN_POWER` at `0.0` until encoder
feedback is confirmed to move toward the target.

The launcher gate was measured at `0.11` closed (blocks balls) and `0.38` open. The user confirmed
the hood range is `0.0` fully down to `1.0` maximum up; `1.0` is the requested startup position,
while the shooting angle remains uncalibrated. The ramp's servo mode and gear sizes were changed
later; its 75-degree output movement still needs timing calibration.

**2026-11-25 — Tuning and Android Studio deployment:** The telemetry separates turret target,
measured angle, error, encoder ticks, profile speed, and normalized power request. The tuner runs
from Gamepad 1 alone. `:TeamCode:assembleDebug` builds the Robot Controller APK, and ADB installs it
on the Control Hub; see [TeamCode README](README.md#build-and-deploy-with-adb) for the PowerShell
commands. The first switch from the stock FTC-signed app required a one-time uninstall because the
signatures differed. Later APKs using the same project key install with `adb install -r`. During the
first replacement on this robot, its SSID remained `20037-RC` and ADB stayed connected, so verify
the network after replacement instead of assuming its credentials reset. The project source is now
the Android Studio workspace; OnBotJava **Build Everything** is not part of this deployment path.

**2026-11-25 — Historical OnBotJava connection check:** The old OnBotJava page at `192.168.43.1:8080` reported **Robot Controller disconnected** and files read-only. That check applied to the previous OnBotJava workflow; the active project deployment path is the Android Studio APK installed through ADB, documented in `TeamCode/README.md`.

**2026-11-25 — Turret endpoint correction:** The user confirmed the software stops should match the
The user originally reported -210 degrees CCW and +90 degrees CW, then corrected the positive mechanical endpoint to +180 degrees.
Current workspace software limits use -210 and +180 degrees with no margin. The Hub readback confirmed the file saved.
The user confirmed no OpMode was running, then OnBotJava Build Everything succeeded in 6.8 seconds.
The angle-to-encoder scale still needs physical validation, because any scale or zero error moves the effective physical stop.

**2026-11-25 — Control Hub startup failure (post-reset recurrence diagnosed and fixed):** The
Robot Controller app reached **Initializing Robot** and failed before any OpMode was selected or
run. Logcat captured an uncaught `NoClassDefFoundError` in
`FetchAutocompleteJavaScript.parseClassForAutocomplete`. The Control Hub v1.0 runs Android 7.1.2/API
25; PedroPathing 2.1.2's Kotlin stdlib 2.1.20 external library included optional `kotlin.io.path`
methods that reference `java.nio.file.Path`, plus `kotlin.time.jdk8` conversions that reference
`java.time.Duration` and `java.time.Instant`. Those platform types are absent on API 25. OnBotJava
12 reflects external-library method signatures for `/java/js/editor/autocomplete`; the missing
types caused an uncaught exception that killed the Robot Controller process, after which RobotCore
reported `EMERGENCY STOP, unable to start robot`. The earlier partial filter removed only
`kotlin.io.path`, which is why the next captured exception named `java.time.Duration`. The separate
`META-INF.versions.9.module-info` class lookup was caught during startup and was not the fatal error.

The Hub now has an API 25-compatible Kotlin JAR and matching DEX. The filter removes
`kotlin/io/path/**`, `kotlin/time/jdk8/DurationConversionsJDK8Kt.class`,
`kotlin/time/jdk8/InstantConversionsJDK8Kt.class`, and `META-INF/versions/**`; the JAR manifest no
longer declares `Multi-Release`. The DEX was built for min API 25 and is DEX version 037. The active
files are `/sdcard/FIRST/ExternalLibraries/kotlin_stdlib_2_1_20.jar` and
`/sdcard/FIRST/ExternalLibraries/kotlin_stdlib_2_1_20_jar/dex/classes.dex`. A pre-fix copy is at
`/sdcard/FIRST/ExternalLibraries_backup_2026-11-25/before_api25_compat_fix/`; the original Maven
JAR and DEX are also preserved in the surrounding backup directory. Do not replace the active pair
with the unfiltered Kotlin 2.1.20 JAR.

After the replacement, RobotCore reported `running`; three consecutive requests to the autocomplete
endpoint returned HTTP 200, and the same Robot Controller process remained alive for at least 45
seconds without another fatal exception. No OpMode was selected or run during this repair. The
pre-reset crash log was not preserved, so this cause is confirmed for the post-reset recurrence and
consistent with, but cannot conclusively prove, the earlier loop. The `backboardSlides` name was
entered after the factory reset and is unrelated. The legacy `MarkII.java` file was not involved in
the captured fatal stack.

After a full Control Hub power cycle, ADB over Wi-Fi confirmed the filtered JAR and DEX were still
present. A new Robot Controller process loaded the hardware configuration, including `backboardSlide`,
`frontLeft`, `turret`, `launcherGate`, and `limelight`; `EventLoopManager` reached `RUNNING` and
RobotCore reported `running`. The current OpMode remained `$Stop$Robot$`, and the captured post-boot
log contained no `FATAL EXCEPTION` or `NoClassDefFoundError`. This confirms the fix survives the
power cycle that had triggered the startup loop. No OpMode was run and no motors were commanded.

**2026-11-25 — Startup positions and elevator direction:** The requested startup ramp targets are
now `0.0` for both servos; the launcher gate remains open through INIT and active start, and the
hood starts at `1.0` (maximum up). After the user reported that stick-up moved the backboard slide
down, `backboardSlide` was set to `REVERSE` so positive power and encoder counts should mean
extension. `RobotConfig.java`, `RobotHardware.java`, `Shooter.java`, and `RobotTuning.java` were
synced to OnBotJava and **Build Everything** succeeded. The reversed slide direction still needs a
short physical jog confirmation; no OpMode or mechanism was run after this build.

**2026-11-25 — Slide endpoint and turret encoder:** The user measured slide home at `0` ticks and
the raised endpoint at `1850` ticks, with a small clearance; `SLIDE_MAX_TICKS` is now set to `1850`.
The user also reported that turret encoder ticks remain unchanged while the turret moves. This
leaves turret angle and its software limits untrustworthy; do not tune or command automatic turret
targets until the encoder signal is restored and confirmed.

**2026-11-25 — Turret encoder restored and initial tuning:** The user reports the turret encoder is
working. A rough measurement was about `315` ticks over an estimated `90°`, but the user is unsure
of the angle accuracy. The CAD pulley sizes are 24 teeth on the drive pulley and 80 teeth around
the turret, giving `80 / 24 = 3.333` drive-pulley revolutions per turret revolution. Using the
existing `537.7` motor-tick/revolution estimate gives a trial CAD scale of `537.7 * 80 / 24 =
1792.3` ticks per turret revolution. This predicts about `448` ticks per turret quarter-turn; the
rough `315` reading would correspond to about `63°` at this scale. The user measured
`TURRET_MIN_POWER = 0.08` and selected `TURRET_KP = 0.0058`. Verify the CAD-derived scale with a
measured physical angle before relying on turret targets or limits; the turret's safe physical limits
also need verification.

**2026-11-25 -- Turret scale corrected:** The user measured a physical `90` degree turret move while
the prior `1792.3` ticks/revolution scale displayed `64` degrees. Correcting with
`oldScale * displayed / measured` gives `1792.3 * 64 / 90 = 1274.5` ticks per turret revolution.
This corresponds to about `319` ticks per `90` degrees and `3.54` ticks per degree. The earlier
CAD-derived scale is superseded. Recheck a small move from home and confirm direction before
expanding the turret test range.

`EncoderCheck` can be used after reseating the encoder leads with power off. It does not reset motor
encoders or move servos. It reports raw counts for the four drive motors, both intake motors, launcher, slide,
and turret, and gives only the selected motor a 0.18-power pulse for 0.20 seconds. The robot must be
supported with the drive wheels clear; keep the launcher, slide, turret, and intake paths clear.

The unit tests run on a laptop without a robot: in Android Studio, right-click
`TeamCode/src/test` and choose Run Tests, or run `./gradlew :TeamCode:testDebugUnitTest`.

## Recorded hub port layout

This is the robot configuration supplied for the assembled robot. Port numbers are hub port
numbers; configuration names preserve the reported camel case.

| Hub | Device port | Configuration name |
| --- | --- | --- |
| Expansion Hub | Motor 0 | `frontLeft` |
| Expansion Hub | Motor 1 | `backLeft` |
| Expansion Hub | Motor 2 | `intake` |
| Expansion Hub | Motor 3 | `launcher` |
| Expansion Hub | Servo 1 | `rampLeft` |
| Expansion Hub | Servo 5 | `launcherGate` |
| Expansion Hub | Digital 0 | `odometryLeft` |
| Control Hub | Motor 0 | `intakeMain` |
| Control Hub | Motor 1 | `turret` |
| Control Hub | Motor 2 | `backRight` |
| Control Hub | Motor 3 | `frontRight` |
| Control Hub | Servo 4 | `hood` |
| Control Hub | Servo 5 | `rampRight` |
| Control Hub | Digital 0 | `odometryRight` |
| Control Hub USB, top level | Ethernet Device | `limelight` (saved in `Mark III.xml`) |
| Control Hub | Built-in | `imu` |

The hub port layout is recorded in this repository; the Robot Controller app's active configuration
is stored on the robot and must use the same names and ports. `Mark III.xml` now has the top-level
USB-connected `EthernetDevice` saved as `limelight`, which lets `hardwareMap` find the Limelight 3A.
The camera remains optional while testing the other hardware. `hood` is mapped as a positional
`Servo`; its starting position is uncalibrated. The odometry devices are mapped as digital inputs,
but pod encoder counts are not decoded from them yet.

## Hardware contract

The drive motors, both intake motors, shooter motors, turret, gate, hood, IMU and odometry devices
are required by `RobotHardware` and must have the exact Robot Configuration name. The slide and
ramp motors/servos are conditional on their `RobotConfig` enable flags; the slide is disabled because
its former Control Hub Motor 0 port is now mapped as `intakeMain`. If a required device is absent or
has another device class, the OpMode stops at init with one error listing the missing names. The
Limelight 3A is optional until it is added to the Robot Configuration as `limelight`.

| Configuration name | SDK type | Startup setup | Current use |
| --- | --- | --- | --- |
| `frontLeft` | `DcMotorEx` | `RUN_WITHOUT_ENCODER` (forward direction) | Mecanum drive |
| `frontRight` | `DcMotorEx` | Direction reversed; `RUN_WITHOUT_ENCODER` | Mecanum drive |
| `backLeft` | `DcMotorEx` | Direction reversed; `RUN_WITHOUT_ENCODER` | Mecanum drive |
| `backRight` | `DcMotorEx` | Direction reversed; `RUN_WITHOUT_ENCODER` | Mecanum drive |
| `intakeMain` | `DcMotorEx` | `RUN_WITHOUT_ENCODER` | First three intake rows; Gamepad 1 triggers and both-motor feed controls |
| `intake` | `DcMotorEx` | `RUN_WITHOUT_ENCODER` | Last intake row; Gamepad 1 bumpers and both-motor feed controls |
| `turretServo` | `CRServo` | Control Hub servo port 3; starts stopped | Manual, profiled position, Flower, and Limelight turret rotation |
| `turretAngle` | `AnalogInput` | Control Hub analog input 0; zeroed relative to the current reading at OpMode init | Multi-turn turret angle feedback |
| `backboardSlide` | `DcMotorEx` | Only required when `BACKBOARD_ENABLED` is true | Disabled; the former motor port is now configured as `intakeMain` |
| `shooterRight` | `DcMotorEx` | `RUN_WITHOUT_ENCODER`, reversed direction; zero-power behavior `FLOAT` | Right flywheel power and RPM measurement |
| `shooterLeft` | `DcMotorEx` | `RUN_WITHOUT_ENCODER`, reversed direction; zero-power behavior `FLOAT` | Left flywheel power and RPM measurement |
| `rampLeft` | `Servo` | Reversed direction; positioned at `RAMP_LEFT_STOW` (`0.0`) during init | Left side of ramp |
| `rampRight` | `Servo` | Positioned at `RAMP_RIGHT_STOW` (`0.0`) during init | Right side of ramp |
| `launcherGate` | `Servo` | Starts at `GATE_OPEN` during INIT; TeleOp closes it at START | Ball gate |
| `hood` | `Servo` | Starts at `HOOD_POSITION` (`0.6`) during INIT; range is 0 to 0.6 | Hood mechanism |
| `odometryLeft` | `DigitalChannel` | Configured as `INPUT`; not decoded | Left odometry pod signal |
| `odometryRight` | `DigitalChannel` | Configured as `INPUT`; not decoded | Right odometry pod signal |
| `imu` | `IMU` | Logo faces robot left, USB faces up; yaw reset at TeleOp start | Field centric drive heading |
| `limelight` | `Limelight3A` | Optional; pipeline selected when mapped | Fiducial target angle for chassis or turret aiming |

**2026-11-30 — Flower ramp converted to continuous rotation:** The user changed both ramp devices
to continuous mode in Robot Configuration. At that time the gear sizes were recorded as 25T and
48T, and the target as 75 degrees. Those gear and servo-range assumptions were later corrected on
2026-12-02; use the updated values below. Continuous servos have no position feedback, so init only
stops them and cannot establish or hold a stow angle.

**2026-11-30 — Flower ramp returned to positional servos:** The requested ramp devices are
positional again, with both stow targets set to `0.0`. The initial 25T/300-degree calculation in
this note was superseded on 2026-12-02 after the user confirmed a 12T servo gear, 48T arm gear, and
300-degree positional-servo range. The corrected theoretical move and paired target are documented
below.

**2026-12-02 — Flower ramp gearing and range corrected:** The servo's 12T gear drives the arm's 48T
gear. For a 75-degree arm movement, the servo must rotate 300 degrees (`75 * 48 / 12`). The user
confirmed the positional servo's range is 300 degrees, so this consumes the full 0.0-to-1.0 command
range. A negative command such as `-1` is outside the positional-servo range and cannot add travel.
The left servo is software-reversed in `RobotHardware`, so both servos use the same logical target;
the reversal makes their physical rotation opposite. Do not complement the left/right target values
as well, or the left side's travel will be wrong.

**2026-12-02 — Flower macro and slide targets adjusted:** The user requested reducing both the
backboard slide maximum and Flower extension target from 1850 to 1840 ticks, and setting the Flower
turret target to +180 degrees from the turret encoder zero. The turret target matches the reported
positive mechanical limit; confirm it is zeroed at home before using the macro.

Drive motor directions are set from the raised-wheel Motor Test observation recorded above, and
the user confirmed all four wheels spun forward with their assigned controls after the correction.
The mechanism motors use the SDK's default `FORWARD` direction; confirm their signs before tuning
motion targets. The IMU mounting orientation must be changed in `RobotHardware.initialize()` if
the Hub is installed differently.

### Odometry pods

The reported Robot Configuration names the digital devices `odometryLeft` (Expansion Hub Digital
0) and `odometryRight` (Control Hub Digital 0). The code maps them as `DigitalChannel` inputs but
does not decode pod encoder counts from them. Its older optional odometry reader reads counts from
`DcMotorEx` encoder ports, using `FORWARD_POD_MOTOR_NAME` and `STRAFE_POD_MOTOR_NAME` in
`RobotConfig`; both settings are currently empty. The eight motors already fill every motor port on
the two hubs, so the digital-device wiring needs an encoder-reading implementation before `Motor
Test` or a localizer can consume pod counts.

### Bulk reads

`RobotHardware.initialize()` puts every hub in manual bulk-caching mode. Each OpMode calls
`robot.clearBulkCache()` once at the top of its loop, and every encoder position and velocity in
that loop then comes from a single hub read. Any new loop must make the same call or its encoder
values will never update.

### Startup reference assumption

The slide encoder is zeroed on the first OpMode init after the Robot Controller app starts; keep
the slide retracted then. The turret's analog reading is re-referenced to zero at each OpMode init,
matching the team's chosen startup convention. Press Gamepad 1 `X` during TeleOp init to re-zero the
slide and turret again. A feedback cycle is unwrapped while an OpMode runs, so it can track the full
390-degree travel (about 0.87 Axon turns) from that startup reference. Restarting an OpMode sets a
new zero at the turret's then-current position.

The current slide and turret limits are software checks. They do not detect a jam or protect against sensor failure, incorrect polarity, loose couplings, or inertia past the boundary. The slide has no programmed extension switch. User-reported turret mechanical travel and exact software bounds are -210 degrees counterclockwise and +180 degrees clockwise from the current-angle zero. Flip-test destinations stay 60 degrees inside those bounds at -150 and +120 degrees; verify feedback zero and scale before moving there.

## Driver controls

### Gamepad 1

| Input | Behavior |
| --- | --- |
| Left stick | Forward/back and strafe |
| Right stick X | Manual turn; if centered and translation sticks are neutral, Limelight turns the chassis when enabled |
| Hold `RB` | Run the older last-row intake inward; also slow mode (`DRIVE_SLOW_SCALE`, currently 40% speed) |
| Hold `LB` | Run the older last-row intake in reverse; also super slow mode at half the slow scale (currently 20%) |
| Hold `RT` past 50% | Run `intakeMain` (first three rows) inward |
| Hold `LT` past 50% | Run `intakeMain` in reverse |
| `Y` | Toggle field centric / robot centric; starts robot centric |
| `Back` | Reset field centric heading: the direction the robot faces now becomes field-forward |
| During init, `X` | Set the current turret angle to 0 degrees; slide re-zero is available only when a separate slide motor is installed and enabled |
| `Start` | Bypass Flower's time lockout while held, if that lock is enabled |

Field centric mode resets IMU yaw when TeleOp starts, making the direction the robot faces at
start the field-forward reference. TeleOp starts in robot centric mode; press `Y` to enable field
centric driving. Choose `BioBuzz TeleOp - Red` or `BioBuzz TeleOp - Blue`; the OpMode selects its
alliance's Limelight pipeline and saves the selected alliance in Control Hub app preferences,
so it persists across OpMode restarts, Robot Controller restarts, and normal power cycles. Future
autonomous OpModes should load it through `AllianceSelection.load(...)`. Alliance selection affects
the Limelight pipeline and which goal tag IDs are eligible for aiming; it does not rotate the drive
axes or change another robot coordinate frame. Clearing Robot Controller app data or uninstalling the app
clears the saved choice.

### Gamepad 2

| Input | Behavior |
| --- | --- |
| Hold `LT` | Select Layer 2 (trigger threshold 50%); release for Layer 1 |
| Layer 1: `A` / `B` / `X` | Feed 1 / 2 / 3 balls at the selected shooter RPM target; both intake motors run during feed pulses |
| Layer 1: hold `Y` | Run both shooter wheels; wait for both to reach RPM before feeding continuously |
| Layer 1: D-pad up/down | Flower off: run both intake motors inward/reverse; Flower on: select 2000/1000 RPM shooter target |
| Layer 1: D-pad right/left | Toggle Flower / toggle ramp |
| `LB` / `RB` in either layer | Manually turn turret counterclockwise / clockwise when chassis Limelight aiming is disabled |
| Layer 2: left stick Y | Manually extend/retract the slide |
| Layer 2: right stick Y | Adjust the hood servo within its software range |
| Layer 2: D-pad right/left | Open/close the gate (no RPM interlock) |
| Layer 2: D-pad up | Use current or last-seen TA for the hood and shooter, and open the gate; intake is separate |
| Layer 2: D-pad down | Run both at full power, then trim the faster wheel to match |
| `Back` in either layer | Cancel feed, close a TA-held gate, stop both intake motors and launcher, and block other Gamepad 2 actions |
| `Start` | Suppress A/B/X/Y feed requests while held |
| Right trigger | Unused |

Gamepad 1 triggers and bumpers can control their intake stages separately. Gamepad 2 A/B/X/Y feed
requests and active timed or continuous feeds take priority over all Gamepad 1 intake controls;
those controls do not interrupt feeding. Gamepad 2's manual intake D-pad also takes priority and
runs both motors. Holding both Gamepad 1 triggers stops `intakeMain`; holding both bumpers stops the
older intake. Gamepad 2 Back stops both motors regardless of Gamepad 1 input. The bumpers still
apply their drive speed limits while controlling the older intake.

In RPM-target mode, both wheels receive the selected target with a small feedback correction to
reduce measured-speed mismatch. A/B/X queue one, two, or three balls and wait for the selected
mode's readiness condition before opening the gate; Y uses the same condition for continuous feed.
Changing the target cancels a queued timed feed but leaves both wheels spinning. A/B/X/Y work in
Layer 1.
Gamepad 2 manual intake, slide, hood, turret, gate, Flower, or ramp commands cancel a timed feed
sequence but leave the shooter wheels spinning. While Y is held, it takes priority over manual
intake.
All Gamepad 1 intake controls are ignored while any Gamepad 2 timed or continuous feed is requested
or active; they never cancel a feed sequence. Gamepad 2 Back cancels feeding, closes a TA-held gate
(otherwise leaves it in place), and stops both intake motors and launcher. If it
interrupts Y, release Y before starting continuous feeding again. The last selected power preset
remains latched for later feeds. TeleOp displays both measured wheel RPMs, the selected target, and
readiness on the Driver Station.

Turret bumper control is capped by `TURRET_MANUAL_MAX_POWER` and blocked if it would push beyond the
analog-feedback soft limits; holding both bumpers commands zero power. Releasing the bumpers rebases
automatic hold to the current angle. Flower uses the profiled feedback controller. Outside Flower
and manual control, Limelight `tx` drives capped proportional CR-servo power; Limelight takes over
again after manual control ends. Releasing the slide stick rebases its target to the current position; the home
power-off band overrides position hold near zero extension.

## Runtime behavior

### Per-loop structure

`BioBuzzTeleOp` does not use blocking waits for mechanisms. After init it repeatedly:

1. Clears the bulk cache so every encoder is read fresh once.
2. Handles Flower and ramp toggles, mechanism controls, and turret targets.
3. Reads Limelight `tx`; chassis-aim mode holds the turret at zero outside Flower.
4. Updates mecanum drive powers, using Limelight turn unless Gamepad 1 is manually turning.
5. Updates both shooter wheels and advances the feed sequence.
6. Sends telemetry, including aim mode, turn command, and loop time.

Keep new work per-loop and bounded so drive, feed timing, and safety checks continue to update.

### Drive

The three stick inputs pass through a deadband (`STICK_DEADBAND`), are scaled by the slow-mode
factor, and are mixed as mecanum forward, strafe, and turn terms, then normalized if any wheel
would exceed unit power. Field centric mode rotates forward/strafe by IMU yaw; turn remains a
robot-relative command. Motors run open loop without encoder velocity regulation and brake at zero
power.

### Slide and Flower

The slide is measured in encoder ticks relative to its zero. `SLIDE_MAX_TICKS` limits every target
and manual outward motion. Turning Flower on sets the slide target to `SLIDE_FLOWER_TICKS` and the
turret target to `TURRET_FLOWER_DEGREES`; turning it off sets both targets to zero. Away from home,
a proportional power command drives toward the target and stops within `SLIDE_TOLERANCE_TICKS`. When
both slide position and target are within `SLIDE_HOME_POWER_OFF_TICKS` (100 ticks) of zero, the
controller outputs zero power instead of correcting the position, and the motor coasts. A manual
down command is also blocked in that home band; an upward command or target outside the band still
extends the slide. The motor uses `FLOAT` through lower travel, switches to `BRAKE` at
`SLIDE_BRAKE_ENGAGE_TICKS` (1500 ticks), and switches back below `SLIDE_BRAKE_RELEASE_TICKS`
(1450 ticks). TeleOp telemetry reports slide position, target, error, requested power, brake mode,
and whether home power-off is active; negative requested power means the controller is asking the
slide to retract toward its target.

Flower sets its targets once, when it is toggled. Manual adjustments made afterwards stay in place
rather than being pulled back to the Flower positions. Manual slide release rebases the target to
the release position; in the home band, the zero-power rule takes precedence over position hold.

Flower activation is currently unlocked throughout TeleOp because `FLOWER_LOCKOUT_ENABLED` is
false. If the switch is set true, Flower is also enabled while Gamepad 1 `Start` is held or when the
remaining time is at most `FLOWER_UNLOCK_REMAINING_SECONDS` (60 seconds by default in a 120-second
TeleOp). Turning Flower off is always allowed. Ramp state is independent.

### Turret and Limelight

The Axon output shaft spins the intermediate 50T gear 3.2 times per Axon turn, and that gear drives
the 128T turret gear. The combined ratio is 0.8 Axon turns per turret turn, so one Axon turn
represents 450 degrees at the turret and the reported 390-degree travel spans about 0.87 Axon turns.
The analog phase is unwrapped across its voltage cycle to measure relative movement from the
current-angle zero set at OpMode init. The voltage cycle defaults to
`TURRET_FEEDBACK_VOLTS_PER_AXON_REVOLUTION = 3.3`; confirm the sensor's actual cycle in Tuning.
Manual override sends CR-servo power directly, subject
to analog-feedback soft limits. Flower targets use an acceleration-limited position profile.
Limelight tracking instead sends direct CR-servo power proportional to the latest
tag `tx`, capped by `LIMELIGHT_DIRECT_MAX_POWER` and zeroed inside its angular deadband. This avoids
accumulating position targets from camera frames; the power sign follows the current angle-control
convention, and the gain can be negative if the turret turns away. Analog soft limits still block
power that would push past either bound.

The software limits match the reported travel from -210 degrees counterclockwise to +180 degrees
clockwise. A hold captures the analog-feedback angle and clamps any overshoot to the endpoint it crossed.
On tag loss, pose prediction selects the equivalent bearing inside the limits closest to the current
turret angle. Explicit position presets just past a limit still unwind one turn when that equivalent
fits. Power that would push farther past either limit is blocked. Wide flip-test targets stay
60 degrees inside at -150 and +120 degrees.

The Limelight is mounted on the turret. In the reversible chassis-aim experiment, the turret stays
at its OpMode-init zero outside Flower mode, and filtered Limelight `tx` turns the chassis only when
the Gamepad 1 translation sticks are neutral. Auto turn pauses during driver translation or manual
turn. A visible alliance tag is required; on tag loss, automatic turn stops. Gamepad 1 right stick X
overrides automatic turn. Set `LIMELIGHT_CHASSIS_AIM_ENABLED` to
`false` to restore turret-based tracking. In that mode, while not in Flower mode or manual turret
control, the OpMode inspects fiducials in the latest valid Limelight result. Tags in the full
alliance range are eligible (`RED_TAG_MIN_ID`-`RED_TAG_MAX_ID`, default 30-37;
`BLUE_TAG_MIN_ID`-`BLUE_TAG_MAX_ID`, default 38-45). Center tags are preferred, with the average
`tx` used when both tags on a sticker are visible; otherwise the largest-area eligible tag is used.
The selected horizontal angle (`tx`) is converted directly to motor power using
`LIMELIGHT_DIRECT_POWER_PER_DEGREE`, then limited by the configured power cap and turret limits.

BIOBUZZ has no single goal tag. Each HIVE CELL carries a sticker of four 3.25 in 36h11 tags:
RED SCORING 30-33, RED AUDIENCE 34-37, BLUE AUDIENCE 38-41, BLUE SCORING 42-45. Live turret
tracking accepts the full alliance range (Red 30-37 or Blue 38-45) so a stale HIVE estimate cannot
filter out a visible tag. It prioritizes the two center IDs within each four-tag sticker, aims at
their average `tx` when both are visible, and falls back to the largest visible alliance tag if no
center tag is detected. The tags move when the HIVE tips, so use them for aiming, not for robot
position. Set the tag size to 3.25 in in the Limelight's AprilTag pipeline. With turret-based aiming,
adjust `LIMELIGHT_DIRECT_POWER_PER_DEGREE` if the turret turns away. With chassis aiming, change
`LIMELIGHT_CHASSIS_TURN_DIRECTION` between `1` and `-1` if the robot turns away.

At TeleOp start, the pose label selects the alliance's scoring HIVE. Pose-based switching can change
that label to the audience HIVE after the robot crosses the midfield line, then back to scoring
after it returns across a hysteresis band; live vision tracking continues to accept the full
alliance range regardless of this label. This local field pose uses the robot's TeleOp start position as
`(0, 0)`, with +X pointing where the robot faced at start and +Y to its right. Start facing toward
midfield for the one-dimensional crossing check to match the field. This pose-based turret dropout
prediction applies only when chassis Limelight aiming is disabled.

If a visible tag cannot provide a usable camera-space position, TeleOp remembers the turret angle
and IMU heading instead. On tag loss it counter-rotates for heading changes, but cannot compensate
for robot translation. The Limelight diagnostic reports `predicting from heading only` for this
fallback. Prediction uses its own power cap and the vision minimum while respecting turret limits.
Prediction responds directly to turret position error; live tag tracking keeps its separate tuning.

`FIELD_AIM_ENABLED` is currently true. It activates when the Pedro forward and strafe encoder scales
are marked calibrated and `LIMELIGHT_CAMERA_TRANSFORM_CALIBRATED` is true. A positive
`FIELD_MIDPOINT_FROM_START_INCHES` also enables scoring/audience HIVE switching; the current value is
72 inches. The code combines drive encoder translation, IMU heading, and Limelight camera-space tag
position (including camera-pitch compensation) to remember a seen tag in local field coordinates.
On a dropout it points the turret toward that stored point using the turret's position controller
until it reacquires a tag or switches HIVE groups. The stored point updates while the tag remains
visible, which lets it follow a HIVE CELL as it tips. HIVE IDs do not provide robot localization;
encoder drift can accumulate during a long dropout, so this prediction is only for short gaps.

The user has accepted the forward, strafe, and turn scales, and `DRIVE_SCALE_CALIBRATED` is true.
The camera center offset comes from the current V4 Assembly CAD with the turret mapped back to
encoder zero. The center of the Limelight's front glass plane is 71.602 mm behind the turret gear
axis (−2.819 inches forward offset), has zero lateral offset, and is 65.771 mm above the gear axis.
The code keeps the configured 180-degree yaw and 90-degree upward pitch. The field projection uses
the horizontal offset; the start-to-midfield distance is set to 72 inches.
Verify local pose signs and drift on the foam tile while using the feature. On a dropout without a valid,
recent field target, the turret holds its current angle. With field aiming disabled, Limelight
tracking remains direct power from `tx`, and a missing tag holds the current angle.

The Red and Blue pipeline settings both default to index `0`; set them to match the Limelight before
using alliance selection.

Flower mode takes priority over chassis aiming. With the experiment enabled, the turret moves only
to the Flower target and returns to home when Flower is switched off. When chassis aiming is
disabled, the earlier turret-based Limelight and Flower behavior is restored.

### Ramp and gate

Both ramp devices are five-turn positional servos, using a nominal 1800-degree command range. Each
12T servo gear drives a 48T arm gear, so the arm moves one quarter as far as the servo shaft and in
the opposite direction. A 115-degree arm movement needs 460 degrees of servo-shaft rotation. The
theoretical logical level target is therefore `460 / 1800 = 0.256` from a zero stow command on both
sides. The left servo is software-reversed, which supplies the opposite physical rotation; do not
complement its position target. Init commands both to stow (`0.0`). Index each horn so the ramp
sides align at those zero commands. Verify the nominal five-turn range, direction, and clearance at
low command, and stop before binding. Tune the endpoint in `BioBuzz Tuning` if the measured servo
range or linkage differs from this estimate; do not command beyond `1.0`.

The gate starts at `GATE_OPEN` (`0.38`) during INIT. TeleOp closes it at START; it uses
`GATE_CLOSED` (`0.11`) when closed and after
the OpMode stops. TeleOp layer 2 opens and closes it directly with D-pad right/left, without an RPM
interlock. In `BioBuzz Tuning`, Circle manually opens the gate for position testing; releasing it
returns the gate to the closed target. No gate position sensor is mapped.

### Shooter and feed sequence

Gamepad 2 layer 2 D-pad down selects max-power mode. Both wheels run at full power during a two-second
capture. The code averages each wheel's RPM during the second half to establish a readiness reference
at 90% of the slower captured speed. After capture, the slower wheel stays at full power and the
faster wheel is trimmed by up to five percent. Other presets use the selected RPM divided by the
6000 RPM reference as approximate motor power, with the same faster-wheel trim. The motors do not
independently regulate RPM. Telemetry reports measured RPM and power for each wheel, plus the
right-minus-left difference and which wheel was slower in
the capture. During capture, telemetry marks the mode as measuring. Feed readiness uses both
measured RPMs, the selected reference, and the RPM match band. LT + D-pad up applies the
paired TA-based hood and shooter recommendation from the current or last valid alliance tag and
opens the gate without running the intake. Gamepad 1 vibrates when the gate is commanded open,
regardless of wheel speed. If no tag has been seen this
OpMode the settings stay unchanged. Outside the measured TA range it uses the nearest endpoint. A
successful TA selection holds the gate open until Gamepad 2 Back stops the shooter and closes it.
target. The selected mode stays latched for later feeds; Back stops both motors. Both motors are
configured reversed; the right motor direction was changed after
the user reported its wheel spun the wrong way. Verify the physical wheels spin in opposite
directions during a low-speed check before feeding.

A/B/X start a timed feed sequence at the selected mode. Y feeds continuously at the selected mode.
Both RPM-target and max-power modes require both wheels to reach the ready fraction and match band
before feeding. Changing target cancels any queued feed.

| Feed state | Action |
| --- | --- |
| `IDLE` | No ball is being fed; gate is normally closed and intake stopped |
| `WAIT_READY` | Wait until both measured wheel RPMs are ready and sufficiently matched |
| `OPEN` | Open the gate and run both intake motors for `FEED_OPEN_SECONDS` |
| `GAP` | Close gate, stop both intake motors, and wait `FEED_GAP_SECONDS` before the next ball |

The full open pulse runs and counts as one ball. After the configured gap, the next ball waits for
both shooter wheels to satisfy the selected mode's readiness rule again. Manual intake, slide, hood,
turret, gate, Flower, or ramp inputs cancel the
remaining timed feed sequence but leave the shooter wheels spinning. Releasing Y stops continuous
feeding and closes the gate. Gamepad 2 Back cancels feeding, closes a TA-held gate otherwise leaves it in place, stops both
intake motors, and cuts power to both shooter wheels.

### `BioBuzz Shot Tuning`

This dedicated OpMode combines driving, hood adjustment, live aiming, manual intake, and feeding.
Gamepad 1 sticks drive; Y toggles field-centric mode and Back resets drive heading. Gamepad 2
D-pad up/down adjusts the RPM reference by 100, and right/left adjusts hood command by `0.005`.
Left trigger runs both intake motors inward and right trigger runs both in reverse; bumpers provide manual turret control.
Y toggles shooter wheels, and A/B/X feed one/two/three balls while spinning; Back stops the
shooter and intake. The gate stays open during Shot Tuning and closes when the OpMode stops. The
RPM reference maps to open-loop power, so actual RPM may differ. Telemetry
reports hood position and selected Limelight target area (`ta`) to six decimal
places, filtered and raw `tx`, each measured shooter RPM and power, and their
right-minus-left difference.

`BioBuzz Tuning` uses the same open-loop power and wheel matching and displays each measured RPM. RPM is
estimated as `abs(getVelocity()) * 60 /
(LAUNCHER_TICKS_PER_REVOLUTION * LAUNCHER_GEAR_RATIO)`. `LAUNCHER_TICKS_PER_REVOLUTION` is the bare
motor encoder count per revolution. `LAUNCHER_READY_RPM_FRACTION` gates both timed and continuous
TeleOp feeding.

## Calibration reference

The tunable values are public static fields in [`RobotConfig.java`](src/main/java/org/firstinspires/ftc/teamcode/RobotConfig.java).
Units and code use are summarized here. The initial number is the checked-in starting point, not a
claim about the final robot.

| Setting | Initial value | Units / meaning |
| --- | ---: | --- |
| `STICK_DEADBAND` | `0.05` | Stick movement below this is ignored |
| `DRIVE_SLOW_SCALE` | `0.40` | Drive speed multiplier in slow mode |
| `FORWARD_POD_MOTOR_NAME`, `STRAFE_POD_MOTOR_NAME` | `""`, `""` | Motor encoder ports used by the existing optional pod reader; empty = disabled |
| `SLIDE_MAX_TICKS` | `1840` | Maximum slide extension from zero |
| `SLIDE_FLOWER_TICKS` | `1840` | Slide target in Flower mode; verify clearance at the measured maximum |
| `SLIDE_KP` | `0.0030` | Slide power per encoder tick of position error |
| `SLIDE_MAX_POWER` | `0.65` | Automatic slide power cap |
| `SLIDE_MANUAL_POWER` | `0.45` | Manual slide power scale |
| `SLIDE_TOLERANCE_TICKS` | `8` | Error below which the slide stops driving |
| `SLIDE_HOME_POWER_OFF_TICKS` | `100` | Home band with position corrections disabled and `FLOAT` braking |
| `SLIDE_BRAKE_ENGAGE_TICKS` | `1500` | Slide position where zero-power brake engages |
| `SLIDE_BRAKE_RELEASE_TICKS` | `1450` | Position below which the brake returns to `FLOAT` |
| `TURRET_INTERMEDIATE_GEAR_TEETH`, `TURRET_OUTPUT_GEAR_TEETH` | `50`, `128` | Known intermediate and output gears |
| `TURRET_SERVO_TO_INTERMEDIATE_GEAR_SPEED_RATIO` | `3.2` | Intermediate gear speed relative to Axon output shaft |
| `TURRET_AXON_TURNS_PER_TURRET_TURN` | `0.8` | Combined 3.2:1 overdrive and 50T:128T output gearing |
| `TURRET_FEEDBACK_VOLTS_PER_AXON_REVOLUTION` | `3.3` | Voltage span for one analog feedback cycle; verify in Tuning |
| `TURRET_FEEDBACK_DIRECTION` | `-1` | Converts increasing feedback phase to turret angle sign |
| `TURRET_SERVO_COMMAND_DIRECTION` | `-1` | Converts logical turret direction to CR-servo output sign |
| `TURRET_PHYSICAL_MIN_DEGREES`, `TURRET_PHYSICAL_MAX_DEGREES` | `-210`, `180` | Reported travel from home; negative is counterclockwise |
| `TURRET_LIMIT_MARGIN_DEGREES` | `0` | No software margin inside the reported endpoints |
| `TURRET_MIN_DEGREES`, `TURRET_MAX_DEGREES` | `-210`, `180` | Software limits match the reported CCW/CW endpoints exactly |
| `TURRET_FLOWER_DEGREES` | `180` | Flower target relative to the current-angle zero set at OpMode init |
| `FLOWER_SHOOTER_UP_RPM`, `FLOWER_SHOOTER_DOWN_RPM` | `2000`, `1000` | Gamepad 2 D-pad shooter targets while Flower mode is active |
| `TURRET_KP` | `0.004` | Aggressive starting P gain for the low-friction turret; controller has no I/D terms |
| `TURRET_MIN_POWER` | `0.0` | No minimum-power kick; small corrections can use proportionally small output |
| `TURRET_MAX_POWER` | `0.35` | Starting output cap for profiled turret moves |
| `TURRET_TOLERANCE_DEGREES` | `0.5` | Error below which the turret stops driving |
| `TURRET_HOME_HOLD_KP` | `0.020` | Gentle active correction near the home target |
| `TURRET_HOME_HOLD_DEADBAND_DEGREES` | `0.2` | Home-only deadband for small feedback noise |
| `TURRET_HOME_HOLD_RANGE_DEGREES` | `6.0` | Range where home hold bypasses the general stall cutoff |
| `TURRET_HOME_HOLD_MAX_POWER` | `0.10` | Power cap for home corrections |
| `TURRET_TEST_STEP_DEGREES` | `1.0` | Relative target step for the tuning OpMode |
| `TURRET_TEST_FLIP_DEGREES` | `210.0` | R2+Circle flip amplitude; large enough to reach the 60-degree-inset test targets |
| `TURRET_TEST_LIMIT_MARGIN_DEGREES` | `60.0` | Test-target inset from each software limit; software limits remain unchanged |
| `TURRET_PROFILE_MAX_VELOCITY_DEG_PER_SEC` | `360` | Aggressive reference speed for CR-servo position moves |
| `TURRET_PROFILE_ACCEL_DEG_PER_SEC_SQ` | `720` | Aggressive acceleration limit while speeding up |
| `TURRET_PROFILE_BRAKE_ACCEL_DEG_PER_SEC_SQ` | `1080` | High deceleration limit for later, sharper braking |
| `TURRET_MANUAL_MAX_POWER` | `0.15` | Direct manual turret joystick power cap |
| `LIMELIGHT_DIRECT_POWER_PER_DEGREE` | `-0.014` | Direct turret correction per degree of `tx`; negative matches the observed direction |
| `LIMELIGHT_DIRECT_MAX_POWER` | `0.10` | Cap for vision-driven turret CR-servo power |
| `LIMELIGHT_DIRECT_MIN_POWER` | `0.06` | Minimum command outside the deadband to overcome the CR-servo dead zone |
| `LIMELIGHT_DIRECT_DEADBAND_DEGREES` | `1.5` | Vision error inside which the turret stops driving |
| `LIMELIGHT_TX_FILTER_ALPHA` | `0.30` | Same-target `tx` blend; lower values filter more jitter but add lag |
| `LIMELIGHT_CENTER_TX_FILTER_ALPHA` | `0.25` | `tx` blend while aiming at center tags; lower filters more jitter but adds lag |
| `LIMELIGHT_CENTER_PAIR_MEMORY_SECONDS` | `1.0` | Use recent pair spacing to estimate the midpoint when one center tag drops out |
| `LIMELIGHT_CHASSIS_AIM_ENABLED` | `false` | Experimental mode: robot turns to Limelight while turret stays at init zero except in Flower |
| `LIMELIGHT_CHASSIS_TURN_DIRECTION` | `-1.0` | Reversed after the robot turned away from a positive-`tx` target |
| `LIMELIGHT_CHASSIS_TURN_PER_DEGREE` | `0.020` | Chassis-turn power per degree of filtered `tx` |
| `LIMELIGHT_CHASSIS_TURN_MAX_POWER` | `0.25` | Maximum chassis rotation power from Limelight |
| `LIMELIGHT_CHASSIS_TURN_MIN_POWER` | `0.07` | Minimum turn command outside the chassis aim deadband |
| `LIMELIGHT_CHASSIS_TURN_DEADBAND_DEGREES` | `1.5` | Camera error where automatic chassis rotation stops |
| `LIMELIGHT_MAX_STALENESS_MS` | `250` | Camera frames older than this are ignored |
| `RED_TAG_MIN_ID`, `RED_TAG_MAX_ID` | `30`, `37` | AprilTag IDs the turret aims at on Red |
| `BLUE_TAG_MIN_ID`, `BLUE_TAG_MAX_ID` | `38`, `45` | AprilTag IDs the turret aims at on Blue |
| `FIELD_AIM_ENABLED` | `true` | Enables encoder/IMU pose prediction and midpoint HIVE switching |
| `FIELD_MIDPOINT_FROM_START_INCHES` | `72` | Start-pose distance to midfield |
| `HIVE_SWITCH_HYSTERESIS_INCHES` | `8` | Buffer around midfield to avoid rapid HIVE switching |
| `LIMELIGHT_CAMERA_TRANSFORM_CALIBRATED` | `true` | CAD geometry and turret-zero orientation are mapped to robot axes |
| `LIMELIGHT_CAMERA_FORWARD_OFFSET_INCHES` | `-2.819` | Current V4 Assembly glass-center offset at encoder zero; negative means behind the turret axis |
| `LIMELIGHT_CAMERA_RIGHT_OFFSET_INCHES` | `0.0` | Glass-center offset at encoder zero; positive is robot-right |
| `LIMELIGHT_CAMERA_YAW_OFFSET_DEGREES` | `180` | Camera faces backward at turret encoder zero |
| `LIMELIGHT_CAMERA_PITCH_UP_DEGREES` | `90` | Camera optical-axis pitch above horizontal; field-pose projection compensates for pitch |
| `FIELD_AIM_MAX_DROPOUT_SECONDS` | `0` | Optional prediction timeout; zero means keep predicting until reacquisition or HIVE switch |
| `RED_LIMELIGHT_PIPELINE`, `BLUE_LIMELIGHT_PIPELINE` | `0`, `0` | Limelight pipeline indexes |
| `RAMP_DRIVE_GEAR_TEETH`, `RAMP_DRIVEN_GEAR_TEETH` | `12`, `48` | Gear tooth counts; output rotates opposite the input |
| `RAMP_TARGET_OUTPUT_DEGREES` | `115` | Requested movement of the 48T ramp gear |
| `RAMP_SERVO_RANGE_DEGREES` | `1800` | Nominal full travel of each five-turn positional servo |
| `RAMP_LEFT_STOW`, `RAMP_RIGHT_STOW` | `0.0`, `0.0` | Both init/stow commands |
| `RAMP_LEFT_LEVEL`, `RAMP_RIGHT_LEVEL` | `0.256`, `0.256` | Starting paired targets for the 115-degree output move |
| `GATE_CLOSED`, `GATE_OPEN` | `0.11`, `0.38` | Measured gate endpoints |
| `HOOD_MIN_POSITION`, `HOOD_MAX_POSITION` | `0.0`, `0.6` | Current hood servo software limits |
| `HOOD_POSITION` | `0.6` | Hood startup target |
| `HOOD_MANUAL_RATE_PER_LOOP` | `0.012` | Full-stick hood target change per loop in TeleOp and Tuning; twice the preceding rate |
| `LAUNCHER_TICKS_PER_REVOLUTION` | `28` | Launcher encoder ticks per bare motor-shaft revolution |
| `LAUNCHER_GEAR_RATIO` | `1.0` | Launcher gearbox ratio; `1.0` = RPM values are motor-shaft RPM |
| `LAUNCHER_TARGET_RPM` | `6000` | RPM-to-power reference used to convert shooter presets into power |
| `LAUNCHER_READY_RPM_FRACTION` | `0.98` | Both measured wheel speeds must reach this fraction before feeding |
| `LAUNCHER_SYNC_KP` | `0.5` | Cross-coupling gain to reduce left/right measured RPM mismatch |
| `LAUNCHER_SYNC_MAX_CORRECTION_FRACTION` | `0.05` | Maximum faster-wheel power trim as a fraction of base power |
| `LAUNCHER_MAX_POWER_CAPTURE_SECONDS` | `2.0` | Full-power measurement period for both wheels; their speeds are averaged during the second half |
| `LAUNCHER_MAX_POWER_TARGET_FRACTION` | `0.90` | Readiness reference as a fraction of the slower wheel's captured RPM |
| `LAUNCHER_CUSTOM_PIDF`, `LAUNCHER_P/I/D/F` | `false`, `10/3/0/0` | Velocity PIDF settings, inactive while motors run without encoder control |
| `FEED_OPEN_SECONDS`, `FEED_GAP_SECONDS` | `0.22`, `0.16` | Gate/intake pulse and between-ball delay |
| `INTAKE_POWER` | `0.80` | Manual intake power and power for both motors during each feed pulse |
| `FLOWER_LOCKOUT_ENABLED` | `false` | Flower is unlocked for the full TeleOp; set true to restore the time restriction |
| `TELEOP_DURATION_SECONDS` | `120` | Match time basis for lockout calculation |
| `FLOWER_UNLOCK_REMAINING_SECONDS` | `60` | Remaining-time threshold for Flower |

`RobotTuning` can adjust slide limits/gain, turret feedback-voltage span and direction signs,
asymmetric turret limits, position
gain, minimum and maximum power, profile velocity, acceleration and braking, flip angle, tolerance,
test step, Flower target, Limelight power gain/cap/deadband, ramp level pair and gate endpoints,
launcher ratio/target/ready fraction, and feed open/gap timings. Both the measured wheel RPMs and
turret feedback voltage, angle, and multi-turn count are displayed. Tuner values are session-only;
copy displayed assignments back to the config file. Use a low-speed manual turret jog to confirm
that angle sign, direction, and feedback voltage cycle are correct before testing automatic targets.

### `BioBuzz Tuning` controls (Gamepad 1 only)

Gamepad 2 is not used by this OpMode. The right-trigger plus D-pad chord separates turret target
testing from the D-pad controls for selecting and changing settings.

| Action | Gamepad 1 control |
| --- | --- |
| Select setting | D-pad up/down |
| Change selected setting | D-pad left/right |
| Choose fine or coarse adjustment | Hold `X` for 0.1x; hold `Y` for 10x; otherwise 1x |
| Step turret target | Hold right trigger and tap D-pad left/right |
| Flip between two test angles | Hold right trigger and tap Circle; default targets are 60 degrees inside the limits (`-150` and `+120`) |
| Return turret target to zero | Hold right trigger and tap D-pad up |
| Jog slide | Press and hold the left stick down while moving the left stick |
| Directly power turret | Press and hold the right stick down while moving right stick X |
| Jog ramp target | Hold `LB` or `RB`; move right stick down toward level or up toward stow |
| Jog hood | Hold left trigger and move right stick Y; 0 is down and 1 is up |
| Spin launcher | Hold `A`; releasing it stops drive power and the wheel coasts |
| Test gate open | Hold `B` without right trigger; tuning opens it at any RPM, release to close |

On the PS5-style controller used here, Cross maps to FTC `A`, Circle to `B`, Square to `X`, and
Triangle to `Y`; `R2` is the right trigger.

For `TURRET_MIN_POWER`, a normal D-pad increment is 0.01, `X` makes it 0.001, and `Y` makes it
0.1. Use `X` for fine changes. `RobotTuning` re-zeroes the slide and turret every time it starts,
so place both at their home positions before selecting it. Values changed in the tuner are live only
until the Robot Controller app restarts; copy the displayed `RobotConfig` assignment into the source
to store a calibration. With right trigger held, Circle is the turret flip command and does not
open the gate.

For ramp calibration, clear the mechanism and remove game pieces. Init moves both positional servos
to their zero stow commands. Mechanically index the horns so the ramp sides align there. In Tuning,
hold LB/RB and move right-stick Y down toward level or up toward stow; adjust `RAMP_LEVEL_PAIR`
with D-pad left/right (0.01 per tap; Square fine mode gives 0.001). The left and right commands
remain equal in software; the left servo's configured `REVERSE` direction handles the mirrored
physical rotation. For the 12T:48T gears and 300-degree servo range, begin at 1.0 on each side,
then verify the arm moves 75 degrees without binding. This is the servo's full-range endpoint, so
inspect the linkage closely and stop if it contacts a hard stop early. Copy the displayed pair into
`RobotConfig.java`.

For `TURRET_PROFILE_BRAKE_ACCEL_DEG_PER_SEC_SQ`, a normal D-pad tap changes it by `10`, `X` changes
it by `1`, and `Y` by `100`. Lower values make the profile begin braking earlier while preserving
the separate speed-up acceleration and maximum velocity.

## Tuning and commissioning sequence

1. **Prepare the robot.** Charge the battery, stop every OpMode, and check that no one is near the
   wheels, launcher, slide, turret, or servo linkages. Support the robot before running any drive
   motor test. Use no game piece for the first launcher check.
2. **Check configuration.** Confirm all required hardware names and SDK device classes above.
   Compare them with the recorded hub port layout, then confirm the IMU orientation, motor wiring,
   servo ports, and Limelight connection. The camera may be absent during mechanical bring-up.
3. **Build and deploy.** Stop the OpMode, connect to the Control Hub over USB or Wi-Fi ADB, then
   follow the PowerShell build and install commands in [TeamCode README](README.md#build-and-deploy-with-adb).
   The first install over the stock FTC-signed app needs a one-time uninstall if Android reports a
   signing conflict; preserve the project signing key so later installs use `adb install -r`.
   Confirm the Robot Controller app starts and the Driver Station reconnects after installation.
4. **Establish references.** With power removed or mechanisms safely supported, place the slide at
   full retraction and turret at the defined home angle before the first init after the app
   starts. `BioBuzz Tuning` re-zeroes them on each start, so do this every time before selecting
   the OpMode. Check that both encoder readings are zero before moving either mechanism.
5. **Check drive polarity.** The raised-wheel `Motor Test` now passes for all four wheels. Still
   check each stick direction and field centric mode at low power before normal floor driving.
6. **Check servo starting positions.** The hood starts at `0.6` and remains adjustable from `0.0`
   to `0.6`. The ramps move to their zero stow
   targets at init. Index their
   horns so both sides align at zero, then verify the paired level target moves the 48T gears by
   115 degrees without binding.
7. **Measure slide travel.** Hold the left stick button and use the left stick at low manual power.
   Check that extension increases the encoder count. The maximum and Flower target are both set to
   1840 ticks; verify the mechanism reaches that point with clearance and returns home
   before relying on the Flower preset.
8. **Verify turret feedback scale and response.** The 3.2:1 overdrive before the 50T gear and the
   50T:128T output gearing predict 0.8 Axon output-shaft turns per turret revolution, or 450 turret
   degrees per Axon turn. The reported 390-degree travel spans about 0.87 Axon turns. Keep the
   mechanism clear and use `Turret Feedback Calibration` at low jog power to confirm voltage-cycle
   span and direction; that mode has no automatic travel limits. In `BioBuzz Tuning`, first confirm
   the displayed angle follows a small manual move in the expected direction. Only then test small
   target steps inside the -210/+180 degree limits. The current aggressive P-profile guess is Kp
   `0.004`, no minimum-power kick, a `0.35` automatic power cap, 360 degrees/second maximum
   velocity, 720 degrees/second-squared acceleration, and 1080 degrees/second-squared braking.
   Manual power is capped at `0.15`; current Limelight power uses gain `-0.015`, cap `0.08`,
   minimum output `0.05`, and a `1.5` degree deadband to move through the CR-servo dead zone
   without restoring the previous maximum output.

   If it overshoots, capture peak angle, measured speed, profile speed, and power request before
   changing another setting. Copy the displayed assignment into `RobotConfig.java` after validating
   both directions.
 9. **Tune shooter speed matching and feed timing.** With the wheels clear, run BioBuzz Tuning and
    verify both RPM readings increase while the physical wheels spin in opposite directions. In
    TeleOp, layer-two D-pad down captures both full-power RPMs, then trims the faster wheel; confirm
    the two RPMs stay close. Layer-two D-pad up selects the visible tag's TA preset. Use BioBuzz
    Shot Tuning with a single game piece to tune `FEED_OPEN_SECONDS` and `FEED_GAP_SECONDS`; feeding
    waits for both measured RPMs to reach target and match.
10. **Tune live Limelight tracking.** During TeleOp INIT choose the alliance with Gamepad 1 D-pad
   left/right. Confirm the selected pipeline index in `RobotConfig` matches the Limelight's AprilTag
   36h11 pipeline and that the tag size is 3.25 in. The live accepted ranges are Red 30-37 and
   Blue 38-45. With Flower off and no manual turret override, put an alliance tag in the camera view.
   Telemetry should report the selected target, averaged `ta` for a center pair, filtered and raw
   `tx`, and chassis-turn power. With chassis aiming enabled, verify the robot turns toward the tag
   while the turret remains at zero. If it says `valid frame; no
   fiducials detected`, fix the pipeline, tag family, focus/exposure, or camera view before changing
   gains. With chassis aiming disabled, check that the turret turns toward the tag; tune `LIMELIGHT_DIRECT_POWER_PER_DEGREE` in
   BioBuzz Tuning, keeping its power cap low. The camera's 90-degree upward pitch does not prevent
   horizontal `tx` aiming when the tag is visible. Field-pose prediction now includes pitch
   compensation, and field-pose tracking is enabled with the accepted scales and 72-inch midpoint.
   Verify its signs and drift on the foam tile before relying on dropout prediction. Live `tx`
   tracking holds the current turret angle when the tag is lost.
11. **Calibrate straight driving and Pedro tracking.** Place the robot on the foam tile facing the
   intended Pedro +X direction, clear the area, and start `Pedro Localization Check`. It begins with
   a 15% cap. Triangle drives forward, Cross/X backward, Square left, and Circle right; right stick X
   turns. D-pad up/down changes the cap by 5%; hold L3 for 1% steps; Share/Back resets to 15%; hold
   L1 for an 8% temporary cap. Stay at low power: wheel slip invalidates distance readings.
   Before tuning, drive forward briefly and verify all four `Pedro-normalized ticks` have the same
   sign. Raw ticks are also shown; Pedro-normalized ticks apply both the configured motor direction
   and Pedro encoder direction. If a normalized count is reversed or near zero, fix its direction,
   encoder, or wheel contact first.
   Straight forward/reverse runs use a fixed right-side power factor, initially `0.950`; strafe and
   turning are unaffected. Telemetry shows the factor and its percentage reduction. Hold R1 and tap
   D-pad left/right to decrease/increase the factor by 0.01; hold L3 for 0.005 steps; Options+Triangle
   resets it to 0.950. IMU heading hold is on by default during translation; R3 toggles it, and
   right-stick X turns manually. Start with a short forward run at the same low power and tune until
   the robot tracks straight. Repeat in reverse. The live factor resets on each OpMode start; record
   a good value for `CHECK_RIGHT_SIDE_POWER_FACTOR_DEFAULT`.
12. **Measure Pedro scales.** Measure the foam tile and mark a repeatable origin. Restart the check
   at that origin, drive a measured forward distance, then repeat for strafe. Derive each scale by
   dividing measured distance by the matching Pedro-normalized tick delta; compare that result with
   both displayed poses. The check's IMU-fused pose uses unwrapped IMU heading to rotate translation;
   Pedro's displayed wheel-only pose still uses the configured turn scale. The turn-scale fit uses
   each loop's IMU delta and signed wheel turn ticks through yaw wrap. Clockwise, counterclockwise,
   and mixed turns combine instead of canceling; it reports an estimate after at least 30 degrees of
   qualifying rotation plus an R-squared fit score. Try forward/reverse, left/right strafe, both turn
   directions, then a mixed diagonal or curved route. The screen shows input commands beside the
   encoder+IMU pose estimate. Those sensors do not independently verify x/y ground truth; use tape
   start/end marks to measure translation error. Compare the low-power turn fit with the configured
   value before replacing `TURN_TICKS_TO_INCHES`. The fit is
   `(ROBOT_WIDTH_INCHES + ROBOT_LENGTH_INCHES) * sum(q_i * angle_i) / sum(q_i * q_i)`, where
   `q_i = -frontLeft + frontRight - backLeft + backRight` and `angle_i` is the matching unwrapped
   IMU heading delta. Repeat the checks, then save the foam-tile origin and scales in
   `PedroPathingConfig`. The foam tile gives a
   rough local baseline; verify its dimensions and retune the start pose and scales on the official
   field. The pose-based HIVE selector uses the forward and strafe scales and assumes the robot is
   facing midfield at TeleOp start; its 72-inch start-to-midfield value and camera transform are
   enabled and should be checked against the field.

**2026-12-02 — First foam-tile tuning readout:** Straight, strafe, and turn were separate program
runs, with the encoders reset at each start; their tick counts are independent. At 20% power with left trim `0.770`, the
95 7/8 in straight run reported raw encoder deltas FL `3161`, FR `3100`, BL `-3167`, BR `3081`.
PedroPathing 2.1.2 multiplies each encoder by
the motor direction as well as its configured encoder direction, so the old all-`+1` settings
cancelled most of the forward sum. The current right-side encoder multipliers are `-1`; this maps the
straight sample to `12509` forward tick-equivalents and a `0.00766448 in/tick` scale. At 30% power,
the 43 in strafe sample maps to pose delta `x=-115`, `y=6231`, giving `0.00690098 in/tick`; its
`-18.1 deg` IMU change remains a reason to recheck that measurement if pose drift appears. The 360
deg turn sample at 30% power gives `8515` signed turn ticks after the same sign correction, with
final IMU heading `2.3 deg`. The user accepted the forward/strafe scales for current tracking and
`DRIVE_SCALE_CALIBRATED` is true. The user supplied wheel-center width `245.35 mm` and length
`256.112 mm`, stored as `9.65945 in` and `10.08315 in`. Combined with the recorded `8515` signed
turn ticks over one full revolution, `TURN_TICKS_TO_INCHES` is set to `0.01456799`.
13. **Run integrated TeleOp checks.** Verify field/robot centric switch, heading reset, slow mode,
   alliance selection, both Gamepad 1 intake stages in both directions, Gamepad 2 control of both
   intake motors, Flower lockout and Start override,
   independent ramp behavior, turret unwinding at both limits, all feed counts, cancellation, and
   Back spin-down. Use two gamepads for the full TeleOp input check, and watch loop time.

Compilation does not verify any of these physical behaviors. The unit tests cover only the drive
math, turret target math, and feed sequence; the mechanisms and acceptance scenarios still require
on-robot commissioning.

## Autonomous and localization status

The recorded odometry digital inputs are not decoded as pod counts. `Pedro Localization Check` uses
the four drive motor encoders through PedroPathing 2.1.2's `DriveEncoderLocalizer` and starts at
`(0, 0, 0)` on the foam tile. The strafe scale combines measured 96-inch right and 99-inch left
passes (14,419 and 14,904 absolute normalized tick sums respectively); verify it with another run.
Its current scales are forward `0.00769488` (92 inches / 11,956 net normalized ticks), strafe `0.00665007`,
and turn `0.01456799` inches per tick-equivalent. Field-pose tracking uses IMU heading while
PedroPathing's drive encoder localizer uses the configured turn scale. The tuning check now also
reports a separate IMU-fused pose and an IMU-derived turn-scale suggestion; this does not change
Pedro's wheel-only heading model or rewrite the source scale. PedroPathing 2.1.2
computes the heading increment as
`TURN_TICKS_TO_INCHES * (-frontLeft + frontRight - backLeft + backRight) / (ROBOT_WIDTH_INCHES + ROBOT_LENGTH_INCHES)`.
The mode reports encoder deltas since it started and is for slow, manual data collection only, not
autonomous navigation. Record the actual foam-tile measurements and repeat the checks when
practical. The autonomous shell
remains disabled with no path. Translate the local tile origin to a season-field starting pose only
after the field geometry is available, and retune on the official field.

`TeamCode/build.gradle` currently uses `com.pedropathing:ftc:2.1.2`. PedroPathing 3.0.2 is now
available from the Dairy Foundation Maven repository as `com.pedropathing:revhub:3.0.2`, with
`com.pedropathing:tuning:1.0.0` for its AutoTune procedures. Version 3 has a redesigned API, so this
project remains on 2.1.2 until its follower/localizer setup is deliberately migrated and verified.
The autonomous shell still has no follower or localization configuration, and remains disabled.
