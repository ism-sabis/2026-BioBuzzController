package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * Driver control for BioBuzz. This class only maps gamepad inputs onto the mechanism classes
 * (Drive, Slide, Turret, Shooter, Ramp); nothing here blocks or waits.
 */
public abstract class BioBuzzTeleOp extends LinearOpMode {
    protected abstract AllianceSelection.Alliance selectedAlliance();
    /** Shown on the Driver Station so you can tell which build is installed. Bump it when pushing. */
    private static final String CODE_VERSION = "Dec 14 - explicit shot presets";
    private static final String LOG_TAG = "BioBuzzTeleOp";
    private static final double GAMEPAD_2_LAYER_TRIGGER_THRESHOLD = 0.5;
    private static final double GAMEPAD_1_INTAKE_TRIGGER_THRESHOLD = 0.5;
    /**
     * Gate D-pad left/right is ignored for this long after D-pad up/down. Rolling a thumb off the
     * D-pad often reports a diagonal for a moment (up+left), which used to close the gate right
     * after an RPM-target selection had opened it.
     */
    private static final double GATE_INPUT_LOCKOUT_AFTER_POWER_SECONDS = 0.25;

    private RobotHardware robot;
    private Drive drive;
    private Slide slide;
    private Turret turret;
    private Shooter shooter;
    private Ramp ramp;
    private FieldPoseEstimator fieldPose;

    private AllianceSelection.Alliance alliance;
    private boolean flowerMode;
    private boolean audienceHive;
    private boolean previousDriveY;
    private boolean previousDriveBack;
    private boolean previousInitX;
    private boolean previousFlowerButton;
    private boolean previousRampButton;
    private final ShotButtons shotButtons = new ShotButtons();
    private boolean layerTwoActive;
    private double retryFeedUntil;
    private double taPowerMultiplier = 1.0;
    private double taBaseRpm;
    private boolean previousShooterTargetUp;
    private boolean previousShooterTargetDown;
    private boolean previousShooterPresetButton;
    private long lastShooterTargetInputNanos;
    private boolean shooterTargetInputSeen;
    private boolean slideManualActive;
    private boolean turretManualActive;
    private boolean manualMechanismInput;
    private long previousLoopNanos;
    private long lastStatusNanos;
    private long lastSlowLogNanos;
    private FeedSequencer.State previousFeedState;
    private boolean previousSpinning;
    private double previousTargetRpm;
    private double rightRpm;
    private double leftRpm;
    private double loopMillis;
    private double hoodPosition;
    private double intakeMainManualRequest;
    private double lastRowIntakeManualRequest;
    private String intakeStatus = "feed controlled";
    private String shotPresetStatus = "not selected";
    private boolean taPresetGateHeldOpen;
    private boolean taPresetSelected;
    private boolean previousTagVisible;
    private boolean previousGateOpen;
    private boolean shooterReversing;
    private boolean reverseBlockedUntilRelease;
    private boolean driverIntakeIn;
    private double lastValidShotTa = Double.NaN;
    private double lastValidShotTaSeconds;
    private String aimControlStatus = "initializing";
    private double driveTurnCommand;

    @Override
    public void runOpMode() {
        alliance = selectedAlliance();
        RobotLog.ii(LOG_TAG, "init build=%s alliance=%s", CODE_VERSION, alliance);
        AllianceSelection.save(hardwareMap.appContext, alliance);
        RobotConfig.HOOD_POSITION = RobotConfig.HOOD_DEFAULT_POSITION;
        robot = new RobotHardware(hardwareMap);
        robot.initialize();
        hoodPosition = RobotConfig.clampHoodPosition(RobotConfig.HOOD_POSITION);
        robot.hood.setPosition(hoodPosition);
        drive = new Drive(robot);
        slide = new Slide(robot);
        turret = new Turret(robot);
        shooter = new Shooter(robot);
        ramp = new Ramp(robot);
        fieldPose = new FieldPoseEstimator(robot);
        if (robot.limelight != null) {
            robot.limelight.pipelineSwitch(pipelineForAlliance(alliance));
            robot.limelight.start();
        }

        while (!isStarted() && !isStopRequested()) {
            robot.clearBulkCache();
            if (gamepad1.x && !previousInitX) {
                robot.rezeroMechanisms();
                turret.zeroAtCurrentPosition();
                slide.setTarget(0);
                turret.setTarget(0.0);
            }
            previousInitX = gamepad1.x;
            telemetry.addData("Code version", CODE_VERSION);
            telemetry.addLine("Alliance is selected by the chosen TeleOp.");
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Starting HIVE / accepted tags", "Scoring / %d-%d",
                    minTagId(), maxTagId());
            telemetry.addData("Aim mode", RobotConfig.LIMELIGHT_CHASSIS_AIM_ENABLED
                    ? "chassis turns to Limelight; turret home except Flower"
                    : "turret tracks Limelight");
            telemetry.addData("Aim control", "%s / turn %+.2f", aimControlStatus,
                    driveTurnCommand);
            telemetry.addData("Pose-based aiming", fieldAimReadiness());
            telemetry.addLine("At start, face toward midfield; local pose starts at (0, 0).");
            if (RobotConfig.RAMP_ENABLED) telemetry.addLine("Ramp servos move to stow during INIT.");
            telemetry.addData("Slide zero", !RobotConfig.BACKBOARD_ENABLED ? "disabled"
                    : robot.zeroedThisInit() ? "set during this init" : "kept from an earlier OpMode");
            telemetry.addData("Slide / turret now", "%d ticks / %.1f deg", slide.position(),
                    turret.degrees());
            telemetry.addLine("Turret zero is its current angle at OpMode init; press Gamepad 1 X to reset both.");
            telemetry.addData("Odometry pods", robot.hasOdometry()
                    ? "configured" : "not configured (ports not set)");
            telemetry.addData("Ramp", ramp.status());
            telemetry.update();
            idle();
        }
        if (isStopRequested()) {
            gamepad2.stopRumble();
            if (robot.limelight != null) robot.limelight.stop();
            return;
        }

        shooter.setManualGate(false);
        robot.launcherGate.setPosition(Ramp.clamp01(RobotConfig.GATE_CLOSED));
        drive.resetHeading();
        fieldPose.reset();
        resetRuntime();
        previousLoopNanos = System.nanoTime();
        while (opModeIsActive()) {
            long now = System.nanoTime();
            loopMillis = (now - previousLoopNanos) / 1.0e6;
            previousLoopNanos = now;
            robot.clearBulkCache();
            fieldPose.update();
            updateHiveZone();
            long poseDone = System.nanoTime();

            manualMechanismInput = false;
            layerTwoActive = gamepad2.left_trigger > GAMEPAD_2_LAYER_TRIGGER_THRESHOLD;
            shotButtons.sample(gamepad2, layerTwoActive);
            if (shotButtons.feedOverlappedLT()) {
                retryFeedUntil = getRuntime() + 1.5;
                RobotLog.ww(LOG_TAG, "feed ignored with LT held");
            } else if (shotButtons.requestedBalls() > 0 || gamepad2.back) {
                retryFeedUntil = 0.0;
            }
            updateModeButtons();
            updateMechanisms();
            long mechanismsDone = System.nanoTime();
            updateDrive();
            long driveDone = System.nanoTime();
            updateIntake();
            updateShooter(System.nanoTime() / 1.0e9);
            applyManualIntake();
            long feedDone = System.nanoTime();
            updateTelemetry();
            logLoop(now, poseDone, mechanismsDone, driveDone, feedDone, System.nanoTime());
            idle();
        }
        robot.stopAllMotors();
        robot.launcherGate.setPosition(Ramp.clamp01(RobotConfig.GATE_CLOSED));
        gamepad2.stopRumble();
        if (robot.limelight != null) robot.limelight.stop();
    }

    /** Keep evidence in the local RC log without formatting strings on every loop. */
    private void logLoop(long start, long pose, long mechanisms, long driveEnd, long feed, long end) {
        if (end - start >= 250_000_000L
                && (lastSlowLogNanos == 0 || end - lastSlowLogNanos >= 1_000_000_000L)) {
            RobotLog.ww(LOG_TAG, "slow loop ms total=%d pose=%d mechanisms=%d drive=%d feed=%d telemetry=%d",
                    (end - start) / 1_000_000L, (pose - start) / 1_000_000L,
                    (mechanisms - pose) / 1_000_000L, (driveEnd - mechanisms) / 1_000_000L,
                    (feed - driveEnd) / 1_000_000L, (end - feed) / 1_000_000L);
            lastSlowLogNanos = end;
        }
        FeedSequencer.State state = shooter.feedState();
        double target = shooter.selectedTargetRpm();
        if (state != previousFeedState || previousSpinning != shooter.isSpinning()
                || target != previousTargetRpm || end - lastStatusNanos >= 5_000_000_000L) {
            RobotLog.ii(LOG_TAG, "status pads=%d/%d feed=%s queued=%d spinning=%s rpmRef=%.0f"
                            + " rpmRL=%.0f/%.0f trim=%.2f visible=%s",
                    gamepad1.getGamepadId(), gamepad2.getGamepadId(), state, shooter.ballsRemaining(),
                    shooter.isSpinning(), target, rightRpm, leftRpm, taPowerMultiplier, previousTagVisible);
            previousFeedState = state;
            previousSpinning = shooter.isSpinning();
            previousTargetRpm = target;
            lastStatusNanos = end;
        }
    }

    private int pipelineForAlliance(AllianceSelection.Alliance selectedAlliance) {
        return selectedAlliance == AllianceSelection.Alliance.RED
                ? RobotConfig.RED_LIMELIGHT_PIPELINE : RobotConfig.BLUE_LIMELIGHT_PIPELINE;
    }

    private int minTagId() {
        return alliance == AllianceSelection.Alliance.RED
                ? RobotConfig.RED_TAG_MIN_ID : RobotConfig.BLUE_TAG_MIN_ID;
    }

    private int maxTagId() {
        return alliance == AllianceSelection.Alliance.RED
                ? RobotConfig.RED_TAG_MAX_ID : RobotConfig.BLUE_TAG_MAX_ID;
    }

    private void updateHiveZone() {
        if (!fieldAimActive()) return;
        double midpoint = RobotConfig.FIELD_MIDPOINT_FROM_START_INCHES;
        double hysteresis = Math.max(0.0, RobotConfig.HIVE_SWITCH_HYSTERESIS_INCHES);
        if (!audienceHive && fieldPose.xForward() >= midpoint + hysteresis) {
            audienceHive = true;
        } else if (audienceHive && fieldPose.xForward() <= midpoint - hysteresis) {
            audienceHive = false;
        }
    }

    private boolean fieldAimActive() {
        return RobotConfig.FIELD_AIM_ENABLED
                && fieldPose != null
                && fieldPose.isCalibrated()
                && Math.abs(PedroPathingConfig.FORWARD_TICKS_TO_INCHES) > 1.0e-9
                && Math.abs(PedroPathingConfig.STRAFE_TICKS_TO_INCHES) > 1.0e-9
                && RobotConfig.FIELD_MIDPOINT_FROM_START_INCHES > 0.0
                && RobotConfig.LIMELIGHT_CAMERA_TRANSFORM_CALIBRATED;
    }

    private String fieldAimReadiness() {
        if (!RobotConfig.FIELD_AIM_ENABLED) return "off in RobotConfig";
        if (!fieldPose.isCalibrated()) return "waiting for drive scale calibration";
        if (Math.abs(PedroPathingConfig.FORWARD_TICKS_TO_INCHES) <= 1.0e-9
                || Math.abs(PedroPathingConfig.STRAFE_TICKS_TO_INCHES) <= 1.0e-9) {
            return "drive scale is zero";
        }
        if (RobotConfig.FIELD_MIDPOINT_FROM_START_INCHES <= 0.0) {
            return "set start-to-midfield distance";
        }
        if (!RobotConfig.LIMELIGHT_CAMERA_TRANSFORM_CALIBRATED) {
            return "waiting for camera geometry calibration";
        }
        return "active";
    }

    private void updateDrive() {
        if (gamepad1.y && !previousDriveY) drive.toggleFieldCentric();
        previousDriveY = gamepad1.y;
        if (gamepad1.back && !previousDriveBack) drive.resetHeading();
        previousDriveBack = gamepad1.back;

        double scale = gamepad1.left_bumper
                ? RobotConfig.DRIVE_SLOW_SCALE * 0.5
                : gamepad1.right_bumper ? RobotConfig.DRIVE_SLOW_SCALE : 1.0;
        double manualTurn = -gamepad1.right_stick_x;
        boolean translationInput = MecanumMath.hasTranslationInput(
                -gamepad1.left_stick_y, -gamepad1.left_stick_x, RobotConfig.STICK_DEADBAND);
        driveTurnCommand = manualTurn;
        if (!RobotConfig.LIMELIGHT_CHASSIS_AIM_ENABLED) {
            aimControlStatus = flowerMode ? "Flower turret" : "turret Limelight";
        } else if (flowerMode) {
            aimControlStatus = "Flower turret; chassis manual";
        } else if (Math.abs(manualTurn) > RobotConfig.STICK_DEADBAND) {
            aimControlStatus = "driver turn override";
        } else if (translationInput) {
            driveTurnCommand = 0.0;
            aimControlStatus = "translation input; auto turn paused";
        } else if (turret.tagVisible()) {
            driveTurnCommand = chassisTurnFromTx(turret.lastTx());
            aimControlStatus = "Limelight chassis turn";
        } else {
            driveTurnCommand = 0.0;
            aimControlStatus = "waiting for visible tag";
        }
        drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, driveTurnCommand, scale);
    }

    private double chassisTurnFromTx(double tx) {
        if (Math.abs(tx) <= RobotConfig.LIMELIGHT_CHASSIS_TURN_DEADBAND_DEGREES) return 0.0;
        double requested = tx * RobotConfig.LIMELIGHT_CHASSIS_TURN_DIRECTION
                * RobotConfig.LIMELIGHT_CHASSIS_TURN_PER_DEGREE;
        double maxPower = Math.max(0.0,
                Math.min(1.0, RobotConfig.LIMELIGHT_CHASSIS_TURN_MAX_POWER));
        if (maxPower <= 0.0) return 0.0;
        double minPower = Math.min(maxPower, Math.max(0.0,
                RobotConfig.LIMELIGHT_CHASSIS_TURN_MIN_POWER));
        double magnitude = Math.min(maxPower, Math.max(minPower, Math.abs(requested)));
        return Math.copySign(magnitude, requested);
    }

    private void updateModeButtons() {
        boolean layerTwo = isGamepad2LayerTwo();
        boolean flowerPressed = gamepad2.dpad_right;
        if (!gamepad2.back && !layerTwo && flowerPressed && !gamepad2.dpad_left
                && !previousFlowerButton) {
            if (flowerMode) {
                flowerMode = false;
                slide.setTarget(0);
                turret.setTarget(0.0);
                manualMechanismInput = true;
            } else if (flowerUnlocked()) {
                flowerMode = true;
                slide.setTarget(RobotConfig.SLIDE_FLOWER_TICKS);
                turret.setTarget(RobotConfig.TURRET_FLOWER_DEGREES);
                manualMechanismInput = true;
            }
        }
        previousFlowerButton = flowerPressed;

        boolean rampPressed = gamepad2.dpad_left;
        if (RobotConfig.RAMP_ENABLED && !gamepad2.back && !layerTwo && rampPressed && !gamepad2.dpad_right
                && !previousRampButton) {
            ramp.toggle();
            manualMechanismInput = true;
        }
        previousRampButton = rampPressed;
    }

    private boolean flowerUnlocked() {
        return !RobotConfig.FLOWER_LOCKOUT_ENABLED || gamepad1.start
                || RobotConfig.TELEOP_DURATION_SECONDS - getRuntime()
                <= RobotConfig.FLOWER_UNLOCK_REMAINING_SECONDS;
    }

    /** Applies mechanism inputs; chassis-aim mode keeps the turret at zero outside Flower. */
    private void updateMechanisms() {
        ramp.apply();

        boolean chassisLimelightAim = RobotConfig.LIMELIGHT_CHASSIS_AIM_ENABLED;
        if (chassisLimelightAim) turret.observeTagForChassis(minTagId(), maxTagId());

        if (gamepad2.back) {
            manualMechanismInput = true;
            slide.manual(0.0);
            slideManualActive = false;
            turret.manualPower(0.0);
            turretManualActive = true;
            return;
        }

        boolean layerTwo = isGamepad2LayerTwo();
        double slideStick = RobotConfig.BACKBOARD_ENABLED && layerTwo
                ? MecanumMath.deadband(-gamepad2.left_stick_y, RobotConfig.STICK_DEADBAND) : 0.0;
        if (slideStick != 0.0) {
            manualMechanismInput = true;
            shooter.cancelFeed();
            slide.manual(slideStick);
            slideManualActive = true;
        } else {
            if (slideManualActive) slide.manual(0.0);
            slideManualActive = false;
            slide.update();
        }

        if (layerTwo) {
            double hoodStick = MecanumMath.deadband(-gamepad2.right_stick_y,
                    RobotConfig.STICK_DEADBAND);
            if (hoodStick != 0.0) {
                manualMechanismInput = true;
                shooter.cancelFeed();
                hoodPosition = RobotConfig.clampHoodPosition(
                        hoodPosition + hoodStick * RobotConfig.HOOD_MANUAL_RATE_PER_LOOP);
                RobotConfig.HOOD_POSITION = hoodPosition;
                robot.hood.setPosition(hoodPosition);
            }

            boolean gateLeft = gamepad2.dpad_left;
            boolean gateRight = gamepad2.dpad_right;
            boolean shooterTargetInput = gamepad2.dpad_up || gamepad2.dpad_down;
            long nowNanos = System.nanoTime();
            if (shooterTargetInput) {
                lastShooterTargetInputNanos = nowNanos;
                shooterTargetInputSeen = true;
            }
            boolean gateLockedOut = shooterTargetInputSeen
                    && (nowNanos - lastShooterTargetInputNanos) / 1.0e9
                    < GATE_INPUT_LOCKOUT_AFTER_POWER_SECONDS;
            if ((gateLeft || gateRight) && !gateLockedOut) {
                manualMechanismInput = true;
                shooter.cancelFeed();
                // D-pad left wins if both directions are reported in the same loop.
                shooter.setManualGate(!gateLeft && gateRight);
            }
        }

        boolean turretLeft = gamepad2.left_bumper;
        boolean turretRight = gamepad2.right_bumper;
        boolean turretManualAllowed = !chassisLimelightAim;
        if (turretManualAllowed && (turretLeft || turretRight)) {
            manualMechanismInput = true;
            shooter.cancelFeed();
            double turretCommand = turretLeft == turretRight ? 0.0 : turretLeft ? -1.0 : 1.0;
            turret.manualPower(turretCommand);
            turretManualActive = true;
        } else {
            if (turretManualActive) turret.releaseManualPower();
            turretManualActive = false;
            if (chassisLimelightAim) {
                turret.setTarget(flowerMode ? RobotConfig.TURRET_FLOWER_DEGREES : 0.0);
            } else if (!chassisLimelightAim && !flowerMode) {
                // Flower mode owns the turret target; otherwise the Limelight does.
                turret.trackTag(minTagId(), maxTagId(), fieldPose, fieldAimActive());
            }
            turret.update();
        }
    }

    private void updateShooter(double nowSeconds) {
        boolean wasReversing = shooterReversing;
        if (!gamepad2.left_stick_button) reverseBlockedUntilRelease = false;
        if (gamepad2.back && gamepad2.left_stick_button) reverseBlockedUntilRelease = true;
        shooterReversing = gamepad2.left_stick_button && !gamepad2.back
                && !reverseBlockedUntilRelease;
        boolean reverseEnded = wasReversing && !shooterReversing;
        boolean visionUpdated = !turretManualActive
                && (!flowerMode || RobotConfig.LIMELIGHT_CHASSIS_AIM_ENABLED);
        boolean currentTagVisible = visionUpdated && turret.tagVisible();
        double currentTa = turret.lastTargetArea();
        boolean currentTaValid = currentTagVisible && Double.isFinite(currentTa) && currentTa > 0.0;
        if (currentTaValid) {
            lastValidShotTa = currentTa;
            lastValidShotTaSeconds = nowSeconds;
        }
        if (gamepad2.back) {
            shooter.shutDown();
            if (taPresetGateHeldOpen || reverseEnded) shooter.setManualGate(false);
            taPresetGateHeldOpen = false;
            taPresetSelected = false;
            taPowerMultiplier = 1.0;
            shotPresetStatus = "stopped - choose a preset";
        } else if (shooterReversing) {
            shooter.shutDown();
            taPresetGateHeldOpen = false;
            taPresetSelected = false;
            shooter.setManualGate(true);
        } else if (reverseEnded) {
            shooter.shutDown();
            shooter.setManualGate(false);
            shotPresetStatus = "reverse ended - choose a preset";
        } else if (gamepad2.right_stick_button && !previousShooterPresetButton) {
            shooter.selectTargetRpm(5500.0, nowSeconds);
            taPresetSelected = false;
            shotPresetStatus = "5500 RPM preset";
        } else if (isGamepad2LayerTwo()) {
            if (shotButtons.taRequested()) {
                selectRecommendedShot(nowSeconds, currentTaValid);
            } else if (gamepad2.dpad_down && !gamepad2.dpad_up
                    && !previousShooterTargetDown) {
                shooter.selectMaxPower(nowSeconds);
                taPresetSelected = false;
                shotPresetStatus = "max power";
            }
        } else if (flowerMode && !gamepad2.start && gamepad2.dpad_up
                && !gamepad2.dpad_down && !previousShooterTargetUp) {
            shooter.selectTargetRpm(RobotConfig.FLOWER_SHOOTER_UP_RPM, nowSeconds);
            taPresetSelected = false;
            shotPresetStatus = "Flower up";
        } else if (flowerMode && !gamepad2.start && gamepad2.dpad_down
                && !gamepad2.dpad_up && !previousShooterTargetDown) {
            shooter.selectTargetRpm(RobotConfig.FLOWER_SHOOTER_DOWN_RPM, nowSeconds);
            taPresetSelected = false;
            shotPresetStatus = "Flower down";
        } else if (manualMechanismInput) {
            shooter.cancelFeed();
        } else if (!gamepad2.start && shotButtons.requestedBalls() > 0) {
            if (!shooter.tryFeedPreset(shotButtons.requestedBalls(), nowSeconds)) {
                shotPresetStatus = "feed ignored - choose a preset, then tap A/B";
                RobotLog.ww(LOG_TAG, "feed ignored without an active preset");
            }
        }
        if (!gamepad2.back && !gamepad2.start && !shooterReversing && !reverseEnded
                && shotButtons.trimStep() != 0) {
            taPowerMultiplier = Math.max(0.0, taPowerMultiplier + shotButtons.trimStep() * 0.05);
            if (taPresetSelected) {
                trimToAvailablePower();
                shooter.adjustRunningTargetRpm(adjustedTaRpm());
                if (taPowerMultiplier == 0.0) shooter.cancelFeed();
            }
        }
        previousShooterTargetUp = gamepad2.dpad_up;
        previousShooterTargetDown = gamepad2.dpad_down;
        previousShooterPresetButton = gamepad2.right_stick_button;
        shooter.update(nowSeconds, taPresetGateHeldOpen);
        if (shooterReversing) {
            robot.shooterRight.setPower(-1.0);
            robot.shooterLeft.setPower(-1.0);
        }
        boolean gateOpen = taPresetGateHeldOpen || shooter.gateOpen();
        if (gateOpen && !previousGateOpen) gamepad1.rumble(250);
        previousGateOpen = gateOpen;
        if (currentTagVisible && !previousTagVisible) {
            gamepad2.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
        } else if (!currentTagVisible && previousTagVisible) {
            gamepad2.stopRumble();
        }
        previousTagVisible = currentTagVisible;
    }

    /** Applies the current or most recently observed valid alliance-tag measurement. */
    private void selectRecommendedShot(double nowSeconds, boolean currentTaValid) {
        double ta = lastValidShotTa;
        if (!Double.isFinite(ta) || ta <= 0.0) {
            shooter.shutDown();
            shooter.setManualGate(false);
            taPresetGateHeldOpen = false;
            taPresetSelected = false;
            shotPresetStatus = "no alliance tag - retry LT + Up or choose a manual preset";
            RobotLog.ww(LOG_TAG, "TA rejected, no valid %s tag observed", alliance);
            return;
        }
        double[] settings = ShotCalibrationModel.estimate(ta);
        hoodPosition = RobotConfig.clampHoodPosition(settings[0]);
        RobotConfig.HOOD_POSITION = hoodPosition;
        robot.hood.setPosition(hoodPosition);
        taBaseRpm = settings[1];
        trimToAvailablePower();
        shooter.selectTargetRpm(adjustedTaRpm(), nowSeconds);
        shooter.setManualGate(true);
        taPresetGateHeldOpen = true;
        taPresetSelected = true;
        shotPresetStatus = String.format("TA %.6f %s: hood %.3f, base %.0f RPM (%s)",
                ta, currentTaValid ? "current" : String.format("last seen %.1fs before selection",
                        Math.max(0.0, nowSeconds - lastValidShotTaSeconds)),
                hoodPosition, taBaseRpm,
                ShotCalibrationModel.withinRange(ta) ? "interpolated" : "nearest endpoint");
        RobotLog.ii(LOG_TAG, "TA selected %s", shotPresetStatus);
    }

    private void trimToAvailablePower() {
        // Don't store extra Y presses above full power. The next X must have an effect.
        taPowerMultiplier = Math.min(taPowerMultiplier,
                Math.max(1.0, RobotConfig.LAUNCHER_TARGET_RPM) / taBaseRpm);
    }

    private double adjustedTaRpm() {
        return Math.min(Math.max(1.0, RobotConfig.LAUNCHER_TARGET_RPM),
                Math.max(0.0, taBaseRpm * taPowerMultiplier));
    }

    /** Gamepad 2 intake/feed inputs take priority over Gamepad 1's individual intake controls. */
    private void updateIntake() {
        intakeMainManualRequest = 0.0;
        lastRowIntakeManualRequest = 0.0;
        driverIntakeIn = false;
        boolean mainIn = gamepad1.right_trigger > GAMEPAD_1_INTAKE_TRIGGER_THRESHOLD;
        boolean mainOut = gamepad1.left_trigger > GAMEPAD_1_INTAKE_TRIGGER_THRESHOLD;
        boolean lastRowIn = gamepad1.right_bumper;
        boolean lastRowOut = gamepad1.left_bumper;
        boolean gamepad2ManualIntake = !isGamepad2LayerTwo() && !flowerMode
                && ((gamepad2.dpad_up && !shotButtons.suppressIntakeUp())
                        || gamepad2.dpad_down);
        if (!gamepad2.back) {
            if (gamepad2ManualIntake) {
                // Gamepad 2's manual controls run both stages together.
                double request = gamepad2.dpad_up == gamepad2.dpad_down
                        ? 0.0 : gamepad2.dpad_up ? 1.0 : -1.0;
                intakeMainManualRequest = request;
                lastRowIntakeManualRequest = request;
            } else if (!isGamepad2FeedActiveOrRequested()) {
                // Gamepad 1 can run each stage separately; opposite directions cancel per stage.
                if (mainIn != mainOut) intakeMainManualRequest = mainIn ? 1.0 : -1.0;
                if (lastRowIn != lastRowOut) lastRowIntakeManualRequest = lastRowIn ? 1.0 : -1.0;
                driverIntakeIn = intakeMainManualRequest > 0.0
                        || lastRowIntakeManualRequest > 0.0;
            }
        }
        if (intakeMainManualRequest != 0.0 || lastRowIntakeManualRequest != 0.0) {
            manualMechanismInput = true;
            shooter.cancelFeed();
        }
    }

    private boolean isGamepad2FeedActiveOrRequested() {
        if (shooter.isContinuousFeeding()
                || shooter.feedState() != FeedSequencer.State.IDLE) return true;
        if (gamepad2.back || gamepad2.start) return false;
        if (isGamepad2LayerTwo()) {
            return false;
        }
        if (flowerMode && (gamepad2.dpad_up || gamepad2.dpad_down)) return true;
        return shotButtons.requestedBalls() > 0;
    }

    private void applyManualIntake() {
        if (shooter.isContinuousFeeding()) {
            intakeStatus = "continuous feed";
            return;
        }
        if (intakeMainManualRequest == 0.0 && lastRowIntakeManualRequest == 0.0) {
            intakeStatus = gamepad2.back ? "stopped by Back" : "feed controlled";
            return;
        }

        // A driver holding intake while the operator selects TA must not bypass the feed queue.
        if (driverIntakeIn && taPresetGateHeldOpen) {
            intakeStatus = "TA gate open - use A/B or press Back to collect";
            return;
        }
        double mainPower = intakeMainManualRequest * RobotConfig.INTAKE_POWER;
        double lastRowPower = lastRowIntakeManualRequest * RobotConfig.INTAKE_POWER;
        robot.setIntakePowers(mainPower, lastRowPower);
        intakeStatus = intakeMainManualRequest == lastRowIntakeManualRequest
                ? String.format("both %s %.0f%%", intakeMainManualRequest > 0.0 ? "in" : "reverse",
                        Math.abs(mainPower) * 100.0)
                : String.format("main %s %.0f%% / last row %s %.0f%%",
                        directionName(intakeMainManualRequest), Math.abs(mainPower) * 100.0,
                        directionName(lastRowIntakeManualRequest), Math.abs(lastRowPower) * 100.0);
    }

    private String directionName(double request) {
        return request > 0.0 ? "in" : request < 0.0 ? "reverse" : "off";
    }

    private boolean isGamepad2LayerTwo() {
        return layerTwoActive;
    }

    private void updateTelemetry() {
        double remaining = Math.max(0.0, RobotConfig.TELEOP_DURATION_SECONDS - getRuntime());
        if (getRuntime() < retryFeedUntil) {
            telemetry.addLine("Feed ignored - release LT and A/B, then tap A/B again.");
        }
        telemetry.addData("Shot preset", shotPresetStatus);
        telemetry.addData("Feed", "%s, %d queued%s", shooter.feedState(), shooter.ballsRemaining(),
                shooter.feedState() == FeedSequencer.State.WAIT_READY
                        ? " - waiting for wheels, Gamepad 2 Back cancels" : "");
        rightRpm = shooter.rightRpm();
        leftRpm = shooter.leftRpm();
        telemetry.addData("Shooter RPM R/L", "%.0f / %.0f (%s %.0f, ready=%s)",
                rightRpm, leftRpm,
                shooter.isMaxPowerMode() ? "ready reference" : "preset reference",
                shooter.selectedTargetRpm(), shooter.ready());
        telemetry.addData("Shooter power R/L", "%.2f / %.2f",
                robot.shooterRight.getPower(), robot.shooterLeft.getPower());
        if (shooter.isMaxPowerMode()) {
            telemetry.addData("Shooter RPM sync", "slower %s | R-L %+.0f RPM",
                    shooter.maxPowerSlowerMotor(), rightRpm - leftRpm);
        }
        telemetry.addData("Alliance / drive", "%s / %s-centric", alliance,
                drive.isFieldCentric() ? "field" : "robot");
        telemetry.addData("Aim control", "%s / chassis turn %+.2f", aimControlStatus,
                driveTurnCommand);
        telemetry.addData("Flower", "%s (%s)", flowerMode ? "ON" : "OFF",
                flowerUnlocked() ? "unlocked" : "locked; hold Gamepad 1 Start to override");
        telemetry.addData("Match time remaining", "%.1f s", remaining);
        telemetry.addData("Slide", "%d ticks, target %d, error %+d, max %d", slide.position(),
                slide.target(), slide.errorTicks(), RobotConfig.SLIDE_MAX_TICKS);
        telemetry.addData("Slide output", "%+.3f power, %s%s", slide.lastPowerRequest(),
                slide.zeroPowerBehavior(), slide.stalled() ? " (STALLED: hold off)"
                        : slide.homePowerOffActive() ? " (home power-off)" : "");
        if (turret.limelightPowerActive()) {
            telemetry.addData("Turret", "%.1f deg, Limelight power %.2f, limits [%.0f, %.0f]",
                    turret.degrees(), turret.lastPowerRequest(), RobotConfig.TURRET_MIN_DEGREES,
                    RobotConfig.TURRET_MAX_DEGREES);
        } else {
            telemetry.addData("Turret", "%.1f deg, target %.1f, limits [%.0f, %.0f]",
                    turret.degrees(), turret.target(), RobotConfig.TURRET_MIN_DEGREES,
                    RobotConfig.TURRET_MAX_DEGREES);
        }
        telemetry.addData("Turret output", "%+.3f power, %+.2f deg/s, %.3f V, %s%s",
                turret.lastPowerRequest(), turret.measuredVelocityDegreesPerSecond(),
                turret.feedbackVoltage(), turret.feedbackValid() ? "feedback ok" : "feedback error",
                turret.stalled() ? " (STALLED: hold off)" : "");
        telemetry.addData("Goal tag", "IDs %d-%d, %s", minTagId(), maxTagId(),
                robot.limelight == null ? "Limelight not configured"
                        : turret.tagVisible()
                        ? String.format("tracking %s ta=%.6f tx=%.1f raw=%.1f turretPower=%.2f",
                                turret.lastTargetDescription(),
                                turret.lastTargetArea(), turret.lastTx(), turret.lastRawTx(),
                                turret.lastPowerRequest())
                        : turret.limelightStatus());
        telemetry.addData("HIVE / pose aim", "%s / %s", audienceHive ? "Audience" : "Scoring",
                fieldAimReadiness());
        telemetry.addData("Local pose", "forward %.1f, right %.1f %s; heading %.1f deg",
                fieldPose.xForward(), fieldPose.yRight(), fieldPose.positionUnits(),
                Math.toDegrees(fieldPose.headingRadians()));
        telemetry.addData("Limelight diagnostic", "%s", turret.limelightStatus());
        telemetry.addData("Ramp / gate", "%s / %s", ramp.status(),
                taPresetGateHeldOpen || shooter.gateOpen() ? "open" : "closed");
        telemetry.addData("TA power multiplier", "%.2fx", taPowerMultiplier);
        if (taPresetSelected) {
            boolean visionUpdated = !turretManualActive
                    && (!flowerMode || RobotConfig.LIMELIGHT_CHASSIS_AIM_ENABLED);
            telemetry.addData("TA preset", visionUpdated
                    ? (turret.tagVisible() ? "latched; tag visible" : "latched; tag lost")
                    : "latched; vision tracking paused");
        }
        telemetry.addData("Shooter status", shooterReversing ? "FULL REVERSE (L3 held)"
                : shooter.ready() ? "READY TO SHOOT (wheels)"
                : shooter.isSpinning() ? "waiting for wheel speed / match" : "stopped");
        telemetry.addData("Shooter", "reference %.0f RPM, spin-up %.1f s, spinning=%s",
                shooter.selectedTargetRpm(), shooter.spinupElapsedSeconds(), shooter.isSpinning());
        telemetry.addData("Gamepad 2 layer", isGamepad2LayerTwo()
                ? "LT: slide/hood/gate; D-pad up TA preset, down max; bumpers turret"
                : "base: feed/intake/Flower/ramp; bumpers turret");
        telemetry.addData("Hood", "%.3f [%.1f, %.1f]", hoodPosition,
                RobotConfig.HOOD_MIN_POSITION, RobotConfig.HOOD_MAX_POSITION);
        telemetry.addData("Intake", intakeStatus);
        telemetry.addData("Loop time", "%.0f ms", loopMillis);
        telemetry.addData("Code version", CODE_VERSION);
        telemetry.update();
    }
}
