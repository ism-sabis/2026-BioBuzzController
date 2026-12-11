package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Driver control for BioBuzz. This class only maps gamepad inputs onto the mechanism classes
 * (Drive, Slide, Turret, Shooter, Ramp); nothing here blocks or waits.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends LinearOpMode {
    /** Shown on the Driver Station so you can tell which build is installed. Bump it when pushing. */
    private static final String CODE_VERSION = "Dec 4 17:40 - power select leaves gate alone";
    private static final double GAMEPAD_2_LAYER_TRIGGER_THRESHOLD = 0.5;
    private static final double GAMEPAD_1_INTAKE_TRIGGER_THRESHOLD = 0.5;
    private static final double LAUNCHER_FULL_POWER = 1.0;
    private static final double LAUNCHER_REDUCED_POWER = 0.8;
    /**
     * Gate D-pad left/right is ignored for this long after D-pad up/down. Rolling a thumb off the
     * D-pad often reports a diagonal for a moment (up+left), which used to close the gate right
     * after a launcher power selection had opened it.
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
    private boolean previousA;
    private boolean previousB;
    private boolean previousX;
    private boolean continuousFeedBlockedUntilYRelease;
    private boolean previousShooterPowerUp;
    private boolean previousShooterPowerDown;
    private long lastLauncherPowerInputNanos;
    private boolean launcherPowerInputSeen;
    private boolean slideManualActive;
    private boolean turretManualActive;
    private boolean manualMechanismInput;
    private long previousLoopNanos;
    private double loopMillis;
    private double hoodPosition;
    private double manualIntakeRequest;
    private String intakeStatus = "feed controlled";

    @Override
    public void runOpMode() {
        alliance = AllianceSelection.load(hardwareMap.appContext);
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
            if (gamepad1.dpad_left) {
                setAlliance(AllianceSelection.Alliance.RED);
            } else if (gamepad1.dpad_right) {
                setAlliance(AllianceSelection.Alliance.BLUE);
            }
            if (gamepad1.x && !previousInitX) {
                robot.rezeroMechanisms();
                slide.setTarget(0);
                turret.setTarget(0.0);
            }
            previousInitX = gamepad1.x;
            telemetry.addData("Code version", CODE_VERSION);
            telemetry.addLine("Gamepad 1 D-pad left = Red, right = Blue");
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Starting HIVE", "Scoring, tags %d-%d", minTagId(), maxTagId());
            telemetry.addData("Pose-based aiming", fieldAimReadiness());
            telemetry.addLine("At start, face toward midfield; local pose starts at (0, 0).");
            telemetry.addLine("Ramp servos are commanded to their zero stow targets during INIT.");
            telemetry.addData("Slide / turret zero", robot.zeroedThisInit()
                    ? "set during this init" : "kept from an earlier OpMode");
            telemetry.addData("Slide / turret now", "%d ticks / %.1f deg", slide.position(),
                    turret.degrees());
            telemetry.addLine("If they are at home but do not read 0, press Gamepad 1 X.");
            telemetry.addData("Odometry pods", robot.hasOdometry()
                    ? "configured" : "not configured (ports not set)");
            telemetry.addData("Ramp", ramp.status());
            telemetry.update();
            idle();
        }
        if (isStopRequested()) {
            if (robot.limelight != null) robot.limelight.stop();
            return;
        }

        drive.resetHeading();
        fieldPose.reset();
        resetRuntime();
        previousLoopNanos = System.nanoTime();
        while (opModeIsActive()) {
            robot.clearBulkCache();
            fieldPose.update();
            updateHiveZone();
            long now = System.nanoTime();
            loopMillis = (now - previousLoopNanos) / 1.0e6;
            previousLoopNanos = now;

            updateDrive();
            manualMechanismInput = false;
            prepareContinuousFeed();
            updateModeButtons();
            updateMechanisms();
            updateIntake();
            updateShooter(now / 1.0e9);
            applyManualIntake();
            updateTelemetry();
            idle();
        }
        robot.stopAllMotors();
        robot.launcherGate.setPosition(Ramp.clamp01(RobotConfig.GATE_CLOSED));
        if (robot.limelight != null) robot.limelight.stop();
    }

    private void setAlliance(AllianceSelection.Alliance nextAlliance) {
        if (alliance == nextAlliance) return;
        alliance = nextAlliance;
        AllianceSelection.save(hardwareMap.appContext, nextAlliance);
        if (robot.limelight != null) {
            robot.limelight.pipelineSwitch(pipelineForAlliance(nextAlliance));
        }
    }

    private int pipelineForAlliance(AllianceSelection.Alliance selectedAlliance) {
        return selectedAlliance == AllianceSelection.Alliance.RED
                ? RobotConfig.RED_LIMELIGHT_PIPELINE : RobotConfig.BLUE_LIMELIGHT_PIPELINE;
    }

    private int minTagId() {
        int hiveMin;
        if (alliance == AllianceSelection.Alliance.RED) {
            hiveMin = audienceHive ? RobotConfig.RED_AUDIENCE_TAG_MIN_ID
                    : RobotConfig.RED_SCORING_TAG_MIN_ID;
            return Math.max(hiveMin, RobotConfig.RED_TAG_MIN_ID);
        }
        hiveMin = audienceHive ? RobotConfig.BLUE_AUDIENCE_TAG_MIN_ID
                : RobotConfig.BLUE_SCORING_TAG_MIN_ID;
        return Math.max(hiveMin, RobotConfig.BLUE_TAG_MIN_ID);
    }

    private int maxTagId() {
        int hiveMax;
        if (alliance == AllianceSelection.Alliance.RED) {
            hiveMax = audienceHive ? RobotConfig.RED_AUDIENCE_TAG_MAX_ID
                    : RobotConfig.RED_SCORING_TAG_MAX_ID;
            return Math.min(hiveMax, RobotConfig.RED_TAG_MAX_ID);
        }
        hiveMax = audienceHive ? RobotConfig.BLUE_AUDIENCE_TAG_MAX_ID
                : RobotConfig.BLUE_SCORING_TAG_MAX_ID;
        return Math.min(hiveMax, RobotConfig.BLUE_TAG_MAX_ID);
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
        drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                scale);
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
        if (!gamepad2.back && !layerTwo && rampPressed && !gamepad2.dpad_right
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

    /** Gamepad 2's bumpers jog the turret; LT selects slide, hood, gate and launcher controls. */
    private void updateMechanisms() {
        ramp.apply();

        if (gamepad2.back) {
            manualMechanismInput = true;
            slide.manual(0.0);
            slideManualActive = false;
            turret.manualPower(0.0);
            turretManualActive = true;
            return;
        }

        boolean layerTwo = isGamepad2LayerTwo();
        double slideStick = layerTwo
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
            boolean launcherPowerInput = gamepad2.dpad_up || gamepad2.dpad_down;
            long nowNanos = System.nanoTime();
            if (launcherPowerInput) {
                lastLauncherPowerInputNanos = nowNanos;
                launcherPowerInputSeen = true;
            }
            boolean gateLockedOut = launcherPowerInputSeen
                    && (nowNanos - lastLauncherPowerInputNanos) / 1.0e9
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
        if (turretLeft || turretRight) {
            manualMechanismInput = true;
            shooter.cancelFeed();
            double turretCommand = turretLeft == turretRight ? 0.0 : turretLeft ? -1.0 : 1.0;
            turret.manualPower(turretCommand);
            turretManualActive = true;
        } else {
            if (turretManualActive) turret.releaseManualPower();
            turretManualActive = false;
            if (!flowerMode) {
                // Flower mode owns the turret target; otherwise the Limelight does.
                turret.trackTag(minTagId(), maxTagId(), fieldPose, fieldAimActive());
            }
            turret.update();
        }
    }

    /** End a Y hold before processing other mechanism inputs so they can take control afterward. */
    private void prepareContinuousFeed() {
        if (!gamepad2.y) continuousFeedBlockedUntilYRelease = false;
        if (gamepad2.back) {
            if (gamepad2.y) continuousFeedBlockedUntilYRelease = true;
        } else if (shooter.isContinuousFeeding()
                && (!gamepad2.y || isGamepad2LayerTwo() || gamepad2.start)) {
            shooter.stopContinuousFeed();
        }
    }

    private void updateShooter(double nowSeconds) {
        if (gamepad2.back) {
            shooter.shutDown();
        } else if (isGamepad2LayerTwo()) {
            if (gamepad2.dpad_up && !gamepad2.dpad_down && !previousShooterPowerUp) {
                shooter.selectPower(LAUNCHER_FULL_POWER, nowSeconds);
            } else if (gamepad2.dpad_down && !gamepad2.dpad_up
                    && !previousShooterPowerDown) {
                shooter.selectPower(LAUNCHER_REDUCED_POWER, nowSeconds);
            }
        } else if (gamepad2.y && !gamepad2.start && !continuousFeedBlockedUntilYRelease) {
            shooter.startContinuousFeed(nowSeconds);
        } else if (manualMechanismInput || manualIntakeRequest != 0.0) {
            shooter.cancelFeed();
        } else if (!gamepad2.start) {
            // Start+A and Start+B pair a gamepad, so they must not also start a feed.
            if (gamepad2.a && !previousA) shooter.startFeed(1, nowSeconds);
            if (gamepad2.b && !previousB) shooter.startFeed(2, nowSeconds);
            if (gamepad2.x && !previousX) shooter.startFeed(3, nowSeconds);
        }
        previousA = gamepad2.a;
        previousB = gamepad2.b;
        previousX = gamepad2.x;
        previousShooterPowerUp = gamepad2.dpad_up;
        previousShooterPowerDown = gamepad2.dpad_down;
        shooter.update(nowSeconds);
    }

    /** Gamepad 2 intake/feed inputs take priority over Gamepad 1's manual intake triggers. */
    private void updateIntake() {
        manualIntakeRequest = 0.0;
        boolean gamepad1Intake = gamepad1.right_trigger > GAMEPAD_1_INTAKE_TRIGGER_THRESHOLD;
        boolean gamepad1Outtake = gamepad1.left_trigger > GAMEPAD_1_INTAKE_TRIGGER_THRESHOLD;
        boolean gamepad2ManualIntake = !isGamepad2LayerTwo()
                && (gamepad2.dpad_up || gamepad2.dpad_down);
        if (!gamepad2.back) {
            if (gamepad2ManualIntake) {
                // Gamepad 2 has priority when both drivers request manual intake.
                if (gamepad2.dpad_up && !gamepad2.dpad_down) manualIntakeRequest = 1.0;
                else if (gamepad2.dpad_down && !gamepad2.dpad_up) manualIntakeRequest = -1.0;
            } else if (!isGamepad2FeedActiveOrRequested()
                    && (gamepad1Intake || gamepad1Outtake)) {
                // Gamepad 1 manual intake yields while Gamepad 2 is feeding or requesting feed.
                // Both triggers together cancel each other out rather than choosing a direction.
                if (gamepad1Intake != gamepad1Outtake) {
                    manualIntakeRequest = gamepad1Intake ? 1.0 : -1.0;
                }
            }
        }
        if (manualIntakeRequest != 0.0) {
            manualMechanismInput = true;
            shooter.cancelFeed();
        }
    }

    private boolean isGamepad2FeedActiveOrRequested() {
        if (shooter.isContinuousFeeding() || shooter.feedState() != FeedSequencer.State.IDLE) {
            return true;
        }
        if (gamepad2.back || gamepad2.start || isGamepad2LayerTwo()) return false;
        if (gamepad2.y && !continuousFeedBlockedUntilYRelease) return true;
        return (gamepad2.a && !previousA)
                || (gamepad2.b && !previousB)
                || (gamepad2.x && !previousX);
    }

    private void applyManualIntake() {
        if (shooter.isContinuousFeeding()) {
            intakeStatus = "continuous feed";
            return;
        }
        if (manualIntakeRequest == 0.0) {
            intakeStatus = gamepad2.back ? "stopped by Back" : "feed controlled";
            return;
        }

        double power = manualIntakeRequest * RobotConfig.INTAKE_POWER;
        robot.intake.setPower(power);
        intakeStatus = manualIntakeRequest > 0.0
                ? String.format("manual in %.0f%%", power * 100.0)
                : String.format("manual reverse %.0f%%", Math.abs(power) * 100.0);
    }

    private boolean isGamepad2LayerTwo() {
        return gamepad2.left_trigger > GAMEPAD_2_LAYER_TRIGGER_THRESHOLD;
    }

    private void updateTelemetry() {
        double remaining = Math.max(0.0, RobotConfig.TELEOP_DURATION_SECONDS - getRuntime());
        telemetry.addData("Launcher RPM", "%.0f", shooter.rpm());
        telemetry.addData("Alliance / drive", "%s / %s-centric", alliance,
                drive.isFieldCentric() ? "field" : "robot");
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
        telemetry.addData("Turret output", "%+.3f power, %+.2f deg/s, %s%s",
                turret.lastPowerRequest(), turret.measuredVelocityDegreesPerSecond(),
                turret.zeroPowerBehavior(), turret.stalled() ? " (STALLED: hold off)" : "");
        telemetry.addData("Goal tag", "IDs %d-%d, %s", minTagId(), maxTagId(),
                robot.limelight == null ? "Limelight not configured"
                        : turret.tagVisible()
                        ? String.format("tracking %d tx=%.1f power=%.2f", turret.lastTagId(),
                                turret.lastTx(), turret.lastPowerRequest())
                        : turret.limelightStatus());
        telemetry.addData("HIVE / pose aim", "%s / %s", audienceHive ? "Audience" : "Scoring",
                fieldAimReadiness());
        telemetry.addData("Local pose", "forward %.1f, right %.1f %s; heading %.1f deg",
                fieldPose.xForward(), fieldPose.yRight(), fieldPose.positionUnits(),
                Math.toDegrees(fieldPose.headingRadians()));
        telemetry.addData("Limelight diagnostic", "%s", turret.limelightStatus());
        telemetry.addData("Ramp / gate", "%s / %s", ramp.status(),
                shooter.gateOpen() ? "open" : "closed");
        telemetry.addData("Launcher", "power %.2f, spin-up %.1f / %.1f s, spinning=%s",
                shooter.selectedPower(), shooter.spinupElapsedSeconds(),
                RobotConfig.FEED_SPINUP_SECONDS, shooter.isSpinning());
        telemetry.addData("Gamepad 2 layer", isGamepad2LayerTwo()
                ? "LT: slide/hood/gate/power; bumpers turret"
                : "base: feed/intake/Flower/ramp; bumpers turret");
        telemetry.addData("Hood", "%.3f [%.1f, %.1f]", hoodPosition,
                RobotConfig.HOOD_MIN_POSITION, RobotConfig.HOOD_MAX_POSITION);
        telemetry.addData("Intake", intakeStatus);
        if (shooter.isContinuousFeeding()) {
            telemetry.addData("Feed", "continuous (Y held)");
        } else {
            telemetry.addData("Feed", "%s, %d balls queued", shooter.feedState(),
                    shooter.ballsRemaining());
        }
        telemetry.addData("Loop time", "%.0f ms", loopMillis);
        telemetry.addData("Code version", CODE_VERSION);
        telemetry.update();
    }
}
