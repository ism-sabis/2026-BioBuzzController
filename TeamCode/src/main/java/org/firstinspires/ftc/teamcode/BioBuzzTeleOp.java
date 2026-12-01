package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Driver control for BioBuzz. This class only maps gamepad inputs onto the mechanism classes
 * (Drive, Slide, Turret, Shooter, Ramp); nothing here blocks or waits.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends LinearOpMode {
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
    private boolean previousRampStowMark;
    private boolean previousFlowerButton;
    private boolean previousRampButton;
    private boolean previousA;
    private boolean previousB;
    private boolean previousX;
    private boolean previousY;
    private boolean previousManualEnabled;
    private long previousLoopNanos;
    private double loopMillis;

    @Override
    public void runOpMode() {
        alliance = AllianceSelection.load(hardwareMap.appContext);
        robot = new RobotHardware(hardwareMap);
        robot.initialize();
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
            if (gamepad1.dpad_down && !previousRampStowMark) ramp.markStowed();
            previousRampStowMark = gamepad1.dpad_down;

            telemetry.addLine("Gamepad 1 D-pad left = Red, right = Blue");
            telemetry.addData("Alliance", alliance);
            telemetry.addData("Starting HIVE", "Scoring, tags %d-%d", minTagId(), maxTagId());
            telemetry.addData("Pose-based aiming", fieldAimReadiness());
            telemetry.addLine("At start, face toward midfield; local pose starts at (0, 0).");
            telemetry.addLine("Place ramp at stow, then tap Gamepad 1 D-pad down to mark its reference.");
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
            updateModeButtons();
            updateMechanisms();
            updateShooter(now / 1.0e9);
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

        double scale = gamepad1.right_bumper ? RobotConfig.DRIVE_SLOW_SCALE : 1.0;
        drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x,
                scale);
    }

    private void updateModeButtons() {
        boolean flowerPressed = gamepad2.left_bumper;
        if (flowerPressed && !previousFlowerButton) {
            if (flowerMode) {
                flowerMode = false;
                slide.setTarget(0);
                turret.setTarget(0.0);
            } else if (flowerUnlocked()) {
                flowerMode = true;
                slide.setTarget(RobotConfig.SLIDE_FLOWER_TICKS);
                turret.setTarget(RobotConfig.TURRET_FLOWER_DEGREES);
            }
        }
        previousFlowerButton = flowerPressed;

        boolean rampPressed = gamepad2.right_bumper;
        if (rampPressed && !previousRampButton) ramp.toggle();
        previousRampButton = rampPressed;
    }

    private boolean flowerUnlocked() {
        return !RobotConfig.FLOWER_LOCKOUT_ENABLED || gamepad1.start
                || RobotConfig.TELEOP_DURATION_SECONDS - getRuntime()
                <= RobotConfig.FLOWER_UNLOCK_REMAINING_SECONDS;
    }

    /** Manual overrides (hold Gamepad 2 left stick button), including direct turret motor power. */
    private void updateMechanisms() {
        if (gamepad1.dpad_down && !previousRampStowMark) ramp.markStowed();
        previousRampStowMark = gamepad1.dpad_down;
        boolean manualEnabled = gamepad2.left_stick_button;
        double slideStick = manualEnabled
                ? MecanumMath.deadband(-gamepad2.left_stick_y, RobotConfig.STICK_DEADBAND) : 0.0;
        double turretStick = manualEnabled
                ? MecanumMath.deadband(gamepad2.right_stick_x, RobotConfig.STICK_DEADBAND) : 0.0;
        boolean gateInput = manualEnabled && (gamepad2.dpad_left || gamepad2.dpad_right);
        boolean rampInput = manualEnabled && (gamepad2.dpad_up || gamepad2.dpad_down);

        if (slideStick != 0.0 || turretStick != 0.0 || gateInput || rampInput) {
            shooter.cancelFeed();
        }
        if (rampInput) {
            ramp.jog((gamepad2.dpad_up ? 1.0 : -1.0) * RobotConfig.RAMP_JOG_MAX_POWER);
        } else {
            ramp.update();
        }
        if (gateInput) {
            if (gamepad2.dpad_left) {
                shooter.setManualGate(false);
            } else if (shooter.ready()) {
                shooter.setManualGate(true);
            }
        }
        if (slideStick != 0.0) {
            slide.manual(slideStick);
        } else {
            slide.update();
        }

        if (manualEnabled) {
            turret.manualPower(turretStick);
        } else {
            if (previousManualEnabled) turret.releaseManualPower();
            if (!flowerMode) {
                // Flower mode owns the turret target; otherwise the Limelight does.
                turret.trackTag(minTagId(), maxTagId(), fieldPose, fieldAimActive());
            }
            turret.update();
        }
        previousManualEnabled = manualEnabled;
    }

    private void updateShooter(double nowSeconds) {
        if (gamepad2.back) {
            shooter.shutDown();
        } else if (!gamepad2.start) {
            // Start+A and Start+B pair a gamepad, so they must not also start a feed.
            if (gamepad2.a && !previousA) shooter.startFeed(1);
            if (gamepad2.b && !previousB) shooter.startFeed(2);
            if (gamepad2.x && !previousX) shooter.startFeed(3);
            if (gamepad2.y && !previousY) shooter.startFeed(4);
        }
        previousA = gamepad2.a;
        previousB = gamepad2.b;
        previousX = gamepad2.x;
        previousY = gamepad2.y;
        shooter.update(nowSeconds);
    }

    private void updateTelemetry() {
        double remaining = Math.max(0.0, RobotConfig.TELEOP_DURATION_SECONDS - getRuntime());
        telemetry.addData("Alliance / drive", "%s / %s-centric", alliance,
                drive.isFieldCentric() ? "field" : "robot");
        telemetry.addData("Flower", "%s (%s)", flowerMode ? "ON" : "OFF",
                flowerUnlocked() ? "unlocked" : "locked; hold Gamepad 1 Start to override");
        telemetry.addData("Match time remaining", "%.1f s", remaining);
        telemetry.addData("Slide", "%d ticks, target %d, max %d", slide.position(),
                slide.target(), RobotConfig.SLIDE_MAX_TICKS);
        if (turret.limelightPowerActive()) {
            telemetry.addData("Turret", "%.1f deg, Limelight power %.2f, limits [%.0f, %.0f]",
                    turret.degrees(), turret.lastPowerRequest(), RobotConfig.TURRET_MIN_DEGREES,
                    RobotConfig.TURRET_MAX_DEGREES);
        } else {
            telemetry.addData("Turret", "%.1f deg, target %.1f, limits [%.0f, %.0f]",
                    turret.degrees(), turret.target(), RobotConfig.TURRET_MIN_DEGREES,
                    RobotConfig.TURRET_MAX_DEGREES);
        }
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
        telemetry.addData("Launcher", "%.0f / %.0f RPM, ready=%s, spinning=%s", shooter.rpm(),
                RobotConfig.LAUNCHER_TARGET_RPM, shooter.ready(), shooter.isSpinning());
        telemetry.addData("Feed", "%s, %d balls queued", shooter.feedState(),
                shooter.ballsRemaining());
        telemetry.addData("Loop time", "%.0f ms", loopMillis);
        telemetry.update();
    }
}
