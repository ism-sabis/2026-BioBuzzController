package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Drive-and-shoot tuning mode with live Limelight size and hood telemetry. */
@TeleOp(name = "BioBuzz Shot Tuning", group = "BioBuzz Tuning")
public final class BioBuzzShotTuning extends OpMode {
    private static final double HOOD_STEP = 0.005;
    private static final double RPM_STEP = 100.0;

    private RobotHardware robot;
    private Drive drive;
    private Turret turret;
    private Shooter shooter;
    private AllianceSelection.Alliance alliance;
    private double hoodPosition;
    private double rpmReference;
    private boolean previousDriveY;
    private boolean previousDriveBack;
    private boolean turretManualActive;
    private boolean previousHoodUp;
    private boolean previousHoodDown;
    private boolean previousRpmUp;
    private boolean previousRpmDown;
    private boolean previousShooterToggle;
    private boolean previousShotA;
    private boolean previousShotB;
    private boolean previousShotX;
    private boolean flowerMode;
    private String aimControlStatus = "initializing";
    private double driveTurnCommand;

    @Override
    public void init() {
        alliance = AllianceSelection.load(hardwareMap.appContext);
        robot = new RobotHardware(hardwareMap);
        robot.initialize();
        drive = new Drive(robot);
        turret = new Turret(robot);
        shooter = new Shooter(robot);
        shooter.setManualGate(true);
        robot.launcherGate.setPosition(Ramp.clamp01(RobotConfig.GATE_OPEN));
        hoodPosition = RobotConfig.clampHoodPosition(RobotConfig.HOOD_POSITION);
        rpmReference = RobotConfig.LAUNCHER_TARGET_RPM * 0.8;
        robot.hood.setPosition(hoodPosition);
        if (robot.limelight != null) {
            robot.limelight.pipelineSwitch(pipelineForAlliance(alliance));
            robot.limelight.start();
        }
        showInitTelemetry();
    }

    @Override
    public void init_loop() {
        robot.clearBulkCache();
        if (gamepad1.dpad_left) {
            setAlliance(AllianceSelection.Alliance.RED);
        } else if (gamepad1.dpad_right) {
            setAlliance(AllianceSelection.Alliance.BLUE);
        }
        showInitTelemetry();
    }

    @Override
    public void start() {
        drive.resetHeading();
    }

    @Override
    public void loop() {
        robot.clearBulkCache();
        double nowSeconds = getRuntime();

        updateHood();
        updateShooter(nowSeconds);
        updateTurret();
        updateDrive();

        shooter.update(nowSeconds, true);
        applyManualIntake();
        updateTelemetry();
    }

    private void updateTurret() {
        int minTagId = alliance == AllianceSelection.Alliance.RED
                ? RobotConfig.RED_TAG_MIN_ID : RobotConfig.BLUE_TAG_MIN_ID;
        int maxTagId = alliance == AllianceSelection.Alliance.RED
                ? RobotConfig.RED_TAG_MAX_ID : RobotConfig.BLUE_TAG_MAX_ID;
        boolean chassisAim = RobotConfig.LIMELIGHT_CHASSIS_AIM_ENABLED;
        if (chassisAim) turret.observeTagForChassis(minTagId, maxTagId);
        boolean turretManualAllowed = !chassisAim && !flowerMode;
        if (!turretManualAllowed && turretManualActive) turret.releaseManualPower();

        if (chassisAim) {
            turret.setTarget(flowerMode ? RobotConfig.TURRET_FLOWER_DEGREES : 0.0);
            turretManualActive = false;
        } else if (flowerMode) {
            turret.setTarget(RobotConfig.TURRET_FLOWER_DEGREES);
            turretManualActive = false;
        } else if (gamepad2.left_bumper || gamepad2.right_bumper) {
            double command = gamepad2.left_bumper == gamepad2.right_bumper ? 0.0
                    : gamepad2.left_bumper ? -1.0 : 1.0;
            turret.manualPower(command);
            turretManualActive = true;
        } else {
            if (turretManualActive) turret.releaseManualPower();
            turretManualActive = false;
            turret.trackTag(minTagId, maxTagId);
        }
        turret.update();
    }

    private void updateDrive() {
        if (gamepad1.y && !previousDriveY) drive.toggleFieldCentric();
        previousDriveY = gamepad1.y;
        if (gamepad1.back && !previousDriveBack) drive.resetHeading();
        previousDriveBack = gamepad1.back;

        double scale = gamepad1.left_bumper ? RobotConfig.DRIVE_SLOW_SCALE : 1.0;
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
        drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                driveTurnCommand, scale);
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

    private void updateHood() {
        boolean hoodUp = gamepad2.dpad_right;
        boolean hoodDown = gamepad2.dpad_left;
        if (hoodUp && !previousHoodUp && !hoodDown) {
            setHoodPosition(hoodPosition + HOOD_STEP);
        } else if (hoodDown && !previousHoodDown && !hoodUp) {
            setHoodPosition(hoodPosition - HOOD_STEP);
        }
        previousHoodUp = hoodUp;
        previousHoodDown = hoodDown;
    }

    private void setHoodPosition(double position) {
        hoodPosition = RobotConfig.clampHoodPosition(position);
        RobotConfig.HOOD_POSITION = hoodPosition;
        robot.hood.setPosition(hoodPosition);
    }

    private void updateShooter(double nowSeconds) {
        boolean rpmUp = gamepad2.dpad_up;
        boolean rpmDown = gamepad2.dpad_down;
        double oldReference = rpmReference;
        if (rpmUp && !previousRpmUp && !rpmDown) {
            rpmReference = Math.min(RobotConfig.LAUNCHER_TARGET_RPM, rpmReference + RPM_STEP);
        } else if (rpmDown && !previousRpmDown && !rpmUp) {
            rpmReference = Math.max(0.0, rpmReference - RPM_STEP);
        }
        previousRpmUp = rpmUp;
        previousRpmDown = rpmDown;

        if (gamepad2.back) {
            shooter.shutDown();
        } else if (gamepad2.y && !previousShooterToggle) {
            if (shooter.isSpinning()) {
                shooter.shutDown();
            } else {
                shooter.selectTargetRpm(rpmReference, nowSeconds);
            }
        } else {
            if (rpmReference != oldReference && shooter.isSpinning()) {
                shooter.selectTargetRpm(rpmReference, nowSeconds);
            }
            if (shooter.isSpinning() && gamepad2.a && !previousShotA) {
                shooter.startFeed(1, nowSeconds);
            } else if (shooter.isSpinning() && gamepad2.b && !previousShotB) {
                shooter.startFeed(2, nowSeconds);
            } else if (shooter.isSpinning() && gamepad2.x && !previousShotX) {
                shooter.startFeed(3, nowSeconds);
            }
        }
        previousShooterToggle = gamepad2.y;
        previousShotA = gamepad2.a;
        previousShotB = gamepad2.b;
        previousShotX = gamepad2.x;
    }

    private void applyManualIntake() {
        if (gamepad2.back) {
            robot.setIntakePower(0.0);
            return;
        }
        if (shooter.isContinuousFeeding() || shooter.feedState() != FeedSequencer.State.IDLE) {
            return;
        }
        double intake = MecanumMath.deadband(gamepad2.left_trigger - gamepad2.right_trigger,
                RobotConfig.STICK_DEADBAND);
        robot.setIntakePower(intake * RobotConfig.INTAKE_POWER);
    }

    private void updateTelemetry() {
        telemetry.addData("Code version", "Dec 12 - paired shot calibration");
        telemetry.addData("Alliance / drive", "%s / %s-centric", alliance,
                drive.isFieldCentric() ? "field" : "robot");
        telemetry.addData("Aim control", "%s / chassis turn %+.2f", aimControlStatus,
                driveTurnCommand);
        telemetry.addData("Flower mode", flowerMode ? "ON" : "OFF");
        telemetry.addData("Turret angle / target", "%.1f / %.1f deg; output %+.3f; feedback %s",
                turret.degrees(), turret.target(), turret.lastPowerRequest(),
                turret.feedbackValid() ? "valid" : "invalid");
        telemetry.addData("Limelight", robot.limelight == null ? "not configured"
                : turret.tagVisible() ? turret.lastTargetDescription()
                        : turret.limelightStatus());
        telemetry.addData("Limelight ta", robot.limelight == null ? "not configured"
                : turret.tagVisible() ? "%.6f (current)" : "%.6f (last seen; target lost)",
                turret.lastTargetArea());
        if (robot.limelight != null && turret.tagVisible()) {
            double shotTa = turret.lastTargetArea();
            double[] shotEstimate = ShotCalibrationModel.estimate(shotTa);
            telemetry.addData("Paired shot estimate", "hood %.3f / RPM ref %.0f (%s; %d points)",
                    shotEstimate[0], shotEstimate[1],
                    ShotCalibrationModel.withinRange(shotTa) ? "interpolated" : "nearest endpoint",
                    ShotCalibrationModel.pointCount());
        } else {
            telemetry.addData("Paired shot estimate", "waiting for visible tag");
        }
        telemetry.addData("Limelight tx", robot.limelight == null ? "not configured"
                : turret.tagVisible() ? "%.2f filtered / %.2f raw"
                        : "%.2f filtered / %.2f raw (last seen)",
                turret.lastTx(), turret.lastRawTx());
        telemetry.addData("Hood position", "%.4f (range %.2f-%.2f)", hoodPosition,
                RobotConfig.HOOD_MIN_POSITION, RobotConfig.HOOD_MAX_POSITION);
        telemetry.addData("Shooter RPM R/L", "%.0f / %.0f (reference %.0f, ready=%s)",
                shooter.rightRpm(), shooter.leftRpm(), rpmReference, shooter.ready());
        telemetry.addData("Shooter power R/L", "%.2f / %.2f",
                robot.shooterRight.getPower(), robot.shooterLeft.getPower());
        telemetry.addData("Shooter / intake main, last row", "%s / %.2f, %.2f power",
                shooter.isSpinning() ? "spinning" : "stopped",
                robot.intakeMain.getPower(), robot.intake.getPower());
        telemetry.addData("Controls", "G1 drive; G2 D-pad up/down RPM, right/left hood");
        telemetry.addLine("Turret bumpers work only with chassis Limelight aim disabled.");
        telemetry.addLine("G2 LT both intakes in, RT reverse; Y shooter; A/B/X feed; Back stops");
        telemetry.update();
    }

    private void showInitTelemetry() {
        telemetry.addData("Code version", "Dec 12 - paired shot calibration");
        telemetry.addLine("G1 D-pad left/right selects alliance; start facing midfield.");
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Aim mode", RobotConfig.LIMELIGHT_CHASSIS_AIM_ENABLED
                ? "chassis Limelight; turret home except Flower"
                : "turret Limelight; bumper jog enabled");
        telemetry.addData("Hood starting command", "%.4f (max %.2f)", hoodPosition,
                RobotConfig.HOOD_MAX_POSITION);
        telemetry.addData("Limelight", robot.limelight == null ? "not configured" : "ready");
        telemetry.update();
    }

    private int pipelineForAlliance(AllianceSelection.Alliance selectedAlliance) {
        return selectedAlliance == AllianceSelection.Alliance.RED
                ? RobotConfig.RED_LIMELIGHT_PIPELINE : RobotConfig.BLUE_LIMELIGHT_PIPELINE;
    }

    private void setAlliance(AllianceSelection.Alliance nextAlliance) {
        if (alliance == nextAlliance) return;
        alliance = nextAlliance;
        AllianceSelection.save(hardwareMap.appContext, nextAlliance);
        if (robot.limelight != null) {
            robot.limelight.pipelineSwitch(pipelineForAlliance(nextAlliance));
        }
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
        if (shooter != null) shooter.shutDown();
        if (robot != null) {
            robot.stopAllMotors();
            robot.launcherGate.setPosition(Ramp.clamp01(RobotConfig.GATE_CLOSED));
            if (robot.limelight != null) robot.limelight.stop();
        }
    }
}
