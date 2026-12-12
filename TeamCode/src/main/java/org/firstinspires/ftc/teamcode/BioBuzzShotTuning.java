package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Drive-and-shoot tuning mode with live Limelight size and hood telemetry. */
@TeleOp(name = "BioBuzz Shot Tuning", group = "BioBuzz Tuning")
public final class BioBuzzShotTuning extends OpMode {
    private static final double HOOD_STEP = 0.005;

    private RobotHardware robot;
    private Drive drive;
    private Turret turret;
    private Shooter shooter;
    private AllianceSelection.Alliance alliance;
    private double hoodPosition;
    private boolean previousDriveY;
    private boolean previousDriveBack;
    private boolean turretManualActive;
    private boolean previousHoodUp;
    private boolean previousHoodDown;
    private boolean previousShotA;
    private boolean previousShotB;
    private boolean previousShotX;
    private boolean previousFlowerButton;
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
        shooter.setManualGate(false);
        hoodPosition = RobotConfig.clampHoodPosition(RobotConfig.HOOD_POSITION);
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
        updateFlowerMode();
        updateShooter(nowSeconds);
        updateTurret();
        updateDrive();

        shooter.update(nowSeconds);
        applyManualIntake();
        updateTelemetry();
    }

    private void updateFlowerMode() {
        boolean flowerPressed = gamepad2.dpad_right;
        if (flowerPressed && !previousFlowerButton) flowerMode = !flowerMode;
        previousFlowerButton = flowerPressed;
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
        boolean hoodUp = gamepad2.dpad_up;
        boolean hoodDown = gamepad2.dpad_down;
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
        if (gamepad2.back) {
            shooter.shutDown();
        } else {
            if (shooter.isContinuousFeeding() && !gamepad2.y) {
                shooter.stopContinuousFeed();
            }
            if (gamepad2.y) {
                selectMaxPowerIfNeeded(nowSeconds);
                shooter.startContinuousFeed(nowSeconds);
            } else if (gamepad2.a && !previousShotA) {
                selectMaxPowerIfNeeded(nowSeconds);
                shooter.startFeed(1, nowSeconds);
            } else if (gamepad2.b && !previousShotB) {
                selectMaxPowerIfNeeded(nowSeconds);
                shooter.startFeed(2, nowSeconds);
            } else if (gamepad2.x && !previousShotX) {
                selectMaxPowerIfNeeded(nowSeconds);
                shooter.startFeed(3, nowSeconds);
            }
        }
        previousShotA = gamepad2.a;
        previousShotB = gamepad2.b;
        previousShotX = gamepad2.x;
    }

    private void selectMaxPowerIfNeeded(double nowSeconds) {
        if (!shooter.isMaxPowerMode()) shooter.selectMaxPower(nowSeconds);
    }

    private void applyManualIntake() {
        if (shooter.isContinuousFeeding() || shooter.feedState() != FeedSequencer.State.IDLE) {
            return;
        }
        double intake = MecanumMath.deadband(gamepad2.right_trigger - gamepad2.left_trigger,
                RobotConfig.STICK_DEADBAND);
        robot.intake.setPower(intake * RobotConfig.INTAKE_POWER);
    }

    private void updateTelemetry() {
        telemetry.addData("Code version", "Dec 11 - RPM loop; TA hood 1 pt");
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
        telemetry.addData("TA hood estimate", robot.limelight == null ? "not configured"
                : "%.4f from ta %.6f (%d points; estimate only, %s)",
                HoodTargetAreaModel.hoodPositionForTargetArea(turret.lastTargetArea()),
                turret.lastTargetArea(), HoodTargetAreaModel.calibrationPointCount(),
                turret.tagVisible() ? "current" : "last seen");
        telemetry.addData("Limelight tx", robot.limelight == null ? "not configured"
                : turret.tagVisible() ? "%.2f filtered / %.2f raw"
                        : "%.2f filtered / %.2f raw (last seen)",
                turret.lastTx(), turret.lastRawTx());
        telemetry.addData("Hood position", "%.4f (range %.2f-%.2f)", hoodPosition,
                RobotConfig.HOOD_MIN_POSITION, RobotConfig.HOOD_MAX_POSITION);
        telemetry.addData("Shooter RPM R/L", "%.0f / %.0f (%s %.0f, ready=%s)",
                shooter.rightRpm(), shooter.leftRpm(),
                shooter.isMaxPowerMode() ? "MAX RPM" : "target RPM",
                shooter.selectedTargetRpm(), shooter.ready());
        if (shooter.isMaxPowerMode()) {
            telemetry.addData("Shooter RPM sync", "slower %s | R-L %+.0f RPM",
                    shooter.maxPowerSlowerMotor(), shooter.rightRpm() - shooter.leftRpm());
        } else {
            telemetry.addData("Shooter power R/L", "%.2f / %.2f",
                    robot.shooterRight.getPower(), robot.shooterLeft.getPower());
        }
        if (shooter.velocityTargetsActive()) {
            telemetry.addData("Shooter targets R/L", "%.0f / %.0f RPM",
                    shooter.rightTargetRpm(), shooter.leftTargetRpm());
            telemetry.addData("Shooter errors R/L", "%+.0f / %+.0f RPM",
                    shooter.rightTargetRpm() - shooter.rightRpm(),
                    shooter.leftTargetRpm() - shooter.leftRpm());
        } else if (shooter.isMaxPowerMode() && shooter.isSpinning()) {
            telemetry.addLine("Shooter RPM loop: measuring both wheels at full power");
        }
        telemetry.addData("Shooter / intake", "%s / %.2f power",
                shooter.isSpinning() ? "spinning" : "stopped", robot.intake.getPower());
        telemetry.addData("Controls", "G1 sticks drive; G2 dpad hood, right toggles Flower");
        telemetry.addLine("Turret bumpers work only with chassis Limelight aim disabled.");
        telemetry.addLine("G2 triggers intake/outtake; A/B/X feed 1/2/3; hold Y feeds; Back stops");
        telemetry.update();
    }

    private void showInitTelemetry() {
        telemetry.addData("Code version", "Dec 11 - RPM loop; TA hood 1 pt");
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
