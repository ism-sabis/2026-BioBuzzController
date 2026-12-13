package org.firstinspires.ftc.teamcode;

/** Shoot four balls, then run the selected alliance's garden path. */
public abstract class ShootingGardenAuto extends BioBuzzParkingAuto {
    // Tune on the robot: a shot must reduce the average wheel speed by this many RPM.
    private static final double SHOT_DROP_RPM = 250.0;
    private static final double RECOVERY_SECONDS = 1.0;

    protected abstract boolean isRed();

    @Override protected BioBuzzParkingPaths.Route route() {
        return isRed() ? BioBuzzParkingPaths.Route.RED_GARDEN : BioBuzzParkingPaths.Route.BLUE_GARDEN;
    }

    @Override protected String initMessage() {
        return "SHOOT 4, THEN GARDEN; aim from the " + (isRed() ? "red" : "blue") + " start pose.";
    }

    @Override protected boolean beforePath() {
        RobotHardware robot = new RobotHardware(hardwareMap);
        try {
            robot.initialize();
            robot.hood.setPosition(RobotConfig.HOOD_DEFAULT_POSITION);
            Shooter shooter = new Shooter(robot);
            shooter.setManualGate(false);
            Turret turret = new Turret(robot);
            FieldPoseEstimator fieldPose = new FieldPoseEstimator(robot);
            fieldPose.reset();
            if (robot.limelight != null) {
                robot.limelight.pipelineSwitch(isRed() ? RobotConfig.RED_LIMELIGHT_PIPELINE
                        : RobotConfig.BLUE_LIMELIGHT_PIPELINE);
                robot.limelight.start();
            }
            boolean selected = false;
            boolean feeding = false;
            int shots = 0;
            double referenceRpm = 0.0;
            double resumeAt = 0.0;
            while (opModeIsActive() && !gamepad1.back && shots < 4) {
                robot.clearBulkCache();
                fieldPose.update();
                boolean poseAim = RobotConfig.FIELD_AIM_ENABLED && fieldPose.isCalibrated()
                        && RobotConfig.LIMELIGHT_CAMERA_TRANSFORM_CALIBRATED
                        && RobotConfig.FIELD_MIDPOINT_FROM_START_INCHES > 0.0;
                turret.trackTag(isRed() ? RobotConfig.RED_TAG_MIN_ID : RobotConfig.BLUE_TAG_MIN_ID,
                        isRed() ? RobotConfig.RED_TAG_MAX_ID : RobotConfig.BLUE_TAG_MAX_ID,
                        fieldPose, poseAim);
                turret.update();
                double now = getRuntime();
                double ta = turret.lastTargetArea();
                if (!selected && turret.tagVisible() && Double.isFinite(ta) && ta > 0.0) {
                    double[] shot = ShotCalibrationModel.estimate(ta);
                    robot.hood.setPosition(RobotConfig.clampHoodPosition(shot[0]));
                    shooter.selectTargetRpm(shot[1], now);
                    selected = true;
                }
                shooter.update(now, selected);
                double rpm = shooter.rpm();
                boolean aimed = turret.tagVisible() && Double.isFinite(turret.lastTx())
                        && Math.abs(turret.lastTx()) <= Math.max(0.0,
                                RobotConfig.LIMELIGHT_DIRECT_DEADBAND_DEGREES);
                boolean recovered = shots == 0 ? shooter.ready() : now >= resumeAt;
                if (selected && !feeding && aimed && recovered) {
                    referenceRpm = rpm;
                    feeding = true;
                }
                if (feeding) {
                    referenceRpm = Math.max(referenceRpm, rpm);
                    if (referenceRpm - rpm >= SHOT_DROP_RPM) {
                        shots++;
                        feeding = false;
                        resumeAt = now + RECOVERY_SECONDS;
                    }
                }
                robot.intake.setPower(feeding ? RobotConfig.INTAKE_POWER : 0.0);
                telemetry.addData("Shooting", "%d / 4; %s", shots,
                        !selected ? "waiting for alliance tag" : feeding ? "feeding"
                                : !aimed ? "waiting for turret aim"
                                : shots == 0 && !recovered ? "waiting for wheel speed"
                                : "recovering");
                telemetry.addData("Turret aim", "%s; tx %.1f deg", aimed ? "centered" : "not centered",
                        turret.lastTx());
                telemetry.addData("Shooter RPM / drop", "%.0f / %.0f (threshold %.0f)",
                        rpm, feeding ? referenceRpm - rpm : 0.0, SHOT_DROP_RPM);
                telemetry.addData("Limelight", turret.limelightStatus());
                telemetry.update();
                idle();
            }
            return shots == 4 && opModeIsActive() && !gamepad1.back;
        } finally {
            robot.stopAllMotors();
            robot.launcherGate.setPosition(Ramp.clamp01(RobotConfig.GATE_CLOSED));
            if (robot.limelight != null) robot.limelight.stop();
        }
    }
}
