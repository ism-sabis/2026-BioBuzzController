package org.firstinspires.ftc.teamcode;

import com.pedropathing.ftc.localization.localizers.DriveEncoderLocalizer;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Adjustable-power, manual check for Pedro's drive encoders. It does not follow paths. The screen
 * compares Pedro's wheel-only heading with an IMU-referenced pose and estimates the turn scale
 * from unwrapped IMU yaw plus signed wheel ticks.
 */
@TeleOp(name = "Pedro Localization Check", group = "BioBuzz Test")
public final class PedroLocalizationCheck extends LinearOpMode {
    private DcMotorEx frontLeft;
    private DcMotorEx frontRight;
    private DcMotorEx backLeft;
    private DcMotorEx backRight;
    private IMU imu;
    private FieldPoseEstimator imuPoseEstimator;
    private final MotionCalibrationTracker motionTracker = new MotionCalibrationTracker();
    private double drivePowerCap = PedroPathingConfig.CHECK_DRIVE_POWER_DEFAULT;
    private double rightSidePowerFactor = PedroPathingConfig.CHECK_RIGHT_SIDE_POWER_FACTOR_DEFAULT;
    private boolean imuHeadingHoldEnabled = true;
    private boolean previousHeadingHoldToggle;
    private boolean headingHoldLocked;
    private double headingHoldTargetRadians;
    private boolean previousPowerUp;
    private boolean previousPowerDown;
    private boolean previousPowerReset;
    private boolean previousTrimDecrease;
    private boolean previousTrimIncrease;
    private boolean previousTrimReset;

    @Override
    public void runOpMode() throws InterruptedException {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");
        configureDriveMotor(frontLeft, DcMotor.Direction.FORWARD);
        configureDriveMotor(frontRight, DcMotor.Direction.REVERSE);
        configureDriveMotor(backLeft, DcMotor.Direction.REVERSE);
        configureDriveMotor(backRight, DcMotor.Direction.REVERSE);
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        imuPoseEstimator = new FieldPoseEstimator(frontLeft, frontRight, backLeft, backRight, imu,
                PedroPathingConfig.CHECK_IMU_HEADING_DIRECTION);

        try {
            DriveEncoderLocalizer localizer = new DriveEncoderLocalizer(hardwareMap,
                    PedroPathingConfig.driveEncoderConstants(), PedroPathingConfig.FOAM_TILE_START);
            telemetry.addLine("Pedro drive-encoder check; no autonomous path is running.");
            telemetry.addLine("Start at the foam-tile origin facing Pedro +X; clear the robot's path.");
            telemetry.addLine("IMU heading hold is on by default; right-stick turn overrides it.");
            telemetry.addLine("Measure forward/reverse and left/right passes separately; use pure turns for turn fit.");
            telemetry.addLine("Use a mixed route afterward to validate the combined pose estimate.");
            telemetry.addLine("Use tape marks for true x/y error; this check has no independent position sensor.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) return;
            imu.resetYaw();
            // Establish the actual start baseline after START; Pedro's setPose also snapshots its
            // internal encoders so both heading estimates start from the same instant.
            localizer.setPose(PedroPathingConfig.FOAM_TILE_START);
            imuPoseEstimator.reset();
            int frontLeftStartTicks = frontLeft.getCurrentPosition();
            int frontRightStartTicks = frontRight.getCurrentPosition();
            int backLeftStartTicks = backLeft.getCurrentPosition();
            int backRightStartTicks = backRight.getCurrentPosition();
            motionTracker.reset(frontLeft, frontRight, backLeft, backRight,
                    fieldHeadingRadians());
            while (opModeIsActive()) {
                boolean trimResetChord = gamepad1.start && gamepad1.y;
                double forward = (gamepad1.y && !trimResetChord ? 1.0 : 0.0)
                        - (gamepad1.a ? 1.0 : 0.0);
                double strafe = (gamepad1.b ? 1.0 : 0.0) - (gamepad1.x ? 1.0 : 0.0);
                double turn = MecanumMath.deadband(gamepad1.right_stick_x,
                        RobotConfig.STICK_DEADBAND);
                double manualTurn = turn;
                updateTuning();
                double headingHoldCorrection = 0.0;
                boolean headingHoldActive = imuHeadingHoldEnabled
                        && (forward != 0.0 || strafe != 0.0) && manualTurn == 0.0;
                if (headingHoldActive) {
                    double currentHeading = fieldHeadingRadians();
                    if (!headingHoldLocked) {
                        headingHoldTargetRadians = currentHeading;
                        headingHoldLocked = true;
                    }
                    double headingErrorDegrees = Math.toDegrees(normalizeRadians(
                            currentHeading - headingHoldTargetRadians));
                    headingHoldCorrection = clamp(
                            headingErrorDegrees * PedroPathingConfig.CHECK_HEADING_HOLD_GAIN_PER_DEGREE,
                            -PedroPathingConfig.CHECK_HEADING_HOLD_MAX_TURN,
                            PedroPathingConfig.CHECK_HEADING_HOLD_MAX_TURN);
                    turn = headingHoldCorrection;
                } else {
                    headingHoldLocked = false;
                }
                boolean straightDrive = forward != 0.0 && strafe == 0.0 && manualTurn == 0.0;
                double[] powers = MecanumMath.wheelPowers(forward, strafe, turn);
                if (straightDrive) {
                    powers[1] *= rightSidePowerFactor;
                    powers[3] *= rightSidePowerFactor;
                }
                double driveScale = gamepad1.left_bumper
                        ? Math.min(drivePowerCap, PedroPathingConfig.CHECK_DRIVE_POWER_SLOW_OVERRIDE)
                        : drivePowerCap;
                setDrivePowers(powers, driveScale);

                localizer.update();
                Pose wheelPose = localizer.getPose();
                imuPoseEstimator.update();
                motionTracker.update(frontLeft, frontRight, backLeft, backRight,
                        fieldHeadingRadians(), forward, strafe, manualTurn);
                telemetry.addData("Scale", PedroPathingConfig.DRIVE_SCALE_CALIBRATED
                        ? "accepted (inches)" : "uncalibrated drive units");
                telemetry.addData("IMU-fused pose (X fwd, Y right)",
                        "x=%.1f y=%.1f in; heading=%.1f deg",
                        imuPoseEstimator.xForward(), imuPoseEstimator.yRight(),
                        Math.toDegrees(imuPoseEstimator.headingRadians()));
                telemetry.addData("Pedro wheel-only pose",
                        "x=%.1f y=%.1f in; heading=%.1f deg",
                        wheelPose.getX(), wheelPose.getY(), Math.toDegrees(wheelPose.getHeading()));
                telemetry.addData("Input command", "forward %+.0f  strafe %+.0f  turn manual %+.2f -> %+.2f",
                        forward, strafe, manualTurn, turn);
                telemetry.addData("Pure-pass ticks", "FWD %+.0f  REV %+.0f  LEFT %+.0f  RIGHT %+.0f",
                        motionTracker.forwardTicks(), motionTracker.reverseTicks(),
                        motionTracker.leftStrafeTicks(), motionTracker.rightStrafeTicks());
                telemetry.addData("Wheel ticks since START", "FL %d  FR %d  BL %d  BR %d",
                        frontLeft.getCurrentPosition() - frontLeftStartTicks,
                        frontRight.getCurrentPosition() - frontRightStartTicks,
                        backLeft.getCurrentPosition() - backLeftStartTicks,
                        backRight.getCurrentPosition() - backRightStartTicks);
                telemetry.addData("Pedro-normalized ticks", "FL %d  FR %d  BL %d  BR %d",
                        pedroEncoderDelta(frontLeft, frontLeftStartTicks,
                                PedroPathingConfig.LEFT_FRONT_ENCODER_DIRECTION),
                        pedroEncoderDelta(frontRight, frontRightStartTicks,
                                PedroPathingConfig.RIGHT_FRONT_ENCODER_DIRECTION),
                        pedroEncoderDelta(backLeft, backLeftStartTicks,
                                PedroPathingConfig.LEFT_REAR_ENCODER_DIRECTION),
                        pedroEncoderDelta(backRight, backRightStartTicks,
                                PedroPathingConfig.RIGHT_REAR_ENCODER_DIRECTION));
                double suggestedTurnScale = motionTracker.suggestedScale();
                if (Double.isNaN(suggestedTurnScale)) {
                    telemetry.addData("IMU turn-scale estimate",
                            "need >= 30 deg total rotation; collected %.1f deg",
                            Math.toDegrees(motionTracker.totalAbsoluteImuRadians()));
                } else {
                    telemetry.addData("IMU turn-scale estimate",
                            "%.8f in/tick (%.1f ticks/in)%s",
                            suggestedTurnScale, 1.0 / suggestedTurnScale,
                            suggestedTurnScale > 0.0 ? "" : " (CHECK SIGN)");
                    telemetry.addData("Turn sample", "IMU %.1f deg; signed ticks %.0f",
                            Math.toDegrees(motionTracker.totalImuRadians()),
                            motionTracker.signedTurnTicks());
                    telemetry.addData("Pure-turn coverage", "CW %.1f / CCW %.1f deg",
                            Math.toDegrees(motionTracker.clockwiseImuRadians()),
                            Math.toDegrees(motionTracker.counterclockwiseImuRadians()));
                    telemetry.addData("Turn fit R^2", "%.3f (1.0 is a close wheel/IMU fit)",
                            motionTracker.fitR2());
                }
                telemetry.addData("Configured turn scale", "%.8f in/tick-equivalent",
                        PedroPathingConfig.TURN_TICKS_TO_INCHES);
                telemetry.addLine("Triangle forward; X backward; Square left; Circle right; right stick X turns.");
                telemetry.addData("Drive power cap", "set %.0f%%, active %.0f%%",
                        drivePowerCap * 100.0, driveScale * 100.0);
                telemetry.addData("IMU heading", "%.1f deg", fieldHeadingDegrees());
                telemetry.addData("IMU heading hold", "%s%s",
                        imuHeadingHoldEnabled ? "ON" : "OFF",
                        headingHoldActive
                                ? String.format(" (target %+.1f deg; turn %+.2f)",
                                        Math.toDegrees(headingHoldTargetRadians),
                                        headingHoldCorrection)
                                : "");
                telemetry.addData("Right side trim", "x %.3f (%d%% reduction)%s",
                        rightSidePowerFactor,
                        (int) Math.round((1.0 - rightSidePowerFactor) * 100.0),
                        straightDrive ? " ACTIVE" : " (straight only)");
                telemetry.addLine("D-pad up/down adjusts power 5%; hold L3 for 1%; Share/Back resets to 15%.");
                telemetry.addLine("Hold R1 + D-pad left/right to reduce/increase right factor by 0.01; hold L3 for 0.005.");
                telemetry.addLine("Options + Triangle resets right factor to 0.950.");
                telemetry.addLine("Power range is 5-100%; high power can cause wheel slip and spoil distance readings.");
                telemetry.addLine("Hold Gamepad 1 LB to temporarily cap power at 8%.");
                telemetry.addLine("R3 toggles IMU heading hold for translation; right-stick X turns manually.");
                telemetry.addLine("Pose is an encoder+IMU estimate; compare it with a measured endpoint for distance error.");
                telemetry.addLine("Turn fit uses pure right-stick turns only; clockwise and counterclockwise samples combine.");
                telemetry.update();
            }
        } finally {
            stopDrive();
        }
    }

    private void updateTuning() {
        boolean powerUp = gamepad1.dpad_up;
        boolean powerDown = gamepad1.dpad_down;
        boolean trimDecrease = gamepad1.right_bumper && gamepad1.dpad_left;
        boolean trimIncrease = gamepad1.right_bumper && gamepad1.dpad_right;
        boolean trimReset = gamepad1.start && gamepad1.y;
        boolean powerReset = gamepad1.back;
        boolean headingHoldToggle = gamepad1.right_stick_button;
        double step = gamepad1.left_stick_button
                ? PedroPathingConfig.CHECK_DRIVE_POWER_FINE_STEP
                : PedroPathingConfig.CHECK_DRIVE_POWER_STEP;
        double trimStep = gamepad1.left_stick_button
                ? PedroPathingConfig.CHECK_RIGHT_SIDE_POWER_FACTOR_FINE_STEP
                : PedroPathingConfig.CHECK_RIGHT_SIDE_POWER_FACTOR_STEP;

        if (powerUp && !previousPowerUp) {
            drivePowerCap = Math.min(PedroPathingConfig.CHECK_DRIVE_POWER_MAX,
                    drivePowerCap + step);
        }
        if (powerDown && !previousPowerDown) {
            drivePowerCap = Math.max(PedroPathingConfig.CHECK_DRIVE_POWER_MIN,
                    drivePowerCap - step);
        }
        if (powerReset && !previousPowerReset) {
            drivePowerCap = PedroPathingConfig.CHECK_DRIVE_POWER_DEFAULT;
        }
        if (trimDecrease && !previousTrimDecrease) {
            rightSidePowerFactor = Math.max(PedroPathingConfig.CHECK_RIGHT_SIDE_POWER_FACTOR_MIN,
                    rightSidePowerFactor - trimStep);
        }
        if (trimIncrease && !previousTrimIncrease) {
            rightSidePowerFactor = Math.min(PedroPathingConfig.CHECK_RIGHT_SIDE_POWER_FACTOR_MAX,
                    rightSidePowerFactor + trimStep);
        }
        if (trimReset && !previousTrimReset) {
            rightSidePowerFactor = PedroPathingConfig.CHECK_RIGHT_SIDE_POWER_FACTOR_DEFAULT;
        }
        if (headingHoldToggle && !previousHeadingHoldToggle) {
            imuHeadingHoldEnabled = !imuHeadingHoldEnabled;
            headingHoldLocked = false;
        }

        previousPowerUp = powerUp;
        previousPowerDown = powerDown;
        previousPowerReset = powerReset;
        previousTrimDecrease = trimDecrease;
        previousTrimIncrease = trimIncrease;
        previousTrimReset = trimReset;
        previousHeadingHoldToggle = headingHoldToggle;
    }

    /** Matches Drive's CCW-positive field convention despite the hub's opposite raw yaw sign. */
    private double fieldHeadingDegrees() {
        return normalizeDegrees(-imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
    }

    private double fieldHeadingRadians() {
        return Math.toRadians(fieldHeadingDegrees());
    }

    private static double normalizeDegrees(double degrees) {
        while (degrees > 180.0) degrees -= 360.0;
        while (degrees < -180.0) degrees += 360.0;
        return degrees;
    }

    private static double normalizeRadians(double radians) {
        while (radians > Math.PI) radians -= Math.PI * 2.0;
        while (radians < -Math.PI) radians += Math.PI * 2.0;
        return radians;
    }

    private static double clamp(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    private static void configureDriveMotor(DcMotorEx motor, DcMotor.Direction direction) {
        motor.setPower(0.0);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /** Applies the same direction factors as PedroPathing's Encoder wrapper. */
    private static int pedroEncoderDelta(DcMotorEx motor, int startTicks,
                                         double encoderDirection) {
        int rawDelta = motor.getCurrentPosition() - startTicks;
        double motorDirection = motor.getDirection() == DcMotor.Direction.FORWARD ? 1.0 : -1.0;
        return (int) Math.round(rawDelta * encoderDirection * motorDirection);
    }

    private void setDrivePowers(double[] powers, double scale) {
        frontLeft.setPower(powers[0] * scale);
        frontRight.setPower(powers[1] * scale);
        backLeft.setPower(powers[2] * scale);
        backRight.setPower(powers[3] * scale);
    }

    private void stopDrive() {
        if (frontLeft != null) frontLeft.setPower(0.0);
        if (frontRight != null) frontRight.setPower(0.0);
        if (backLeft != null) backLeft.setPower(0.0);
        if (backRight != null) backRight.setPower(0.0);
    }

    /** Tracks multi-revolution yaw without losing rotations at the +/-180 degree wrap. */
    private static final class MotionCalibrationTracker {
        private int previousFrontLeft;
        private int previousFrontRight;
        private int previousBackLeft;
        private int previousBackRight;
        private double previousHeadingRadians;
        private double totalImuRadians;
        private double totalAbsoluteImuRadians;
        private double signedTurnTicks;
        private double forwardTicks;
        private double reverseTicks;
        private double leftStrafeTicks;
        private double rightStrafeTicks;
        private double clockwiseImuRadians;
        private double counterclockwiseImuRadians;
        private double turnFitNumerator;
        private double turnFitDenominator;
        private double turnFitHeadingSquared;

        void reset(DcMotorEx frontLeft, DcMotorEx frontRight, DcMotorEx backLeft,
                   DcMotorEx backRight, double fieldHeadingRadians) {
            previousFrontLeft = frontLeft.getCurrentPosition();
            previousFrontRight = frontRight.getCurrentPosition();
            previousBackLeft = backLeft.getCurrentPosition();
            previousBackRight = backRight.getCurrentPosition();
            previousHeadingRadians = fieldHeadingRadians;
            totalImuRadians = 0.0;
            totalAbsoluteImuRadians = 0.0;
            signedTurnTicks = 0.0;
            forwardTicks = 0.0;
            reverseTicks = 0.0;
            leftStrafeTicks = 0.0;
            rightStrafeTicks = 0.0;
            clockwiseImuRadians = 0.0;
            counterclockwiseImuRadians = 0.0;
            turnFitNumerator = 0.0;
            turnFitDenominator = 0.0;
            turnFitHeadingSquared = 0.0;
        }

        void update(DcMotorEx frontLeft, DcMotorEx frontRight, DcMotorEx backLeft,
                    DcMotorEx backRight, double fieldHeadingRadians, double forwardCommand,
                    double strafeCommand, double manualTurnCommand) {
            int currentFrontLeft = frontLeft.getCurrentPosition();
            int currentFrontRight = frontRight.getCurrentPosition();
            int currentBackLeft = backLeft.getCurrentPosition();
            int currentBackRight = backRight.getCurrentPosition();
            double frontLeftDelta = pedroEncoderDelta(frontLeft, previousFrontLeft,
                    PedroPathingConfig.LEFT_FRONT_ENCODER_DIRECTION);
            double frontRightDelta = pedroEncoderDelta(frontRight, previousFrontRight,
                    PedroPathingConfig.RIGHT_FRONT_ENCODER_DIRECTION);
            double backLeftDelta = pedroEncoderDelta(backLeft, previousBackLeft,
                    PedroPathingConfig.LEFT_REAR_ENCODER_DIRECTION);
            double backRightDelta = pedroEncoderDelta(backRight, previousBackRight,
                    PedroPathingConfig.RIGHT_REAR_ENCODER_DIRECTION);
            double turnTickDelta = -frontLeftDelta + frontRightDelta
                    - backLeftDelta + backRightDelta;
            double forwardTickDelta = frontLeftDelta + frontRightDelta
                    + backLeftDelta + backRightDelta;
            double strafeTickDelta = -frontLeftDelta + frontRightDelta
                    + backLeftDelta - backRightDelta;
            double imuDeltaRadians = normalizeRadians(fieldHeadingRadians - previousHeadingRadians);
            if (manualTurnCommand == 0.0 && strafeCommand == 0.0 && forwardCommand > 0.0) {
                forwardTicks += forwardTickDelta;
            } else if (manualTurnCommand == 0.0 && strafeCommand == 0.0 && forwardCommand < 0.0) {
                reverseTicks -= forwardTickDelta;
            } else if (manualTurnCommand == 0.0 && forwardCommand == 0.0 && strafeCommand < 0.0) {
                leftStrafeTicks -= strafeTickDelta;
            } else if (manualTurnCommand == 0.0 && forwardCommand == 0.0 && strafeCommand > 0.0) {
                rightStrafeTicks += strafeTickDelta;
            }

            // Pure manual turns keep translation and heading-hold corrections out of calibration.
            if (forwardCommand == 0.0 && strafeCommand == 0.0 && manualTurnCommand != 0.0) {
                signedTurnTicks += turnTickDelta;
                totalImuRadians += imuDeltaRadians;
                if (manualTurnCommand > 0.0) {
                    clockwiseImuRadians -= imuDeltaRadians;
                } else {
                    counterclockwiseImuRadians += imuDeltaRadians;
                }
                // Per-loop regression lets CW and CCW samples reinforce instead of canceling.
                if (Math.abs(turnTickDelta) >= 2.0
                        && Math.abs(imuDeltaRadians) >= Math.toRadians(0.15)) {
                    turnFitNumerator += turnTickDelta * imuDeltaRadians;
                    turnFitDenominator += turnTickDelta * turnTickDelta;
                    turnFitHeadingSquared += imuDeltaRadians * imuDeltaRadians;
                    totalAbsoluteImuRadians += Math.abs(imuDeltaRadians);
                }
            }
            previousFrontLeft = currentFrontLeft;
            previousFrontRight = currentFrontRight;
            previousBackLeft = currentBackLeft;
            previousBackRight = currentBackRight;
            previousHeadingRadians = fieldHeadingRadians;
        }

        double totalImuRadians() {
            return totalImuRadians;
        }

        double signedTurnTicks() {
            return signedTurnTicks;
        }

        double totalAbsoluteImuRadians() {
            return totalAbsoluteImuRadians;
        }

        double forwardTicks() { return forwardTicks; }
        double reverseTicks() { return reverseTicks; }
        double leftStrafeTicks() { return leftStrafeTicks; }
        double rightStrafeTicks() { return rightStrafeTicks; }
        double clockwiseImuRadians() { return clockwiseImuRadians; }
        double counterclockwiseImuRadians() { return counterclockwiseImuRadians; }

        double suggestedScale() {
            if (totalAbsoluteImuRadians
                    < PedroPathingConfig.CHECK_MIN_TURN_CALIBRATION_RADIANS
                    || turnFitDenominator < 1.0) {
                return Double.NaN;
            }
            return (PedroPathingConfig.ROBOT_WIDTH_INCHES + PedroPathingConfig.ROBOT_LENGTH_INCHES)
                    * turnFitNumerator / turnFitDenominator;
        }

        double fitR2() {
            if (turnFitDenominator < 1.0 || turnFitHeadingSquared <= 0.0) {
                return Double.NaN;
            }
            return turnFitNumerator * turnFitNumerator
                    / (turnFitDenominator * turnFitHeadingSquared);
        }
    }
}
