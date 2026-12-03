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
 * Adjustable-power, manual check for the PedroPathing drive-encoder baseline. It does not follow paths.
 * An adjustable fixed left-side power factor compensates for drivetrain side-to-side mismatch.
 * Keep power low enough to prevent wheel slip while measuring the foam-tile scales.
 * The pose uses provisional inch scales; pose-based features stay disabled until repeated checks.
 */
@TeleOp(name = "Pedro Localization Check", group = "BioBuzz Test")
public final class PedroLocalizationCheck extends LinearOpMode {
    private DcMotorEx frontLeft;
    private DcMotorEx frontRight;
    private DcMotorEx backLeft;
    private DcMotorEx backRight;
    private IMU imu;
    private double drivePowerCap = PedroPathingConfig.CHECK_DRIVE_POWER_DEFAULT;
    private double leftSidePowerFactor = PedroPathingConfig.CHECK_LEFT_SIDE_POWER_FACTOR_DEFAULT;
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

        try {
            DriveEncoderLocalizer localizer = new DriveEncoderLocalizer(hardwareMap,
                    PedroPathingConfig.driveEncoderConstants(), PedroPathingConfig.FOAM_TILE_START);
            int frontLeftStartTicks = frontLeft.getCurrentPosition();
            int frontRightStartTicks = frontRight.getCurrentPosition();
            int backLeftStartTicks = backLeft.getCurrentPosition();
            int backRightStartTicks = backRight.getCurrentPosition();
            telemetry.addLine("Provisional-scale Pedro check; no autonomous path is running.");
            telemetry.addLine("Start at foam-tile origin facing Pedro +X; provisional scales are in inches, pose features stay disabled.");
            telemetry.addLine("Forward/strafe scales are provisional; turn scale is disabled until measured.");
            telemetry.addLine("IMU heading is displayed; Pedro pose heading remains uncalibrated.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) return;
            imu.resetYaw();
            while (opModeIsActive()) {
                boolean trimResetChord = gamepad1.start && gamepad1.y;
                double forward = (gamepad1.y && !trimResetChord ? 1.0 : 0.0)
                        - (gamepad1.a ? 1.0 : 0.0);
                double strafe = (gamepad1.b ? 1.0 : 0.0) - (gamepad1.x ? 1.0 : 0.0);
                double turn = MecanumMath.deadband(gamepad1.right_stick_x,
                        RobotConfig.STICK_DEADBAND);
                updateTuning();
                boolean straightDrive = forward != 0.0 && strafe == 0.0 && turn == 0.0;
                double[] powers = MecanumMath.wheelPowers(forward, strafe, turn);
                if (straightDrive) {
                    powers[0] *= leftSidePowerFactor;
                    powers[2] *= leftSidePowerFactor;
                }
                double driveScale = gamepad1.left_bumper
                        ? Math.min(drivePowerCap, PedroPathingConfig.CHECK_DRIVE_POWER_SLOW_OVERRIDE)
                        : drivePowerCap;
                setDrivePowers(powers, driveScale);

                localizer.update();
                Pose pose = localizer.getPose();
                telemetry.addData("Scale", PedroPathingConfig.DRIVE_SCALE_CALIBRATED
                        ? "calibrated" : "PROVISIONAL (inches; pose features disabled)");
                telemetry.addData("Pedro pose", "x=%.1f y=%.1f in; heading=%.1f deg",
                        pose.getX(), pose.getY(),
                        Math.toDegrees(pose.getHeading()));
                telemetry.addData("Wheel ticks since init", "FL %d  FR %d  BL %d  BR %d",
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
                telemetry.addData("Turn scale", PedroPathingConfig.TURN_TICKS_TO_INCHES == 0.0
                        ? "DISABLED (not calibrated)" : "enabled");
                telemetry.addLine("Triangle forward; X backward; Square left; Circle right; right stick X turns.");
                telemetry.addData("Drive power cap", "set %.0f%%, active %.0f%%",
                        drivePowerCap * 100.0, driveScale * 100.0);
                telemetry.addData("IMU heading", "%.1f deg", fieldHeadingDegrees());
                telemetry.addData("Left side trim", "x %.3f (%d%% reduction)%s",
                        leftSidePowerFactor,
                        (int) Math.round((1.0 - leftSidePowerFactor) * 100.0),
                        straightDrive ? " ACTIVE" : " (straight only)");
                telemetry.addLine("D-pad up/down adjusts power 5%; hold L3 for 1%; Share/Back resets to 15%.");
                telemetry.addLine("Hold R1 + D-pad left/right to reduce/increase left factor by 0.01; hold L3 for 0.005.");
                telemetry.addLine("Options + Triangle resets left factor to 0.950.");
                telemetry.addLine("Power range is 5-100%; high power can cause wheel slip and spoil distance readings.");
                telemetry.addLine("Hold Gamepad 1 LB to temporarily cap power at 8%.");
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
        double step = gamepad1.left_stick_button
                ? PedroPathingConfig.CHECK_DRIVE_POWER_FINE_STEP
                : PedroPathingConfig.CHECK_DRIVE_POWER_STEP;
        double trimStep = gamepad1.left_stick_button
                ? PedroPathingConfig.CHECK_LEFT_SIDE_POWER_FACTOR_FINE_STEP
                : PedroPathingConfig.CHECK_LEFT_SIDE_POWER_FACTOR_STEP;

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
            leftSidePowerFactor = Math.max(PedroPathingConfig.CHECK_LEFT_SIDE_POWER_FACTOR_MIN,
                    leftSidePowerFactor - trimStep);
        }
        if (trimIncrease && !previousTrimIncrease) {
            leftSidePowerFactor = Math.min(PedroPathingConfig.CHECK_LEFT_SIDE_POWER_FACTOR_MAX,
                    leftSidePowerFactor + trimStep);
        }
        if (trimReset && !previousTrimReset) {
            leftSidePowerFactor = PedroPathingConfig.CHECK_LEFT_SIDE_POWER_FACTOR_DEFAULT;
        }

        previousPowerUp = powerUp;
        previousPowerDown = powerDown;
        previousPowerReset = powerReset;
        previousTrimDecrease = trimDecrease;
        previousTrimIncrease = trimIncrease;
        previousTrimReset = trimReset;
    }

    /** Matches Drive's CCW-positive field convention despite the hub's opposite raw yaw sign. */
    private double fieldHeadingDegrees() {
        return normalizeDegrees(-imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
    }

    private static double normalizeDegrees(double degrees) {
        while (degrees > 180.0) degrees -= 360.0;
        while (degrees < -180.0) degrees += 360.0;
        return degrees;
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
}
