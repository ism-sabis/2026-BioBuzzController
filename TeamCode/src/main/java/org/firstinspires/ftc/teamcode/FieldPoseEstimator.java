package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Integrates drive-wheel encoder deltas for field translation and uses the IMU for heading.
 * Coordinates are local to the TeleOp start pose: +X is the direction the robot faces at start,
 * and +Y is to its right. Distances are inches only after Pedro's drive scales are calibrated.
 */
public final class FieldPoseEstimator {
    private final DcMotor frontLeft;
    private final DcMotor frontRight;
    private final DcMotor backLeft;
    private final DcMotor backRight;
    private final IMU imu;
    private final double imuHeadingDirection;

    private int previousFrontLeft;
    private int previousFrontRight;
    private int previousBackLeft;
    private int previousBackRight;
    private double startYawRadians;
    private double previousHeadingRadians;
    private double xForward;
    private double yRight;
    private boolean initialized;

    public FieldPoseEstimator(RobotHardware robot) {
        this(robot.frontLeft, robot.frontRight, robot.backLeft, robot.backRight, robot.imu, 1.0);
    }

    /** Creates an estimator for callers that already mapped the drive motors and IMU. */
    public FieldPoseEstimator(DcMotorEx frontLeft, DcMotorEx frontRight,
                              DcMotorEx backLeft, DcMotorEx backRight, IMU imu,
                              double imuHeadingDirection) {
        if (imuHeadingDirection != 1.0 && imuHeadingDirection != -1.0) {
            throw new IllegalArgumentException("IMU heading direction must be +1 or -1");
        }
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.backLeft = backLeft;
        this.backRight = backRight;
        this.imu = imu;
        this.imuHeadingDirection = imuHeadingDirection;
    }

    /** Resets the local origin and snapshots encoders after the TeleOp heading reset. */
    public void reset() {
        previousFrontLeft = frontLeft.getCurrentPosition();
        previousFrontRight = frontRight.getCurrentPosition();
        previousBackLeft = backLeft.getCurrentPosition();
        previousBackRight = backRight.getCurrentPosition();
        startYawRadians = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        previousHeadingRadians = 0.0;
        xForward = 0.0;
        yRight = 0.0;
        initialized = true;
    }

    /** Integrates one fresh set of encoder readings using the IMU heading change. */
    public void update() {
        if (!initialized) {
            reset();
            return;
        }

        int frontLeftPosition = frontLeft.getCurrentPosition();
        int frontRightPosition = frontRight.getCurrentPosition();
        int backLeftPosition = backLeft.getCurrentPosition();
        int backRightPosition = backRight.getCurrentPosition();

        double frontLeftDelta = pedroNormalizedDelta(frontLeftPosition - previousFrontLeft,
                frontLeft, PedroPathingConfig.LEFT_FRONT_ENCODER_DIRECTION);
        double frontRightDelta = pedroNormalizedDelta(frontRightPosition - previousFrontRight,
                frontRight, PedroPathingConfig.RIGHT_FRONT_ENCODER_DIRECTION);
        double backLeftDelta = pedroNormalizedDelta(backLeftPosition - previousBackLeft,
                backLeft, PedroPathingConfig.LEFT_REAR_ENCODER_DIRECTION);
        double backRightDelta = pedroNormalizedDelta(backRightPosition - previousBackRight,
                backRight, PedroPathingConfig.RIGHT_REAR_ENCODER_DIRECTION);
        previousFrontLeft = frontLeftPosition;
        previousFrontRight = frontRightPosition;
        previousBackLeft = backLeftPosition;
        previousBackRight = backRightPosition;

        // Keep the encoder directions and mecanum sums identical to Pedro's DriveEncoderLocalizer.
        double forwardTicks = frontLeftDelta + frontRightDelta + backLeftDelta + backRightDelta;
        double strafeTicks = -frontLeftDelta + frontRightDelta + backLeftDelta - backRightDelta;
        double forward = forwardTicks * PedroPathingConfig.FORWARD_TICKS_TO_INCHES;
        double strafe = strafeTicks * PedroPathingConfig.STRAFE_TICKS_TO_INCHES;

        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double heading = wrapRadians(imuHeadingDirection * (yaw - startYawRadians));
        double headingChange = wrapRadians(heading - previousHeadingRadians);
        double midpointHeading = previousHeadingRadians + headingChange * 0.5;
        previousHeadingRadians = heading;

        // Convert robot-relative forward/right travel into the start-pose field axes.
        xForward += forward * Math.cos(midpointHeading)
                + strafe * Math.sin(midpointHeading);
        yRight += -forward * Math.sin(midpointHeading)
                + strafe * Math.cos(midpointHeading);
    }

    public double xForward() {
        return xForward;
    }

    public double yRight() {
        return yRight;
    }

    /** Current robot heading relative to its orientation when the local pose was reset. */
    public double headingRadians() {
        if (!initialized) return 0.0;
        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        return wrapRadians(imuHeadingDirection * (yaw - startYawRadians));
    }

    public boolean isCalibrated() {
        return PedroPathingConfig.DRIVE_SCALE_CALIBRATED;
    }

    public String positionUnits() {
        return isCalibrated() ? "in" : "uncalibrated drive units";
    }

    private static double pedroNormalizedDelta(double rawDelta, DcMotor motor,
                                               double encoderDirection) {
        double motorDirection = motor.getDirection() == DcMotor.Direction.FORWARD ? 1.0 : -1.0;
        return rawDelta * encoderDirection * motorDirection;
    }

    private static double wrapRadians(double angle) {
        while (angle >= Math.PI) angle -= Math.PI * 2.0;
        while (angle < -Math.PI) angle += Math.PI * 2.0;
        return angle;
    }
}
