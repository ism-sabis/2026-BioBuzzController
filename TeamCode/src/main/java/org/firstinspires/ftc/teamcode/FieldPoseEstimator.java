package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Integrates drive-wheel encoder deltas for field translation and uses the IMU for heading.
 * Coordinates are local to the TeleOp start pose: +X is the direction the robot faces at start,
 * and +Y is to its right. Distances are inches only after Pedro's drive scales are calibrated.
 */
public final class FieldPoseEstimator {
    private final RobotHardware robot;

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
        this.robot = robot;
    }

    /** Resets the local origin and snapshots encoders after the TeleOp heading reset. */
    public void reset() {
        previousFrontLeft = robot.frontLeft.getCurrentPosition();
        previousFrontRight = robot.frontRight.getCurrentPosition();
        previousBackLeft = robot.backLeft.getCurrentPosition();
        previousBackRight = robot.backRight.getCurrentPosition();
        startYawRadians = robot.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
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

        int frontLeft = robot.frontLeft.getCurrentPosition();
        int frontRight = robot.frontRight.getCurrentPosition();
        int backLeft = robot.backLeft.getCurrentPosition();
        int backRight = robot.backRight.getCurrentPosition();

        double frontLeftDelta = pedroNormalizedDelta(frontLeft - previousFrontLeft,
                robot.frontLeft, PedroPathingConfig.LEFT_FRONT_ENCODER_DIRECTION);
        double frontRightDelta = pedroNormalizedDelta(frontRight - previousFrontRight,
                robot.frontRight, PedroPathingConfig.RIGHT_FRONT_ENCODER_DIRECTION);
        double backLeftDelta = pedroNormalizedDelta(backLeft - previousBackLeft,
                robot.backLeft, PedroPathingConfig.LEFT_REAR_ENCODER_DIRECTION);
        double backRightDelta = pedroNormalizedDelta(backRight - previousBackRight,
                robot.backRight, PedroPathingConfig.RIGHT_REAR_ENCODER_DIRECTION);
        previousFrontLeft = frontLeft;
        previousFrontRight = frontRight;
        previousBackLeft = backLeft;
        previousBackRight = backRight;

        // Keep the encoder directions and mecanum sums identical to Pedro's DriveEncoderLocalizer.
        double forwardTicks = frontLeftDelta + frontRightDelta + backLeftDelta + backRightDelta;
        double strafeTicks = -frontLeftDelta + frontRightDelta + backLeftDelta - backRightDelta;
        double forward = forwardTicks * PedroPathingConfig.FORWARD_TICKS_TO_INCHES;
        double strafe = strafeTicks * PedroPathingConfig.STRAFE_TICKS_TO_INCHES;

        double yaw = robot.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double heading = wrapRadians(yaw - startYawRadians);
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
        double yaw = robot.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        return wrapRadians(yaw - startYawRadians);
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
