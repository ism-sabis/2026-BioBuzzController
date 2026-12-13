package org.firstinspires.ftc.teamcode;

import com.pedropathing.geometry.Pose;
import com.pedropathing.ftc.localization.constants.DriveEncoderConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Starting point for the foam-tile drive-encoder localization check. */
public final class PedroPathingConfig {
    private PedroPathingConfig() { }

    /** Local test origin on the foam tile; Pedro heading 0 points along +X. */
    public static final Pose FOAM_TILE_START = new Pose(0.0, 0.0, 0.0);

    /** User-accepted forward/strafe measurement scales for current pose-based tracking. */
    public static final boolean DRIVE_SCALE_CALIBRATED = true;
    public static final double FORWARD_TICKS_TO_INCHES = 0.00769488;
    public static final double STRAFE_TICKS_TO_INCHES = 0.00665007;
    /** Default/limits for the manual power cap in Pedro Localization Check. */
    public static final double CHECK_DRIVE_POWER_DEFAULT = 0.15;
    public static final double CHECK_DRIVE_POWER_MIN = 0.05;
    public static final double CHECK_DRIVE_POWER_MAX = 1.0;
    public static final double CHECK_DRIVE_POWER_STEP = 0.05;
    public static final double CHECK_DRIVE_POWER_FINE_STEP = 0.01;
    public static final double CHECK_DRIVE_POWER_SLOW_OVERRIDE = 0.08;
    /** Pedro's positive heading and the check's field-heading convention are CCW-positive. */
    public static final double CHECK_IMU_HEADING_DIRECTION = -1.0;
    /** Proportional turn correction used by the check's optional IMU heading hold. */
    public static final double CHECK_HEADING_HOLD_GAIN_PER_DEGREE = 0.08;
    public static final double CHECK_HEADING_HOLD_MAX_TURN = 0.65;
    /** Show an IMU-derived turn-scale estimate after at least this much net rotation. */
    public static final double CHECK_MIN_TURN_CALIBRATION_RADIANS = Math.toRadians(30.0);
    /** Right drivetrain side factor for straight runs; the 0.95 default removes 5% of its power. */
    public static final double CHECK_RIGHT_SIDE_POWER_FACTOR_DEFAULT = 0.95;
    public static final double CHECK_RIGHT_SIDE_POWER_FACTOR_MIN = 0.70;
    public static final double CHECK_RIGHT_SIDE_POWER_FACTOR_MAX = 1.00;
    public static final double CHECK_RIGHT_SIDE_POWER_FACTOR_STEP = 0.01;
    public static final double CHECK_RIGHT_SIDE_POWER_FACTOR_FINE_STEP = 0.005;
    /** Inches per signed turn tick, derived from the accepted 360-degree encoder sample. */
    public static final double TURN_TICKS_TO_INCHES = 0.01456799;
    /** User-measured wheel-center spacings converted from millimeters to inches. */
    public static final double ROBOT_WIDTH_INCHES = 9.65945;
    public static final double ROBOT_LENGTH_INCHES = 10.08315;
    public static final double LEFT_FRONT_ENCODER_DIRECTION = 1.0;
    public static final double RIGHT_FRONT_ENCODER_DIRECTION = -1.0;
    public static final double LEFT_REAR_ENCODER_DIRECTION = 1.0;
    public static final double RIGHT_REAR_ENCODER_DIRECTION = -1.0;

    /** Initial power cap for the untuned follower; tune on the robot before competition. */
    public static final double AUTO_MAX_POWER = 0.50;
    public static final double AUTO_TIMEOUT_SECONDS = 28.0;
    /** Red Loading test: wheel-only heading ran opposite the robot's physical turn. */
    public static final double AUTO_TURN_DIRECTION = -1.0;

    /** Pedro's default follower gains and dynamics are starting values, not robot measurements. */
    public static Follower createFollower(HardwareMap hardwareMap) {
        MecanumConstants drive = new MecanumConstants()
                .leftFrontMotorName("frontLeft")
                .rightFrontMotorName("frontRight")
                .leftRearMotorName("backLeft")
                .rightRearMotorName("backRight")
                .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
                .rightFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
                .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
                .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE)
                .maxPower(AUTO_MAX_POWER);
        FollowerConstants follower = new FollowerConstants().automaticHoldEnd(false);
        return new FollowerBuilder(follower, hardwareMap)
                .setDrivetrain(new BioBuzzPedroMecanum(hardwareMap, drive))
                .driveEncoderLocalizer(autoDriveEncoderConstants())
                .build();
    }

    /** Correct the autonomous turn sign without changing the separate localization check. */
    public static DriveEncoderConstants autoDriveEncoderConstants() {
        return driveEncoderConstants().turnTicksToInches(
                AUTO_TURN_DIRECTION * TURN_TICKS_TO_INCHES);
    }

    public static DriveEncoderConstants driveEncoderConstants() {
        return new DriveEncoderConstants()
                .forwardTicksToInches(FORWARD_TICKS_TO_INCHES)
                .strafeTicksToInches(STRAFE_TICKS_TO_INCHES)
                .turnTicksToInches(TURN_TICKS_TO_INCHES)
                .robotWidth(ROBOT_WIDTH_INCHES)
                .robotLength(ROBOT_LENGTH_INCHES)
                // Pedro's Encoder also multiplies by each motor's configured direction. The
                // measured deltas require cancelling that extra reversal on the right side.
                .leftFrontEncoderDirection(LEFT_FRONT_ENCODER_DIRECTION)
                .rightFrontEncoderDirection(RIGHT_FRONT_ENCODER_DIRECTION)
                .leftRearEncoderDirection(LEFT_REAR_ENCODER_DIRECTION)
                .rightRearEncoderDirection(RIGHT_REAR_ENCODER_DIRECTION)
                .leftFrontMotorName("frontLeft")
                .rightFrontMotorName("frontRight")
                .leftRearMotorName("backLeft")
                .rightRearMotorName("backRight");
    }
}
