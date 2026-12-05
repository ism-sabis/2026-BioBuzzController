package org.firstinspires.ftc.teamcode;

/**
 * Bring-up settings for BioBuzz. Encoder counts and servo positions are starting estimates and
 * must be calibrated on the assembled robot before operating near the mechanism limits.
 * These fields are public so RobotTuning can adjust them live.
 */
public final class RobotConfig {
    private RobotConfig() { }

    // ---- Drive ----
    /** Stick movement smaller than this is ignored so a worn stick does not creep the robot. */
    public static double STICK_DEADBAND = 0.05;
    /** Drive speed multiplier while Gamepad 1 right bumper is held. */
    public static double DRIVE_SLOW_SCALE = 0.40;

    // ---- Odometry pods (one forward pod, one strafe pod, mounted 90 degrees apart) ----
    // A pod has no motor of its own: its cable plugs into the encoder port of an existing motor.
    // Put that motor's configuration name here (for example "frontLeft"). Leave "" until the
    // ports are decided; the robot runs without odometry while these are empty.
    public static String FORWARD_POD_MOTOR_NAME = "";
    public static String STRAFE_POD_MOTOR_NAME = "";

    // ---- Backboard slide ----
    public static int SLIDE_MAX_TICKS = 1840;
    public static int SLIDE_FLOWER_TICKS = 1840;
    public static double SLIDE_KP = 0.0030;
    public static double SLIDE_MAX_POWER = 0.65;
    public static double SLIDE_MANUAL_POWER = 0.45;
    public static int SLIDE_TOLERANCE_TICKS = 8;
    /** Within this home band, a home target coasts without position-hold corrections. */
    public static int SLIDE_HOME_POWER_OFF_TICKS = 100;
    /** Use FLOAT through most of travel; engage BRAKE in the top section. */
    public static int SLIDE_BRAKE_ENGAGE_TICKS = 1500;
    /** Hysteresis prevents brake mode chatter around the engage threshold. */
    public static int SLIDE_BRAKE_RELEASE_TICKS = 1450;
    /** Below this encoder speed while powered, the slide counts as not moving. */
    public static double SLIDE_STALL_VELOCITY_TICKS_PER_SEC = 30.0;
    /** Powered but not moving for this long: the position hold switches off. */
    public static double SLIDE_STALL_SECONDS = 0.4;
    /** After a stall, the hold comes back once the slide drifts this far or the target changes. */
    public static int SLIDE_STALL_RESUME_TICKS = 60;

    // ---- Turret ----
    /** Calibrated: the prior scale showed 64 degrees over a measured 90-degree move. */
    public static double TURRET_TICKS_PER_REVOLUTION = 1274.5;
    /** User-reported mechanical travel measured from home: CCW is negative, CW is positive. */
    public static final double TURRET_PHYSICAL_MIN_DEGREES = -210.0;
    public static final double TURRET_PHYSICAL_MAX_DEGREES = 180.0;
    /** Software limits match the user-reported mechanical endpoints. */
    public static final double TURRET_LIMIT_MARGIN_DEGREES = 0.0;
    public static double TURRET_MIN_DEGREES =
            TURRET_PHYSICAL_MIN_DEGREES + TURRET_LIMIT_MARGIN_DEGREES;
    public static double TURRET_MAX_DEGREES =
            TURRET_PHYSICAL_MAX_DEGREES - TURRET_LIMIT_MARGIN_DEGREES;
    /** Flower macro target relative to the turret encoder zero established at home. */
    public static double TURRET_FLOWER_DEGREES = 180.0;
    public static double TURRET_KP = 0.0058;
    /** Measured initial breakaway value; verify it remains reliable in both directions. */
    public static double TURRET_MIN_POWER = 0.08;
    public static double TURRET_MAX_POWER = 1.0;
    public static double TURRET_TOLERANCE_DEGREES = 0.5;
    /** Small relative target step used by BioBuzz Tuning for proportional-response checks. */
    public static double TURRET_TEST_STEP_DEGREES = 1.0;
    /** R2+Circle test amplitude; 210 reaches the inset targets near both asymmetric limits. */
    public static double TURRET_TEST_FLIP_DEGREES = 210.0;
    /** Keep the wide flip-test targets clear of hard stops while diagnosing overrun. */
    public static final double TURRET_TEST_LIMIT_MARGIN_DEGREES = 60.0;
    /** Maximum reference speed for every automatic and joystick-targeted turret move. */
    public static double TURRET_PROFILE_MAX_VELOCITY_DEG_PER_SEC = 360.0;
    /** Acceleration limit for the turret's speed-up phase, in degrees per second squared. */
    public static double TURRET_PROFILE_ACCEL_DEG_PER_SEC_SQ = 720.0;
    /** Lower braking acceleration gives the turret more distance to shed momentum before a target. */
    public static double TURRET_PROFILE_BRAKE_ACCEL_DEG_PER_SEC_SQ = 190.0;
    /** Power cap for direct joystick control of the turret motor. */
    public static double TURRET_MANUAL_MAX_POWER = 0.4;
    /** Below this turret speed while powered (after the profile ends), it counts as not moving. */
    public static double TURRET_STALL_VELOCITY_DEG_PER_SEC = 3.0;
    /** Powered but not moving for this long: the automatic hold switches off. */
    public static double TURRET_STALL_SECONDS = 0.4;
    /** After a stall, holding resumes once the target or the turret moves this far. */
    public static double TURRET_STALL_RESUME_DEGREES = 3.0;

    // ---- Limelight aiming (camera is mounted on the turret and turns with it) ----
    /** Direct turret power per degree of Limelight tx; make negative if tracking turns away. */
    public static double LIMELIGHT_DIRECT_POWER_PER_DEGREE = 0.04;
    /** Starting cap for Limelight tracking power; tune with the turret area clear. */
    public static double LIMELIGHT_DIRECT_MAX_POWER = 0.25;
    /** Stop vision-driven movement inside this horizontal camera error. */
    public static double LIMELIGHT_DIRECT_DEADBAND_DEGREES = 1.0;
    /** Camera frames older than this are ignored. */
    public static double LIMELIGHT_MAX_STALENESS_MS = 250.0;
    /** Optional extra ID filters; the active HIVE group is selected separately below. */
    public static int RED_TAG_MIN_ID = 30;
    public static int RED_TAG_MAX_ID = 37;
    public static int BLUE_TAG_MIN_ID = 38;
    public static int BLUE_TAG_MAX_ID = 45;
    public static int RED_SCORING_TAG_MIN_ID = 30;
    public static int RED_SCORING_TAG_MAX_ID = 33;
    public static int RED_AUDIENCE_TAG_MIN_ID = 34;
    public static int RED_AUDIENCE_TAG_MAX_ID = 37;
    public static int BLUE_AUDIENCE_TAG_MIN_ID = 38;
    public static int BLUE_AUDIENCE_TAG_MAX_ID = 41;
    public static int BLUE_SCORING_TAG_MIN_ID = 42;
    public static int BLUE_SCORING_TAG_MAX_ID = 45;
    public static int RED_LIMELIGHT_PIPELINE = 0;
    public static int BLUE_LIMELIGHT_PIPELINE = 0;

    /** Pose-based Limelight dropout prediction and midpoint HIVE switching. */
    public static boolean FIELD_AIM_ENABLED = true;
    public static boolean LIMELIGHT_CAMERA_TRANSFORM_CALIBRATED = true;
    /** Distance in inches from the TeleOp start pose to the field midpoint, along start-forward. */
    public static double FIELD_MIDPOINT_FROM_START_INCHES = 72.0;
    /** The two HIVE groups switch only after clearing this distance around the midpoint. */
    public static double HIVE_SWITCH_HYSTERESIS_INCHES = 8.0;
    /** CAD glass-center offset at encoder zero; negative means behind the turret axis. */
    public static double LIMELIGHT_CAMERA_FORWARD_OFFSET_INCHES = -3.428;
    /** CAD glass-center offset at encoder zero; positive is robot-right. */
    public static double LIMELIGHT_CAMERA_RIGHT_OFFSET_INCHES = 0.0;
    /** Camera yaw at turret encoder zero; positive is counterclockwise from chassis-forward. */
    public static double LIMELIGHT_CAMERA_YAW_OFFSET_DEGREES = 180.0;
    /** Camera optical axis pitch above horizontal at turret encoder zero. */
    public static double LIMELIGHT_CAMERA_PITCH_UP_DEGREES = 45.0;
    /** Reject implausibly short/long camera-space tag range when recording a field target. */
    public static double LIMELIGHT_FIELD_TARGET_MIN_RANGE_INCHES = 4.0;
    public static double LIMELIGHT_FIELD_TARGET_MAX_RANGE_INCHES = 180.0;
    /** Optional pose-prediction timeout; 0 keeps predicting until a tag returns or HIVE changes. */
    public static double FIELD_AIM_MAX_DROPOUT_SECONDS = 0.0;

    // ---- Positional flower-ramp servos ----
    /** Drive gear attached to each ramp servo. */
    public static final int RAMP_DRIVE_GEAR_TEETH = 12;
    /** Ramp gear driven by the servo's drive gear. */
    public static final int RAMP_DRIVEN_GEAR_TEETH = 48;
    /** Desired movement of the 48-tooth ramp gear from stow to deployed. */
    public static final double RAMP_TARGET_OUTPUT_DEGREES = 75.0;
    /** Configured positional servo travel from command 0.0 to 1.0. */
    public static final double RAMP_SERVO_RANGE_DEGREES = 300.0;
    public static double RAMP_LEFT_STOW = 0.0;
    public static double RAMP_RIGHT_STOW = 0.0;
    /** Left direction is software-reversed in RobotHardware; use the same logical target on both. */
    public static double RAMP_RIGHT_LEVEL = RAMP_TARGET_OUTPUT_DEGREES
            * RAMP_DRIVEN_GEAR_TEETH / RAMP_DRIVE_GEAR_TEETH / RAMP_SERVO_RANGE_DEGREES;
    public static double RAMP_LEFT_LEVEL = RAMP_RIGHT_LEVEL;
    public static double GATE_CLOSED = 0.11;
    public static double GATE_OPEN = 0.38;
    /** Current software-limited hood servo range; narrow after checking mechanical travel. */
    public static final double HOOD_MIN_POSITION = 0.0;
    public static final double HOOD_MAX_POSITION = 1.0;
    /** Servo target for the hood: 0 is fully down and 1 is fully up. */
    public static double HOOD_POSITION = 1.0;
    /** Hood position change per control loop at full stick in TeleOp and Tuning. */
    public static final double HOOD_MANUAL_RATE_PER_LOOP = 0.012;

    public static double clampHoodPosition(double position) {
        return Math.max(HOOD_MIN_POSITION, Math.min(HOOD_MAX_POSITION, position));
    }

    // ---- Launcher ----
    /** Encoder ticks per revolution of the bare motor shaft (28 for goBILDA Yellow Jacket). */
    public static double LAUNCHER_TICKS_PER_REVOLUTION = 28.0;
    /**
     * Gearbox ratio between the motor shaft and the launcher wheel. 1.0 means every RPM number
     * below is motor-shaft RPM. Set it to the real ratio (for example 3.7) to work in wheel RPM.
     */
    public static double LAUNCHER_GEAR_RATIO = 1.0;
    /** Nominal 6000 RPM motor-shaft free-speed test target; run with the wheel clear and unloaded. */
    public static double LAUNCHER_TARGET_RPM = 6000.0;
    /** Robot Tuning diagnostic only; TeleOp feed timing does not use this RPM threshold. */
    public static double LAUNCHER_READY_RPM_FRACTION = 0.95;
    /** Set true to replace the hub's default velocity PIDF with the four values below. */
    public static boolean LAUNCHER_CUSTOM_PIDF = false;
    public static double LAUNCHER_P = 10.0;
    public static double LAUNCHER_I = 3.0;
    public static double LAUNCHER_D = 0.0;
    public static double LAUNCHER_F = 0.0;

    // ---- Feeding ----
    /** Open-loop launcher spin-up time before the first feed pulse; adjustable in Robot Tuning. */
    public static double FEED_SPINUP_SECONDS = 0.5;
    public static double FEED_OPEN_SECONDS = 0.22;
    public static double FEED_GAP_SECONDS = 0.16;
    /** Intake power used for manual D-pad control and timed feed pulses. */
    public static double INTAKE_POWER = 0.80;

    // ---- Flower lockout ----
    public static boolean FLOWER_LOCKOUT_ENABLED = false;
    public static double TELEOP_DURATION_SECONDS = 120.0;
    public static double FLOWER_UNLOCK_REMAINING_SECONDS = 60.0;
}
