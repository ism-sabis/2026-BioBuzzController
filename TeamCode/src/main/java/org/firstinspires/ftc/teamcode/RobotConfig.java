package org.firstinspires.ftc.teamcode;

/**
 * Bring-up settings for BioBuzz. Mechanism gains and servo positions are starting estimates and
 * must be tuned on the assembled robot before operating near the mechanism limits.
 * These fields are public so RobotTuning can adjust them live.
 */
public final class RobotConfig {
    private RobotConfig() { }

    // Temporary hardware bypasses. Set to true and rebuild when the mechanisms return.
    public static final boolean BACKBOARD_ENABLED = false;
    public static final boolean RAMP_ENABLED = false;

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
    /** Intermediate gear between the Axon overdrive and turret output gear. */
    public static final int TURRET_INTERMEDIATE_GEAR_TEETH = 50;
    public static final int TURRET_OUTPUT_GEAR_TEETH = 128;
    /** The intermediate 50T gear turns this many times per Axon output-shaft turn. */
    public static final double TURRET_SERVO_TO_INTERMEDIATE_GEAR_SPEED_RATIO = 3.2;
    /** Axon output-shaft turns per turret turn, including the 3.2:1 overdrive stage. */
    public static final double TURRET_AXON_TURNS_PER_TURRET_TURN =
            ((double) TURRET_OUTPUT_GEAR_TEETH / TURRET_INTERMEDIATE_GEAR_TEETH)
                    / TURRET_SERVO_TO_INTERMEDIATE_GEAR_SPEED_RATIO;
    /** Feedback voltage span for one Axon output-shaft revolution; verify against the sensor. */
    public static double TURRET_FEEDBACK_VOLTS_PER_AXON_REVOLUTION = 3.3;
    /** Maps feedback phase direction to turret angle; verify the sign during bring-up. */
    public static double TURRET_FEEDBACK_DIRECTION = -1.0;
    /** Maps positive turret motion to CR-servo command sign; verify during bring-up. */
    public static double TURRET_SERVO_COMMAND_DIRECTION = -1.0;
    /** User-confirmed turret travel from the startup zero: CCW is negative, CW is positive. */
    public static final double TURRET_PHYSICAL_MIN_DEGREES = -210.0;
    public static final double TURRET_PHYSICAL_MAX_DEGREES = 180.0;
    /** Software limits match the user-reported mechanical endpoints. */
    public static final double TURRET_LIMIT_MARGIN_DEGREES = 0.0;
    public static double TURRET_MIN_DEGREES =
            TURRET_PHYSICAL_MIN_DEGREES + TURRET_LIMIT_MARGIN_DEGREES;
    public static double TURRET_MAX_DEGREES =
            TURRET_PHYSICAL_MAX_DEGREES - TURRET_LIMIT_MARGIN_DEGREES;
    /** Flower macro target relative to the analog turret zero established at OpMode init. */
    public static double TURRET_FLOWER_DEGREES = 180.0;
    /** Shooter RPM selected by Gamepad 2 D-pad up while Flower mode is active. */
    public static double FLOWER_SHOOTER_UP_RPM = 2000.0;
    /** Shooter RPM selected by Gamepad 2 D-pad down while Flower mode is active. */
    public static double FLOWER_SHOOTER_DOWN_RPM = 1000.0;
    /** Starting P gain for the low-friction turret and 3.2:1 overdrive. */
    public static double TURRET_KP = 0.0040;
    /** No minimum-power kick: low friction should let small corrections move the turret. */
    public static double TURRET_MIN_POWER = 0.0;
    /** Output cap for aggressive profiled moves; reduce if motion overshoots. */
    public static double TURRET_MAX_POWER = 0.35;
    public static double TURRET_TOLERANCE_DEGREES = 0.5;
    /** Low-speed proportional gain used to actively resist drift at the home target. */
    public static double TURRET_HOME_HOLD_KP = 0.020;
    /** Small home-only deadband; narrower than the motion-arrival tolerance. */
    public static double TURRET_HOME_HOLD_DEADBAND_DEGREES = 0.2;
    /** Near-home region where gentle active hold replaces the automatic stall cutoff. */
    public static double TURRET_HOME_HOLD_RANGE_DEGREES = 6.0;
    /** Cap home corrections so small feedback changes do not cause sharp motion. */
    public static double TURRET_HOME_HOLD_MAX_POWER = 0.10;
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
    public static double TURRET_PROFILE_BRAKE_ACCEL_DEG_PER_SEC_SQ = 1080.0;
    /** Direct joystick power cap for manual turret control. */
    public static double TURRET_MANUAL_MAX_POWER = 0.15;
    /** Below this turret speed while powered (after the profile ends), it counts as not moving. */
    public static double TURRET_STALL_VELOCITY_DEG_PER_SEC = 3.0;
    /** Powered but not moving for this long: the automatic hold switches off. */
    public static double TURRET_STALL_SECONDS = 0.4;
    /** After a stall, holding resumes once the target or the turret moves this far. */
    public static double TURRET_STALL_RESUME_DEGREES = 3.0;

    // ---- Limelight aiming (camera is mounted on the turret and turns with it) ----
    /** Direct turret power per degree of Limelight tx; make negative if tracking turns away. */
    public static double LIMELIGHT_DIRECT_POWER_PER_DEGREE = -0.014;
    /** Vision output cap; reduce if the turret overshoots or oscillates. */
    public static double LIMELIGHT_DIRECT_MAX_POWER = 0.10;
    /** Minimum output outside the deadband to overcome the CR servo's command dead zone. */
    public static double LIMELIGHT_DIRECT_MIN_POWER = 0.06;
    /** Stop vision-driven movement inside this horizontal camera error. */
    public static double LIMELIGHT_DIRECT_DEADBAND_DEGREES = 1.5;
    /** Fraction of each same-target tx update blended into the filter; lower is smoother. */
    public static double LIMELIGHT_TX_FILTER_ALPHA = 0.30;
    /** Stronger smoothing for center-pair aim so pair/single-tag transitions do not twitch. */
    public static double LIMELIGHT_CENTER_TX_FILTER_ALPHA = 0.25;
    /** Reuse recent center-tag spacing this long to estimate the pair midpoint from one tag. */
    public static double LIMELIGHT_CENTER_PAIR_MEMORY_SECONDS = 1.0;
    /** Camera frames older than this are ignored. */
    public static double LIMELIGHT_MAX_STALENESS_MS = 250.0;
    /** Alliance-wide live-aim tag ranges; both HIVE groups stay eligible for reacquisition. */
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
    public static double LIMELIGHT_CAMERA_FORWARD_OFFSET_INCHES = -2.819;
    /** CAD glass-center offset at encoder zero; positive is robot-right. */
    public static double LIMELIGHT_CAMERA_RIGHT_OFFSET_INCHES = 0.0;
    /** Camera yaw at turret encoder zero; positive is counterclockwise from chassis-forward. */
    public static double LIMELIGHT_CAMERA_YAW_OFFSET_DEGREES = 180.0;
    /** Camera optical axis pitch above horizontal at turret encoder zero. */
    public static double LIMELIGHT_CAMERA_PITCH_UP_DEGREES = 90.0;
    /** Reject implausibly short/long camera-space tag range when recording a field target. */
    public static double LIMELIGHT_FIELD_TARGET_MIN_RANGE_INCHES = 4.0;
    public static double LIMELIGHT_FIELD_TARGET_MAX_RANGE_INCHES = 180.0;
    /** Optional pose-prediction timeout; 0 keeps predicting until a tag returns or HIVE changes. */
    public static double FIELD_AIM_MAX_DROPOUT_SECONDS = 0.0;
    /** Separate cap for pose/heading prediction after vision is lost. */
    public static double FIELD_AIM_MAX_POWER = 0.20;
    /** Direct position correction while predicting a lost target. */
    public static double FIELD_AIM_POWER_PER_DEGREE = 0.012;

    /** Reversible experiment: chassis yaws to Limelight while turret stays at init zero. */
    public static boolean LIMELIGHT_CHASSIS_AIM_ENABLED = false;
    /** Observed correction: positive camera tx commands counterclockwise chassis turn. */
    public static double LIMELIGHT_CHASSIS_TURN_DIRECTION = -1.0;
    public static double LIMELIGHT_CHASSIS_TURN_PER_DEGREE = 0.020;
    public static double LIMELIGHT_CHASSIS_TURN_MAX_POWER = 0.25;
    public static double LIMELIGHT_CHASSIS_TURN_MIN_POWER = 0.07;
    public static double LIMELIGHT_CHASSIS_TURN_DEADBAND_DEGREES = 1.5;

    // ---- Positional flower-ramp servos ----
    /** Drive gear attached to each ramp servo. */
    public static final int RAMP_DRIVE_GEAR_TEETH = 12;
    /** Ramp gear driven by the servo's drive gear. */
    public static final int RAMP_DRIVEN_GEAR_TEETH = 48;
    /** Desired movement of the 48-tooth ramp gear from stow to deployed. */
    public static final double RAMP_TARGET_OUTPUT_DEGREES = 115.0;
    /** Nominal full command travel for the new five-turn positional ramp servos. */
    public static final double RAMP_SERVO_RANGE_DEGREES = 1800.0;
    public static double RAMP_LEFT_STOW = 0.0;
    public static double RAMP_RIGHT_STOW = 0.0;
    /** Left direction is software-reversed in RobotHardware; use the same logical target on both. */
    public static double RAMP_RIGHT_LEVEL = RAMP_TARGET_OUTPUT_DEGREES
            * RAMP_DRIVEN_GEAR_TEETH / RAMP_DRIVE_GEAR_TEETH / RAMP_SERVO_RANGE_DEGREES;
    public static double RAMP_LEFT_LEVEL = RAMP_RIGHT_LEVEL;
    public static double GATE_CLOSED = 0.11;
    public static double GATE_OPEN = 0.38;
    /** Limit the hood to the tested range to avoid driving into its twitching upper endpoint. */
    public static final double HOOD_MIN_POSITION = 0.0;
    public static final double HOOD_MAX_POSITION = 0.6;
    /** Servo target for the hood at startup; 0 is down and 0.6 is the software maximum. */
    public static final double HOOD_DEFAULT_POSITION = 0.0;
    public static double HOOD_POSITION = HOOD_DEFAULT_POSITION;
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
    /** Nominal 6000 RPM motor-shaft target for velocity mode and tuning tests. */
    public static double LAUNCHER_TARGET_RPM = 6000.0;
    /** Both wheels must reach 98% of the selected RPM before feeding starts. */
    public static double LAUNCHER_READY_RPM_FRACTION = 0.98;
    /** Cross-coupling gain reduces the faster wheel request and raises the slower wheel request. */
    public static double LAUNCHER_SYNC_KP = 0.5;
    /** Cap wheel balancing correction so both remain near the selected RPM target. */
    public static double LAUNCHER_SYNC_MAX_CORRECTION_FRACTION = 0.05;
    /** Full-power capture time used to learn each flywheel's attainable RPM. */
    public static double LAUNCHER_MAX_POWER_CAPTURE_SECONDS = 2.0;
    /** Target fraction of the slower wheel's measured full-power RPM after the capture period. */
    public static double LAUNCHER_MAX_POWER_TARGET_FRACTION = 0.90;
    /** Set true to replace the hub's default velocity PIDF with the four values below. */
    public static boolean LAUNCHER_CUSTOM_PIDF = false;
    public static double LAUNCHER_P = 10.0;
    public static double LAUNCHER_I = 3.0;
    public static double LAUNCHER_D = 0.0;
    public static double LAUNCHER_F = 0.0;

    // ---- Feeding ----
    public static double FEED_OPEN_SECONDS = 0.22;
    public static double FEED_GAP_SECONDS = 0.16;
    /** Intake power used for manual controls and both motors during timed feed pulses. */
    public static double INTAKE_POWER = 0.80;

    // ---- Flower lockout ----
    public static boolean FLOWER_LOCKOUT_ENABLED = false;
    public static double TELEOP_DURATION_SECONDS = 120.0;
    public static double FLOWER_UNLOCK_REMAINING_SECONDS = 60.0;
}
