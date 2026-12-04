package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/** Turret: profiled Flower positions, direct Limelight tracking, and direct manual power. */
public final class Turret {
    private static final double ZERO_POWER_FLOAT_BELOW_DEG_PER_SEC = 0.5;
    private static final double ZERO_POWER_BRAKE_ABOVE_DEG_PER_SEC = 1.0;

    private final RobotHardware robot;
    private double targetDegrees;
    private boolean tagVisible;
    private int lastTagId = -1;
    private double lastTx;
    private String limelightStatus = "not checked yet";
    private double lastPowerRequest;
    private DcMotor.ZeroPowerBehavior zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE;
    /** True after an automatic move pushed without moving long enough to be treated as stalled. */
    private boolean stalled;
    private double stalledTargetDegrees;
    private double stalledErrorDegrees;
    private long stallStartNanos = -1L;
    private boolean profileInitialized;
    private double profilePositionDegrees;
    private double profileVelocityDegreesPerSecond;
    private long lastProfileUpdateNanos;
    private boolean manualPowerActive;
    private boolean limelightPowerActive;
    private boolean fieldPredictionActive;
    private double fieldTargetX;
    private double fieldTargetY;
    private long fieldTargetObservedNanos;
    private int fieldTargetId = -1;
    private boolean fieldTargetValid;
    private int activeTagMin = Integer.MIN_VALUE;
    private int activeTagMax = Integer.MIN_VALUE;

    public Turret(RobotHardware robot) {
        this.robot = robot;
        targetDegrees = TurretMath.boundTarget(degrees(), RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
    }

    public double degrees() {
        return TurretMath.ticksToDegrees(robot.turret.getCurrentPosition(),
                RobotConfig.TURRET_TICKS_PER_REVOLUTION);
    }

    /** Encoder velocity in turret-output degrees per second, signed like {@link #degrees()}. */
    public double measuredVelocityDegreesPerSecond() {
        double ticksPerRevolution = Math.max(1.0,
                Math.abs(RobotConfig.TURRET_TICKS_PER_REVOLUTION));
        return robot.turret.getVelocity() * 360.0 / ticksPerRevolution;
    }

    public double target() {
        return targetDegrees;
    }

    public void setTarget(double degrees) {
        limelightPowerActive = false;
        fieldPredictionActive = false;
        targetDegrees = TurretMath.boundTarget(degrees, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
    }

    /** True if the chosen tag was in the latest camera frame. */
    public boolean tagVisible() {
        return tagVisible;
    }

    public int lastTagId() {
        return lastTagId;
    }

    public double lastTx() {
        return lastTx;
    }

    /** Latest frame/filter diagnosis for Driver Station telemetry. */
    public String limelightStatus() {
        return limelightStatus;
    }

    /** Last normalized power sent to the turret motor, for tuning telemetry. */
    public double lastPowerRequest() {
        return lastPowerRequest;
    }

    /** True while automatic holding is switched off because the turret stopped moving under power. */
    public boolean stalled() {
        return stalled;
    }

    public String zeroPowerBehavior() {
        return zeroPowerBehavior.toString();
    }

    public boolean limelightPowerActive() {
        return limelightPowerActive;
    }

    public double profilePositionDegrees() {
        return profilePositionDegrees;
    }

    public double profileVelocityDegreesPerSecond() {
        return profileVelocityDegreesPerSecond;
    }

    /**
     * Drives the turret toward the goal tag using proportional motor power from its horizontal
     * camera error. A stale or missing target releases vision power and holds the current angle.
     *
     * @param minTagId lowest AprilTag ID to aim at (inclusive)
     * @param maxTagId highest AprilTag ID to aim at (inclusive)
     */
    public void trackTag(int minTagId, int maxTagId) {
        trackTag(minTagId, maxTagId, null, false);
    }

    /**
     * Tracks live Limelight error, and when enabled predicts the same target's turret angle from
     * drive encoder/IMU pose after the camera loses it.
     */
    public void trackTag(int minTagId, int maxTagId, FieldPoseEstimator fieldPose,
            boolean fieldAimEnabled) {
        if (minTagId != activeTagMin || maxTagId != activeTagMax) {
            fieldTargetValid = false;
            fieldTargetId = -1;
            activeTagMin = minTagId;
            activeTagMax = maxTagId;
        }
        tagVisible = false;
        if (robot.limelight == null) {
            handleMissingTag("Limelight not mapped", fieldPose, fieldAimEnabled);
            return;
        }
        LLResult result = robot.limelight.getLatestResult();
        if (result == null) {
            handleMissingTag("no camera result", fieldPose, fieldAimEnabled);
            return;
        }
        if (!result.isValid()) {
            handleMissingTag("camera result invalid", fieldPose, fieldAimEnabled);
            return;
        }
        double stalenessMs = result.getStaleness();
        if (stalenessMs > RobotConfig.LIMELIGHT_MAX_STALENESS_MS) {
            handleMissingTag("frame stale: " + (int) stalenessMs + " ms", fieldPose,
                    fieldAimEnabled);
            return;
        }

        List<LLResultTypes.FiducialResult> detections = result.getFiducialResults();
        if (detections == null || detections.isEmpty()) {
            handleMissingTag("valid frame; no fiducials detected", fieldPose, fieldAimEnabled);
            return;
        }

        LLResultTypes.FiducialResult best = null;
        StringBuilder detectedIds = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : detections) {
            int id = tag.getFiducialId();
            if (detectedIds.length() > 0) detectedIds.append(',');
            detectedIds.append(id);
            if (id < minTagId || id > maxTagId) continue;
            if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
        }
        if (best == null) {
            handleMissingTag("saw IDs [" + detectedIds + "] outside active range "
                    + minTagId + "-" + maxTagId, fieldPose, fieldAimEnabled);
            return;
        }
        if (fieldAimEnabled && fieldPose != null) rememberFieldTarget(best, fieldPose);
        tagVisible = true;
        lastTagId = best.getFiducialId();
        lastTx = best.getTargetXDegrees();
        limelightStatus = "saw IDs [" + detectedIds + "]; tracking " + lastTagId;
        manualPowerActive = false;
        fieldPredictionActive = false;
        limelightPowerActive = true;
        clearStall();
        profileInitialized = false;

        double deadband = Math.max(0.0, RobotConfig.LIMELIGHT_DIRECT_DEADBAND_DEGREES);
        double maxPower = clamp(RobotConfig.LIMELIGHT_DIRECT_MAX_POWER, 0.0, 1.0);
        double power = Math.abs(lastTx) <= deadband ? 0.0
                : clamp(lastTx * RobotConfig.LIMELIGHT_DIRECT_POWER_PER_DEGREE,
                        -maxPower, maxPower);
        applyPowerRequest(TurretMath.limitPower(power, degrees(),
                RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES));
    }

    private void handleMissingTag(String reason, FieldPoseEstimator fieldPose,
            boolean fieldAimEnabled) {
        double maxDropoutSeconds = Math.max(0.0, RobotConfig.FIELD_AIM_MAX_DROPOUT_SECONDS);
        boolean targetRecent = fieldTargetValid && (maxDropoutSeconds == 0.0
                || (System.nanoTime() - fieldTargetObservedNanos)
                <= maxDropoutSeconds * 1.0e9);
        if (fieldAimEnabled && fieldPose != null && targetRecent) {
            double predictedTarget = targetAngleToRememberedFieldPoint(fieldPose);
            if (Double.isFinite(predictedTarget)) {
                manualPowerActive = false;
                if (limelightPowerActive) profileInitialized = false;
                limelightPowerActive = false;
                fieldPredictionActive = true;
                targetDegrees = TurretMath.boundTarget(predictedTarget,
                        RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES);
                lastPowerRequest = 0.0;
                limelightStatus = reason + "; predicting tag " + fieldTargetId + " from pose";
                return;
            }
        }
        if (fieldTargetValid && !targetRecent) {
            fieldTargetValid = false;
            reason += "; pose prediction expired";
        }
        limelightStatus = reason + "; holding current angle";
        releaseLimelightPower();
    }

    /** Converts camera-relative tag position into the start-pose field frame. */
    private void rememberFieldTarget(LLResultTypes.FiducialResult tag,
            FieldPoseEstimator fieldPose) {
        Pose3D targetPose = tag.getTargetPoseCameraSpace();
        if (targetPose == null) return;
        Position cameraTarget = targetPose.getPosition().toUnit(DistanceUnit.INCH);
        // Limelight camera coordinates use +X right, +Y down, and +Z forward. Pitching the
        // optical axis up rotates some of camera-space +Y into robot-forward in the ground plane.
        double pitch = Math.toRadians(RobotConfig.LIMELIGHT_CAMERA_PITCH_UP_DEGREES);
        double targetRight = cameraTarget.x;
        double targetForward = cameraTarget.z * Math.cos(pitch)
                + cameraTarget.y * Math.sin(pitch);
        double cameraRange = Math.sqrt(cameraTarget.x * cameraTarget.x
                + cameraTarget.y * cameraTarget.y + cameraTarget.z * cameraTarget.z);
        if (!Double.isFinite(cameraRange) || targetForward <= 0.0
                || cameraRange < RobotConfig.LIMELIGHT_FIELD_TARGET_MIN_RANGE_INCHES
                || cameraRange > RobotConfig.LIMELIGHT_FIELD_TARGET_MAX_RANGE_INCHES) {
            return;
        }

        // Turret encoder-positive is clockwise; IMU-positive and camera yaw are counterclockwise.
        double turretHeading = fieldPose.headingRadians() - Math.toRadians(degrees());
        double cameraHeading = turretHeading
                + Math.toRadians(RobotConfig.LIMELIGHT_CAMERA_YAW_OFFSET_DEGREES);
        double turretCos = Math.cos(turretHeading);
        double turretSin = Math.sin(turretHeading);
        double cameraX = fieldPose.xForward()
                + RobotConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_INCHES * turretCos
                + RobotConfig.LIMELIGHT_CAMERA_RIGHT_OFFSET_INCHES * turretSin;
        double cameraY = fieldPose.yRight()
                - RobotConfig.LIMELIGHT_CAMERA_FORWARD_OFFSET_INCHES * turretSin
                + RobotConfig.LIMELIGHT_CAMERA_RIGHT_OFFSET_INCHES * turretCos;
        double observedX = cameraX + targetForward * Math.cos(cameraHeading)
                + targetRight * Math.sin(cameraHeading);
        double observedY = cameraY - targetForward * Math.sin(cameraHeading)
                + targetRight * Math.cos(cameraHeading);

        if (fieldTargetValid && fieldTargetId == tag.getFiducialId()) {
            // Damp pose noise for one sticker while letting the target move as its HIVE cell tips.
            fieldTargetX += (observedX - fieldTargetX) * 0.30;
            fieldTargetY += (observedY - fieldTargetY) * 0.30;
        } else {
            fieldTargetX = observedX;
            fieldTargetY = observedY;
        }
        fieldTargetId = tag.getFiducialId();
        fieldTargetValid = Double.isFinite(fieldTargetX) && Double.isFinite(fieldTargetY);
        fieldTargetObservedNanos = System.nanoTime();
    }

    /** Calculates the turret-relative bearing to the last field target using the current pose. */
    private double targetAngleToRememberedFieldPoint(FieldPoseEstimator fieldPose) {
        double dx = fieldTargetX - fieldPose.xForward();
        double dy = fieldTargetY - fieldPose.yRight();
        double heading = fieldPose.headingRadians();
        double forward = dx * Math.cos(heading) - dy * Math.sin(heading);
        double right = dx * Math.sin(heading) + dy * Math.cos(heading);
        if (!Double.isFinite(forward) || !Double.isFinite(right)
                || Math.hypot(forward, right) < 0.5) {
            return Double.NaN;
        }
        return Math.toDegrees(Math.atan2(right, forward))
                + RobotConfig.LIMELIGHT_CAMERA_YAW_OFFSET_DEGREES;
    }

    private void releaseLimelightPower() {
        if (!limelightPowerActive && !fieldPredictionActive) return;
        limelightPowerActive = false;
        fieldPredictionActive = false;
        double current = degrees();
        targetDegrees = TurretMath.boundTarget(current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        profilePositionDegrees = current;
        profileVelocityDegreesPerSecond = 0.0;
        profileInitialized = false;
        applyPowerRequest(0.0);
    }

    /** Applies joystick power directly to the turret motor, while enforcing encoder soft limits. */
    public void manualPower(double stick) {
        clearStall();
        manualPowerActive = true;
        limelightPowerActive = false;
        fieldPredictionActive = false;
        profileInitialized = false;
        double current = degrees();
        targetDegrees = TurretMath.boundTarget(current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        double powerCap = clamp(RobotConfig.TURRET_MANUAL_MAX_POWER, 0.0, 1.0);
        double power = clamp(stick, -1.0, 1.0) * powerCap;
        applyPowerRequest(TurretMath.limitPower(power, current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES));
    }

    /** Ends direct control and rebases the automatic hold target to the released position. */
    public void releaseManualPower() {
        if (!manualPowerActive) return;
        manualPowerActive = false;
        limelightPowerActive = false;
        fieldPredictionActive = false;
        double current = degrees();
        targetDegrees = TurretMath.boundTarget(current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        profilePositionDegrees = current;
        profileVelocityDegreesPerSecond = 0.0;
        profileInitialized = false;
        applyPowerRequest(0.0);
    }

    /** Drives every automatic target move with the acceleration-limited profile. */
    public void update() {
        if (manualPowerActive || limelightPowerActive) return;
        updateProfiled();
    }

    /**
     * Automatic motion: accelerate, cruise when distance permits, then brake using the remaining
     * stopping distance. Separate acceleration and braking rates let the turret build speed quickly
     * while starting to slow earlier for a precise stop. Position feedback follows the profile.
     */
    public void updateProfiled() {
        double current = degrees();
        long now = System.nanoTime();
        if (!profileInitialized) {
            profilePositionDegrees = current;
            profileVelocityDegreesPerSecond = 0.0;
            lastProfileUpdateNanos = now;
            profileInitialized = true;
        }

        double dt = (now - lastProfileUpdateNanos) / 1.0e9;
        lastProfileUpdateNanos = now;
        dt = Math.max(0.001, Math.min(0.05, dt));

        double maxVelocity = Math.max(1.0, Math.abs(
                RobotConfig.TURRET_PROFILE_MAX_VELOCITY_DEG_PER_SEC));
        double acceleration = Math.max(1.0, Math.abs(
                RobotConfig.TURRET_PROFILE_ACCEL_DEG_PER_SEC_SQ));
        double brakingAcceleration = Math.max(1.0, Math.abs(
                RobotConfig.TURRET_PROFILE_BRAKE_ACCEL_DEG_PER_SEC_SQ));
        double distanceRemaining = targetDegrees - profilePositionDegrees;
        double desiredVelocity = 0.0;
        if (Math.abs(distanceRemaining) > 0.01) {
            double stoppingVelocity = Math.sqrt(
                    2.0 * brakingAcceleration * Math.abs(distanceRemaining));
            desiredVelocity = Math.copySign(Math.min(maxVelocity, stoppingVelocity),
                    distanceRemaining);
        }

        double previousVelocity = profileVelocityDegreesPerSecond;
        boolean reversing = previousVelocity * desiredVelocity < 0.0;
        boolean slowing = Math.abs(desiredVelocity) < Math.abs(previousVelocity);
        double rateLimit = slowing || reversing ? brakingAcceleration : acceleration;
        profileVelocityDegreesPerSecond = moveToward(previousVelocity, desiredVelocity,
                rateLimit * dt);
        double averageVelocity = (previousVelocity + profileVelocityDegreesPerSecond) * 0.5;
        double nextProfilePosition = profilePositionDegrees + averageVelocity * dt;
        if (distanceRemaining == 0.0
                || distanceRemaining * (targetDegrees - nextProfilePosition) <= 0.0) {
            profilePositionDegrees = targetDegrees;
            profileVelocityDegreesPerSecond = 0.0;
        } else {
            profilePositionDegrees = nextProfilePosition;
        }

        double maxPower = Math.max(0.0, Math.min(1.0, RobotConfig.TURRET_MAX_POWER));
        double finalError = targetDegrees - current;
        double feedforward = profileVelocityDegreesPerSecond / maxVelocity * maxPower;
        // If inertia carries the turret past its target, the motion profile can still be moving
        // toward the old target. Do not let that stale feedforward cancel the position correction.
        if (feedforward * finalError <= 0.0) feedforward = 0.0;
        double profileError = profilePositionDegrees - current;
        double power = feedforward + profileError * RobotConfig.TURRET_KP;
        power = Math.max(-maxPower, Math.min(maxPower, power));

        if (Math.abs(finalError) <= Math.abs(RobotConfig.TURRET_TOLERANCE_DEGREES)
                && Math.abs(profileVelocityDegreesPerSecond) <= 1.0) {
            profilePositionDegrees = targetDegrees;
            profileVelocityDegreesPerSecond = 0.0;
            power = 0.0;
        } else if (Math.abs(finalError) > Math.abs(RobotConfig.TURRET_TOLERANCE_DEGREES)) {
            double floor = Math.min(Math.abs(RobotConfig.TURRET_MIN_POWER), maxPower);
            if (Math.abs(power) < floor) {
                power = Math.copySign(floor, power == 0.0 ? finalError : power);
            }
        }

        power = TurretMath.limitPower(power, current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        applyPowerRequest(applyStallCutoff(power, finalError));
    }

    /**
     * Stops an automatic move from pushing forever against something it cannot move: a hard
     * stop short of the target, backlash, or an error the minimum power keeps kicking at. It only
     * counts once the motion profile has finished, so a normal move is never cut while it starts.
     * Once stalled, power stays off until the target moves or the turret drifts
     * TURRET_STALL_RESUME_DEGREES from where it stalled.
     */
    private double applyStallCutoff(double power, double errorDegrees) {
        double resume = Math.max(0.1, Math.abs(RobotConfig.TURRET_STALL_RESUME_DEGREES));
        if (stalled) {
            boolean targetMoved = Math.abs(targetDegrees - stalledTargetDegrees) > resume;
            boolean drifted = Math.abs(errorDegrees - stalledErrorDegrees) > resume;
            if (!targetMoved && !drifted) return 0.0;
            clearStall();
        }
        boolean profileFinished = Math.abs(profileVelocityDegreesPerSecond) <= 1.0;
        double speed = Math.abs(measuredVelocityDegreesPerSecond());
        if (power == 0.0 || !profileFinished
                || speed >= RobotConfig.TURRET_STALL_VELOCITY_DEG_PER_SEC) {
            stallStartNanos = -1L;
            return power;
        }
        long now = System.nanoTime();
        if (stallStartNanos < 0L) {
            stallStartNanos = now;
            return power;
        }
        if ((now - stallStartNanos) / 1.0e9 < RobotConfig.TURRET_STALL_SECONDS) return power;
        stalled = true;
        stalledTargetDegrees = targetDegrees;
        stalledErrorDegrees = errorDegrees;
        stallStartNanos = -1L;
        return 0.0;
    }

    private void clearStall() {
        stalled = false;
        stallStartNanos = -1L;
    }

    /**
     * Keep braking while a zero-power command is still slowing the turret, then let it coast
     * once it is nearly stationary. This avoids holding the motor in BRAKE at rest without
     * sacrificing the stop after releasing a moving turret.
     */
    private void applyPowerRequest(double power) {
        lastPowerRequest = power;
        double speed = Math.abs(measuredVelocityDegreesPerSecond());
        DcMotor.ZeroPowerBehavior desired = DcMotor.ZeroPowerBehavior.BRAKE;
        if (Math.abs(power) <= 1.0e-4) {
            if (zeroPowerBehavior == DcMotor.ZeroPowerBehavior.FLOAT) {
                desired = speed > ZERO_POWER_BRAKE_ABOVE_DEG_PER_SEC
                        ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
            } else if (speed <= ZERO_POWER_FLOAT_BELOW_DEG_PER_SEC) {
                desired = DcMotor.ZeroPowerBehavior.FLOAT;
            }
        }
        if (zeroPowerBehavior != desired) {
            robot.turret.setZeroPowerBehavior(desired);
            zeroPowerBehavior = desired;
        }
        robot.turret.setPower(power);
    }

    private static double moveToward(double current, double target, double maxChange) {
        if (current < target) return Math.min(target, current + maxChange);
        return Math.max(target, current - maxChange);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public void stop() {
        clearStall();
        manualPowerActive = false;
        limelightPowerActive = false;
        fieldPredictionActive = false;
        profileInitialized = false;
        profileVelocityDegreesPerSecond = 0.0;
        applyPowerRequest(0.0);
    }
}
