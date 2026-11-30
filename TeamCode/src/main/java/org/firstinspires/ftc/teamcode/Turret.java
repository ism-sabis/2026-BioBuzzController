package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

/** Turret: profiled Flower positions, direct Limelight tracking, and direct manual power. */
public final class Turret {
    private final RobotHardware robot;
    private double targetDegrees;
    private boolean tagVisible;
    private int lastTagId = -1;
    private double lastTx;
    private double lastPowerRequest;
    private boolean profileInitialized;
    private double profilePositionDegrees;
    private double profileVelocityDegreesPerSecond;
    private long lastProfileUpdateNanos;
    private boolean manualPowerActive;
    private boolean limelightPowerActive;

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

    /** Last normalized power sent to the turret motor, for tuning telemetry. */
    public double lastPowerRequest() {
        return lastPowerRequest;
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
        tagVisible = false;
        if (robot.limelight == null) {
            releaseLimelightPower();
            return;
        }
        LLResult result = robot.limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            releaseLimelightPower();
            return;
        }
        double stalenessMs = result.getStaleness();
        if (stalenessMs > RobotConfig.LIMELIGHT_MAX_STALENESS_MS) {
            releaseLimelightPower();
            return;
        }

        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < minTagId || id > maxTagId) continue;
            if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
        }
        if (best == null) {
            releaseLimelightPower();
            return;
        }
        tagVisible = true;
        lastTagId = best.getFiducialId();
        lastTx = best.getTargetXDegrees();
        manualPowerActive = false;
        limelightPowerActive = true;
        profileInitialized = false;

        double deadband = Math.max(0.0, RobotConfig.LIMELIGHT_DIRECT_DEADBAND_DEGREES);
        double maxPower = clamp(RobotConfig.LIMELIGHT_DIRECT_MAX_POWER, 0.0, 1.0);
        double power = Math.abs(lastTx) <= deadband ? 0.0
                : clamp(lastTx * RobotConfig.LIMELIGHT_DIRECT_POWER_PER_DEGREE,
                        -maxPower, maxPower);
        lastPowerRequest = TurretMath.limitPower(power, degrees(),
                RobotConfig.TURRET_MIN_DEGREES, RobotConfig.TURRET_MAX_DEGREES);
        robot.turret.setPower(lastPowerRequest);
    }

    private void releaseLimelightPower() {
        if (!limelightPowerActive) return;
        limelightPowerActive = false;
        double current = degrees();
        targetDegrees = TurretMath.boundTarget(current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        profilePositionDegrees = current;
        profileVelocityDegreesPerSecond = 0.0;
        profileInitialized = false;
        lastPowerRequest = 0.0;
        robot.turret.setPower(lastPowerRequest);
    }

    /** Applies joystick power directly to the turret motor, while enforcing encoder soft limits. */
    public void manualPower(double stick) {
        manualPowerActive = true;
        limelightPowerActive = false;
        profileInitialized = false;
        double current = degrees();
        targetDegrees = TurretMath.boundTarget(current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        double powerCap = clamp(RobotConfig.TURRET_MANUAL_MAX_POWER, 0.0, 1.0);
        double power = clamp(stick, -1.0, 1.0) * powerCap;
        lastPowerRequest = TurretMath.limitPower(power, current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        robot.turret.setPower(lastPowerRequest);
    }

    /** Ends direct control and rebases the automatic hold target to the released position. */
    public void releaseManualPower() {
        if (!manualPowerActive) return;
        manualPowerActive = false;
        limelightPowerActive = false;
        double current = degrees();
        targetDegrees = TurretMath.boundTarget(current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        profilePositionDegrees = current;
        profileVelocityDegreesPerSecond = 0.0;
        profileInitialized = false;
        lastPowerRequest = 0.0;
        robot.turret.setPower(lastPowerRequest);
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

        lastPowerRequest = TurretMath.limitPower(power, current, RobotConfig.TURRET_MIN_DEGREES,
                RobotConfig.TURRET_MAX_DEGREES);
        robot.turret.setPower(lastPowerRequest);
    }

    private static double moveToward(double current, double target, double maxChange) {
        if (current < target) return Math.min(target, current + maxChange);
        return Math.max(target, current - maxChange);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public void stop() {
        manualPowerActive = false;
        limelightPowerActive = false;
        profileInitialized = false;
        profileVelocityDegreesPerSecond = 0.0;
        lastPowerRequest = 0.0;
        robot.turret.setPower(lastPowerRequest);
    }
}
