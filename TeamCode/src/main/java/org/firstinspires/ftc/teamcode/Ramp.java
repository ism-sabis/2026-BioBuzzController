package org.firstinspires.ftc.teamcode;

/** Open-loop controls for the paired continuous-rotation flower-ramp servos. */
public final class Ramp {
    private final RobotHardware robot;
    private boolean deployed;
    private boolean moving;
    private boolean manualJogging;
    private boolean positionReferenced;
    private long moveStartedNanos;
    private int moveDirection;

    public Ramp(RobotHardware robot) {
        this.robot = robot;
        stop();
    }

    /** This is the requested state, not a measured position; the CRServos have no feedback. */
    public boolean isDeployed() {
        return deployed;
    }

    /** Starts a calibrated, timed move. Returns false until a duration has been measured. */
    public boolean toggle() {
        if (moving || !positionReferenced || RobotConfig.RAMP_MOVE_SECONDS <= 0.0) return false;
        deployed = !deployed;
        moveDirection = deployed ? 1 : -1;
        moveStartedNanos = System.nanoTime();
        moving = true;
        manualJogging = false;
        applyPower(moveDirection * Math.abs(RobotConfig.RAMP_MOVE_POWER));
        return true;
    }

    /** Runs the timed move until its configured duration expires. Call once per OpMode loop. */
    public void update() {
        if (!moving) {
            if (manualJogging) {
                manualJogging = false;
                applyPower(0.0);
            }
            return;
        }
        double elapsed = (System.nanoTime() - moveStartedNanos) / 1.0e9;
        if (elapsed >= RobotConfig.RAMP_MOVE_SECONDS) {
            moving = false;
            applyPower(0.0);
        } else {
            applyPower(moveDirection * Math.abs(RobotConfig.RAMP_MOVE_POWER));
        }
    }

    /** Direct, low-power jog for setting the ramp's reference and measuring its travel time. */
    public void jog(double power) {
        moving = false;
        double cap = RobotConfig.RAMP_JOG_MAX_POWER;
        double limited = Math.max(-cap, Math.min(cap, power));
        manualJogging = Math.abs(limited) > 1.0e-6;
        if (manualJogging) positionReferenced = false;
        applyPower(limited);
    }

    /** Records the operator-confirmed physical stow reference; this does not move the servos. */
    public void markStowed() {
        stop();
        deployed = false;
        positionReferenced = true;
    }

    public void stop() {
        moving = false;
        manualJogging = false;
        applyPower(0.0);
    }

    public String status() {
        if (moving) return deployed ? "moving toward level (timed)" : "moving toward stow (timed)";
        if (manualJogging) return "manual jog; position is open-loop";
        if (!positionReferenced) return "position unknown; place at stow and mark reference";
        if (RobotConfig.RAMP_MOVE_SECONDS <= 0.0) return "timed toggle disabled; calibrate duration";
        return deployed ? "level estimate (open-loop)" : "stow estimate (open-loop)";
    }

    static double clamp01(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }

    private void applyPower(double power) {
        // Left direction is reversed in RobotHardware to account for its mirrored mounting.
        robot.rampLeft.setPower(power);
        robot.rampRight.setPower(power);
    }
}
