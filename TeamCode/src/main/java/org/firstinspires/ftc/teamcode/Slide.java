package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;

/** Backboard slide: goes to a target in encoder ticks, or follows a manual stick. */
public final class Slide {
    private final RobotHardware robot;
    private int targetTicks;
    private double lastPowerRequest;
    private DcMotor.ZeroPowerBehavior zeroPowerBehavior;
    /** True after the slide pushed without moving long enough to be treated as stalled. */
    private boolean stalled;
    private int stalledTarget;
    private int stalledErrorTicks;
    private long stallStartNanos = -1L;

    public Slide(RobotHardware robot) {
        this.robot = robot;
        targetTicks = clampTicks(position());
        updateZeroPowerBehavior(position());
    }

    public int position() {
        return robot.backboardSlide == null ? 0 : robot.backboardSlide.getCurrentPosition();
    }

    public int target() {
        return targetTicks;
    }

    public int errorTicks() {
        return targetTicks - position();
    }

    public double lastPowerRequest() {
        return lastPowerRequest;
    }

    public String zeroPowerBehavior() {
        if (robot.backboardSlide == null) return "disabled";
        return zeroPowerBehavior == null ? "unknown" : zeroPowerBehavior.toString();
    }

    public boolean homePowerOffActive() {
        int homeBand = Math.max(0, RobotConfig.SLIDE_HOME_POWER_OFF_TICKS);
        return targetTicks <= homeBand && position() <= homeBand
                && lastPowerRequest == 0.0;
    }

    /** True while the position hold is switched off because the slide stopped moving under power. */
    public boolean stalled() {
        return stalled;
    }

    public void setTarget(int ticks) {
        if (robot.backboardSlide == null) return;
        targetTicks = clampTicks(ticks);
    }

    /** Moves by stick (+ extends) inside the soft limits and rebases the target to its position. */
    public void manual(double stick) {
        if (robot.backboardSlide == null) return;
        clearStall();
        int ticks = position();
        targetTicks = clampTicks(ticks);
        updateZeroPowerBehavior(ticks);
        double power = stick * RobotConfig.SLIDE_MANUAL_POWER;
        int homeBand = Math.max(0, RobotConfig.SLIDE_HOME_POWER_OFF_TICKS);
        if ((ticks <= homeBand && power < 0.0)
                || (ticks >= RobotConfig.SLIDE_MAX_TICKS && power > 0.0)) {
            power = 0.0;
        }
        lastPowerRequest = power;
        robot.backboardSlide.setPower(power);
    }

    /** Drives toward the target. Call every loop in which manual() is not called. */
    public void update() {
        if (robot.backboardSlide == null) return;
        int ticks = position();
        updateZeroPowerBehavior(ticks);
        double error = clampTicks(targetTicks) - ticks;
        int homeBand = Math.max(0, RobotConfig.SLIDE_HOME_POWER_OFF_TICKS);
        boolean targetAndPositionAreHome = targetTicks <= homeBand && ticks <= homeBand;
        double power = targetAndPositionAreHome ? 0.0
                : TurretMath.positionPower(error, RobotConfig.SLIDE_KP,
                        RobotConfig.SLIDE_MAX_POWER, RobotConfig.SLIDE_TOLERANCE_TICKS);
        lastPowerRequest = applyStallCutoff(power, (int) Math.round(error));
        robot.backboardSlide.setPower(lastPowerRequest);
    }

    /**
     * Stops the position hold from pushing forever against something it cannot move: a hard stop,
     * a bottom that the encoder reads as above home, or an error too small for the P power to move.
     * Once stalled, power stays off until the target changes or the slide drifts
     * SLIDE_STALL_RESUME_TICKS from where it stalled.
     */
    private double applyStallCutoff(double power, int errorTicks) {
        if (stalled) {
            boolean targetChanged = targetTicks != stalledTarget;
            boolean drifted = Math.abs(errorTicks - stalledErrorTicks)
                    > Math.max(1, RobotConfig.SLIDE_STALL_RESUME_TICKS);
            if (!targetChanged && !drifted) return 0.0;
            clearStall();
        }
        if (power == 0.0) {
            stallStartNanos = -1L;
            return 0.0;
        }
        double speed = Math.abs(robot.backboardSlide.getVelocity());
        if (speed >= RobotConfig.SLIDE_STALL_VELOCITY_TICKS_PER_SEC) {
            stallStartNanos = -1L;
            return power;
        }
        long now = System.nanoTime();
        if (stallStartNanos < 0L) {
            stallStartNanos = now;
            return power;
        }
        if ((now - stallStartNanos) / 1.0e9 < RobotConfig.SLIDE_STALL_SECONDS) return power;
        stalled = true;
        stalledTarget = targetTicks;
        stalledErrorTicks = errorTicks;
        stallStartNanos = -1L;
        return 0.0;
    }

    private void clearStall() {
        stalled = false;
        stallStartNanos = -1L;
    }

    public void stop() {
        if (robot.backboardSlide == null) return;
        clearStall();
        updateZeroPowerBehavior(position());
        lastPowerRequest = 0.0;
        robot.backboardSlide.setPower(0.0);
    }

    /**
     * Float at home (including negative encoder readings) and through lower travel; engage the
     * brake only near the raised end.
     */
    private void updateZeroPowerBehavior(int ticks) {
        if (robot.backboardSlide == null) return;
        int engageTicks = Math.max(0, Math.min(RobotConfig.SLIDE_MAX_TICKS,
                RobotConfig.SLIDE_BRAKE_ENGAGE_TICKS));
        int releaseTicks = Math.max(0, Math.min(engageTicks,
                RobotConfig.SLIDE_BRAKE_RELEASE_TICKS));
        int homeBand = Math.max(0, RobotConfig.SLIDE_HOME_POWER_OFF_TICKS);
        boolean targetAndPositionAreHome = targetTicks <= homeBand && ticks <= homeBand;
        boolean shouldBrake = !targetAndPositionAreHome
                && (zeroPowerBehavior == DcMotor.ZeroPowerBehavior.BRAKE
                        ? ticks > releaseTicks : ticks >= engageTicks);
        DcMotor.ZeroPowerBehavior desired = shouldBrake
                ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        if (zeroPowerBehavior != desired) {
            robot.backboardSlide.setZeroPowerBehavior(desired);
            zeroPowerBehavior = desired;
        }
    }

    private static int clampTicks(int ticks) {
        return Math.max(0, Math.min(RobotConfig.SLIDE_MAX_TICKS, ticks));
    }
}
