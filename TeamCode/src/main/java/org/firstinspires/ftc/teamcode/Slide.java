package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;

/** Backboard slide: goes to a target in encoder ticks, or follows a manual stick. */
public final class Slide {
    private final RobotHardware robot;
    private int targetTicks;
    private double lastPowerRequest;
    private DcMotor.ZeroPowerBehavior zeroPowerBehavior;

    public Slide(RobotHardware robot) {
        this.robot = robot;
        targetTicks = clampTicks(position());
        updateZeroPowerBehavior(position());
    }

    public int position() {
        return robot.backboardSlide.getCurrentPosition();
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
        return zeroPowerBehavior == null ? "unknown" : zeroPowerBehavior.toString();
    }

    public boolean homePowerOffActive() {
        int homeBand = Math.max(0, RobotConfig.SLIDE_HOME_POWER_OFF_TICKS);
        return targetTicks <= homeBand && position() <= homeBand
                && lastPowerRequest == 0.0;
    }

    public void setTarget(int ticks) {
        targetTicks = clampTicks(ticks);
    }

    /** Moves by stick (+ extends) inside the soft limits and rebases the target to its position. */
    public void manual(double stick) {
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
        int ticks = position();
        updateZeroPowerBehavior(ticks);
        double error = clampTicks(targetTicks) - ticks;
        int homeBand = Math.max(0, RobotConfig.SLIDE_HOME_POWER_OFF_TICKS);
        boolean targetAndPositionAreHome = targetTicks <= homeBand && ticks <= homeBand;
        lastPowerRequest = targetAndPositionAreHome ? 0.0
                : TurretMath.positionPower(error, RobotConfig.SLIDE_KP,
                        RobotConfig.SLIDE_MAX_POWER, RobotConfig.SLIDE_TOLERANCE_TICKS);
        robot.backboardSlide.setPower(lastPowerRequest);
    }

    public void stop() {
        updateZeroPowerBehavior(position());
        lastPowerRequest = 0.0;
        robot.backboardSlide.setPower(0.0);
    }

    /**
     * Float at home (including negative encoder readings) and through lower travel; engage the
     * brake only near the raised end.
     */
    private void updateZeroPowerBehavior(int ticks) {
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
