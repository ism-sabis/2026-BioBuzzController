package org.firstinspires.ftc.teamcode;

/** The two mirrored positional servos that move the flower ramp together. */
public final class Ramp {
    private final RobotHardware robot;
    private boolean deployed;

    public Ramp(RobotHardware robot) {
        this.robot = robot;
    }

    public boolean isDeployed() {
        return deployed;
    }

    public void toggle() {
        set(!deployed);
    }

    public void set(boolean deploy) {
        if (robot.rampLeft == null || robot.rampRight == null) return;
        deployed = deploy;
        apply();
    }

    /** Re-sends the servo targets so live tuning changes appear immediately. */
    public void apply() {
        if (robot.rampLeft == null || robot.rampRight == null) return;
        robot.rampLeft.setPosition(clamp01(deployed
                ? RobotConfig.RAMP_LEFT_LEVEL : RobotConfig.RAMP_LEFT_STOW));
        robot.rampRight.setPosition(clamp01(deployed
                ? RobotConfig.RAMP_RIGHT_LEVEL : RobotConfig.RAMP_RIGHT_STOW));
    }

    public String status() {
        if (robot.rampLeft == null || robot.rampRight == null) return "disabled";
        return deployed ? "deployed target" : "stowed target";
    }

    static double clamp01(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }
}
