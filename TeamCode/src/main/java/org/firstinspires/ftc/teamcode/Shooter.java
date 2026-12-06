package org.firstinspires.ftc.teamcode;

/** Launcher wheel, gate servo and intake, including the timed ball-feed sequence. */
public final class Shooter {
    private final RobotHardware robot;
    private final FeedSequencer feed = new FeedSequencer();
    private boolean spinning;
    private boolean velocityControl;
    private boolean continuousFeeding;
    private boolean initialGateOpen = true;
    private boolean manualGateOpen;
    private double selectedPower = 1.0;
    private double spinStartedSeconds = Double.NaN;
    private double spinupElapsedSeconds;

    public Shooter(RobotHardware robot) {
        this.robot = robot;
    }

    /** Starts the selected power and queues one pulse per requested ball. */
    public void startFeed(int balls, double nowSeconds) {
        continuousFeeding = false;
        if (!spinning || Double.isNaN(spinStartedSeconds)) {
            spinning = true;
            spinStartedSeconds = nowSeconds;
        }
        velocityControl = false;
        initialGateOpen = false;
        manualGateOpen = false;
        feed.start(balls);
    }

    /** Runs the launcher, gate and intake continuously without a spin-up delay. */
    public void startContinuousFeed(double nowSeconds) {
        if (continuousFeeding) return;
        feed.cancel();
        if (!spinning || Double.isNaN(spinStartedSeconds)) {
            spinning = true;
            spinStartedSeconds = nowSeconds;
        }
        velocityControl = false;
        initialGateOpen = false;
        manualGateOpen = false;
        continuousFeeding = true;
    }

    /** Stops continuous feeding and closes the gate. */
    public void stopContinuousFeed() {
        if (!continuousFeeding) return;
        shutDown();
        manualGateOpen = false;
    }

    public boolean isContinuousFeeding() {
        return continuousFeeding;
    }

    /**
     * Selects a latched open-loop power and starts or keeps the launcher spinning. It never moves
     * the gate: whatever position the gate had before the call, it keeps afterward.
     */
    public void selectPower(double power, double nowSeconds) {
        double nextPower = clamp(power, 0.0, 1.0);
        boolean powerChanged = Math.abs(nextPower - selectedPower) > 1.0e-9;
        if (powerChanged || !spinning) {
            selectedPower = nextPower;
            spinning = true;
            spinStartedSeconds = nowSeconds;
            spinupElapsedSeconds = 0.0;
            if (!feed.isIdle()) {
                // Cancelling a feed would otherwise snap the gate to the manual state. Freeze it
                // where it is right now instead, so the power change does not move the gate.
                boolean gateWasOpen = gateOpen();
                feed.cancel();
                initialGateOpen = false;
                manualGateOpen = gateWasOpen;
            }
        }
        velocityControl = false;
    }

    /** Drops the remaining balls of a sequence. The launcher keeps spinning. */
    public void cancelFeed() {
        feed.cancel();
    }

    /** Cancels feeding and cuts launcher power without moving the gate. */
    public void shutDown() {
        boolean gateWasOpen = gateOpen();
        feed.cancel();
        continuousFeeding = false;
        initialGateOpen = false;
        manualGateOpen = gateWasOpen;
        spinning = false;
        velocityControl = false;
        spinStartedSeconds = Double.NaN;
        spinupElapsedSeconds = 0.0;
    }

    /** Velocity-control entry point retained for the separate Robot Tuning OpMode. */
    public void setSpinning(boolean on) {
        velocityControl = true;
        if (on && !spinning) {
            spinning = true;
            spinStartedSeconds = Double.NaN;
        } else if (!on) {
            spinning = false;
            spinStartedSeconds = Double.NaN;
            spinupElapsedSeconds = 0.0;
        }
    }

    public boolean isSpinning() {
        return spinning;
    }

    public double selectedPower() {
        return selectedPower;
    }

    public double spinupElapsedSeconds() {
        return spinupElapsedSeconds;
    }

    /** Manual gate command; it does not start the intake. */
    public void setManualGate(boolean open) {
        initialGateOpen = false;
        manualGateOpen = open;
    }

    public boolean gateOpen() {
        return initialGateOpen || continuousFeeding || feed.gateOpen()
                || (feed.isIdle() && manualGateOpen);
    }

    /** Measured motor RPM, retained for the separate Robot Tuning OpMode's diagnostics. */
    public double rpm() {
        double ticksPerRev = ticksPerOutputRevolution();
        if (ticksPerRev <= 0.0) return 0.0;
        return Math.abs(robot.launcher.getVelocity()) * 60.0 / ticksPerRev;
    }

    public boolean ready() {
        return rpm() >= RobotConfig.LAUNCHER_TARGET_RPM * RobotConfig.LAUNCHER_READY_RPM_FRACTION;
    }

    public FeedSequencer.State feedState() {
        return feed.state();
    }

    public int ballsRemaining() {
        return feed.ballsRemaining();
    }

    /** Call once per loop. TeleOp uses elapsed spin-up time instead of measured RPM readiness. */
    public void update(double nowSeconds) {
        if (spinning) {
            if (Double.isNaN(spinStartedSeconds)) spinStartedSeconds = nowSeconds;
            spinupElapsedSeconds = Math.max(0.0, nowSeconds - spinStartedSeconds);
            if (velocityControl) {
                robot.launcher.setVelocity(RobotConfig.LAUNCHER_TARGET_RPM
                        * ticksPerOutputRevolution() / 60.0);
            } else {
                robot.launcher.setPower(selectedPower);
            }
        } else {
            spinupElapsedSeconds = 0.0;
            robot.launcher.setPower(0.0);
        }

        boolean spinupComplete = spinning && spinupElapsedSeconds
                >= Math.max(0.0, RobotConfig.FEED_SPINUP_SECONDS);
        feed.update(spinupComplete, nowSeconds, RobotConfig.FEED_OPEN_SECONDS,
                RobotConfig.FEED_GAP_SECONDS);
        robot.launcherGate.setPosition(Ramp.clamp01(gateOpen()
                ? RobotConfig.GATE_OPEN : RobotConfig.GATE_CLOSED));
        robot.intake.setPower(continuousFeeding || feed.gateOpen() ? RobotConfig.INTAKE_POWER : 0.0);
    }

    private static double ticksPerOutputRevolution() {
        return RobotConfig.LAUNCHER_TICKS_PER_REVOLUTION * RobotConfig.LAUNCHER_GEAR_RATIO;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
