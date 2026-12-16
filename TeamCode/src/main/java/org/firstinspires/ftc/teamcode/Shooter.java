package org.firstinspires.ftc.teamcode;

import java.util.function.DoubleSupplier;

/** Paired power-controlled shooter wheels, gate, and intake feed sequence. */
public final class Shooter {
    private final RobotHardware robot;
    private final DoubleSupplier rightSpeed;
    private final DoubleSupplier leftSpeed;
    private final FeedSequencer feed = new FeedSequencer();
    private boolean spinning;
    private boolean maxPowerMode;
    private boolean continuousFeeding;
    private boolean initialGateOpen = true;
    private boolean manualGateOpen;
    private double selectedTargetRpm = RobotConfig.LAUNCHER_TARGET_RPM;
    private double maxPowerReferenceRpm;
    private double maxPowerRightCaptureRpmSum;
    private double maxPowerLeftCaptureRpmSum;
    private int maxPowerCaptureSamples;
    private boolean maxPowerTargetInitialized;
    private boolean maxPowerRightIsSlower;
    private double spinStartedSeconds = Double.NaN;
    private double spinupElapsedSeconds;

    public Shooter(RobotHardware robot) {
        this(robot, () -> measuredRpm(robot.shooterRight), () -> measuredRpm(robot.shooterLeft));
    }

    /** Allows the wheel and gate logic to be exercised with recorded RPMs offline. */
    Shooter(RobotHardware robot, DoubleSupplier rightSpeed, DoubleSupplier leftSpeed) {
        this.robot = robot;
        this.rightSpeed = rightSpeed;
        this.leftSpeed = leftSpeed;
    }

    /** TeleOp A/B may feed an active preset, but must never spin up at the startup reference. */
    boolean tryFeedPreset(int balls, double nowSeconds) {
        // Max power has no RPM reference until the wheel speed capture finishes.
        if (spinning && (maxPowerMode || selectedTargetRpm > 0.0)) {
            startFeed(balls, nowSeconds);
            return true;
        }
        return false;
    }

    /** Starts both wheels at the selected RPM and queues one pulse per requested ball. */
    public void startFeed(int balls, double nowSeconds) {
        continuousFeeding = false;
        startSpinning(nowSeconds);
        initialGateOpen = false;
        manualGateOpen = false;
        feed.start(balls);
    }

    /** Runs both wheels and waits for both to reach speed before opening the gate and intake. */
    public void startContinuousFeed(double nowSeconds) {
        if (continuousFeeding) return;
        feed.cancel();
        startSpinning(nowSeconds);
        initialGateOpen = false;
        manualGateOpen = false;
        continuousFeeding = true;
    }

    private void startSpinning(double nowSeconds) {
        if (!spinning) {
            spinning = true;
            spinStartedSeconds = nowSeconds;
            spinupElapsedSeconds = 0.0;
            if (maxPowerMode) {
                resetMaxPowerCapture();
            }
        }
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

    /** Selects a latched RPM target. It does not move the gate. */
    public void selectTargetRpm(double targetRpm, double nowSeconds) {
        double nextTarget = Math.max(0.0, targetRpm);
        boolean targetChanged = maxPowerMode
                || Math.abs(nextTarget - selectedTargetRpm) > 1.0e-6;
        maxPowerMode = false;
        maxPowerReferenceRpm = 0.0;
        if (targetChanged || !spinning) {
            selectedTargetRpm = nextTarget;
            spinning = true;
            spinStartedSeconds = nowSeconds;
            spinupElapsedSeconds = 0.0;
            if (!feed.isIdle()) {
                boolean gateWasOpen = gateOpen();
                feed.cancel();
                initialGateOpen = false;
                manualGateOpen = gateWasOpen;
            }
        }
    }

    /** Runs at full power, trimming the faster wheel to keep the wheels together. */
    public void selectMaxPower(double nowSeconds) {
        if (maxPowerMode && spinning) return;
        maxPowerMode = true;
        resetMaxPowerCapture();
        spinning = true;
        spinStartedSeconds = nowSeconds;
        spinupElapsedSeconds = 0.0;
        if (!feed.isIdle()) {
            boolean gateWasOpen = gateOpen();
            feed.cancel();
            initialGateOpen = false;
            manualGateOpen = gateWasOpen;
        }
    }

    /** Drops queued balls but keeps both shooter wheels running at the selected target. */
    public void cancelFeed() {
        feed.cancel();
    }

    /** Cancels feeding and cuts both shooter wheels without moving the gate. */
    public void shutDown() {
        boolean gateWasOpen = gateOpen();
        feed.cancel();
        continuousFeeding = false;
        initialGateOpen = false;
        manualGateOpen = gateWasOpen;
        spinning = false;
        spinStartedSeconds = Double.NaN;
        spinupElapsedSeconds = 0.0;
    }

    /** Shooter entry point for the separate BioBuzz Tuning OpMode. */
    public void setSpinning(boolean on) {
        if (on) {
            maxPowerMode = false;
            maxPowerReferenceRpm = 0.0;
            selectedTargetRpm = RobotConfig.LAUNCHER_TARGET_RPM;
            if (!spinning) {
                spinning = true;
                spinStartedSeconds = Double.NaN;
            }
        } else {
            maxPowerMode = false;
            maxPowerReferenceRpm = 0.0;
            spinning = false;
            spinStartedSeconds = Double.NaN;
            spinupElapsedSeconds = 0.0;
        }
    }

    public boolean isSpinning() {
        return spinning;
    }

    /** Retune a running preset without starting the shooter or cancelling a feed. */
    public void adjustRunningTargetRpm(double targetRpm) {
        if (spinning && !maxPowerMode) selectedTargetRpm = Math.max(0.0, targetRpm);
    }

    public double selectedTargetRpm() {
        return selectedTargetRpm;
    }

    public boolean isMaxPowerMode() {
        return maxPowerMode;
    }

    /** Slower wheel identified during the max-speed capture. */
    public String maxPowerSlowerMotor() {
        if (!maxPowerTargetInitialized) return "measuring";
        return maxPowerRightIsSlower ? "right" : "left";
    }

    public double spinupElapsedSeconds() {
        return spinupElapsedSeconds;
    }

    /** Manual gate command for bench diagnosis; it does not start the intake. */
    public void setManualGate(boolean open) {
        initialGateOpen = false;
        manualGateOpen = open;
    }

    public boolean gateOpen() {
        return initialGateOpen || (continuousFeeding && ready()) || feed.gateOpen()
                || (feed.isIdle() && manualGateOpen);
    }

    public double rightRpm() {
        return rightSpeed.getAsDouble();
    }

    public double leftRpm() {
        return leftSpeed.getAsDouble();
    }

    /** Average measured wheel RPM. */
    public double rpm() {
        return (rightRpm() + leftRpm()) * 0.5;
    }

    /** True only when both wheels are at speed and measured RPMs are close to each other. */
    public boolean ready() {
        if (!spinning) return false;
        if (maxPowerMode && (!maxPowerTargetInitialized
                || spinupElapsedSeconds < RobotConfig.LAUNCHER_MAX_POWER_CAPTURE_SECONDS)) {
            return false;
        }
        double readyTargetRpm = maxPowerMode ? maxPowerReferenceRpm : selectedTargetRpm;
        if (readyTargetRpm <= 0.0) return false;
        double threshold = readyTargetRpm * RobotConfig.LAUNCHER_READY_RPM_FRACTION;
        double right = rightRpm();
        double left = leftRpm();
        double syncTolerance = Math.max(75.0, readyTargetRpm * 0.03);
        return right >= threshold && left >= threshold && Math.abs(right - left) <= syncTolerance;
    }

    public FeedSequencer.State feedState() {
        return feed.state();
    }

    public int ballsRemaining() {
        return feed.ballsRemaining();
    }

    /** Call once per loop; the gate and intake remain closed until both wheels are ready. */
    public void update(double nowSeconds) {
        update(nowSeconds, false);
    }

    /** Allows a tuning OpMode to keep the physical gate open throughout its loop. */
    public void update(double nowSeconds, boolean forceGateOpen) {
        update(nowSeconds, forceGateOpen, RobotConfig.FEED_OPEN_SECONDS,
                RobotConfig.FEED_GAP_SECONDS);
    }

    /** Updates a feed using the caller's pulse timings. */
    public void update(double nowSeconds, boolean forceGateOpen,
                       double feedOpenSeconds, double feedGapSeconds) {
        if (spinning) {
            if (Double.isNaN(spinStartedSeconds)) spinStartedSeconds = nowSeconds;
            spinupElapsedSeconds = Math.max(0.0, nowSeconds - spinStartedSeconds);
            double right = rightRpm();
            double left = leftRpm();
            if (maxPowerMode) {
                double captureSeconds = Math.max(0.0,
                        RobotConfig.LAUNCHER_MAX_POWER_CAPTURE_SECONDS);
                if (spinupElapsedSeconds < captureSeconds) {
                    // Learn each wheel's real full-power speed before choosing which one to trim.
                    robot.shooterRight.setPower(1.0);
                    robot.shooterLeft.setPower(1.0);
                    if (spinupElapsedSeconds >= captureSeconds * 0.5) {
                        maxPowerRightCaptureRpmSum += right;
                        maxPowerLeftCaptureRpmSum += left;
                        maxPowerCaptureSamples++;
                    }
                } else {
                    initializeMaxPowerTarget(right, left);
                    applySynchronizedPower(1.0, right, left);
                }
            } else {
                double nominalRpm = Math.max(1.0, RobotConfig.LAUNCHER_TARGET_RPM);
                applySynchronizedPower(clamp(selectedTargetRpm / nominalRpm, 0.0, 1.0), right, left);
            }
        } else {
            spinupElapsedSeconds = 0.0;
            robot.shooterRight.setPower(0.0);
            robot.shooterLeft.setPower(0.0);
        }

        feed.update(spinning && ready(), nowSeconds, feedOpenSeconds, feedGapSeconds);
        robot.launcherGate.setPosition(Ramp.clamp01((forceGateOpen || gateOpen())
                ? RobotConfig.GATE_OPEN : RobotConfig.GATE_CLOSED));
        robot.intake.setPower((continuousFeeding && ready() || feed.gateOpen())
                ? RobotConfig.INTAKE_POWER : 0.0);
    }

    private static double measuredRpm(com.qualcomm.robotcore.hardware.DcMotorEx motor) {
        double ticksPerRev = ticksPerOutputRevolution();
        if (ticksPerRev <= 0.0) return 0.0;
        return Math.abs(motor.getVelocity()) * 60.0 / ticksPerRev;
    }

    private void resetMaxPowerCapture() {
        selectedTargetRpm = 0.0;
        maxPowerReferenceRpm = 0.0;
        maxPowerRightCaptureRpmSum = 0.0;
        maxPowerLeftCaptureRpmSum = 0.0;
        maxPowerCaptureSamples = 0;
        maxPowerTargetInitialized = false;
        maxPowerRightIsSlower = false;
    }

    private void initializeMaxPowerTarget(double rightNow, double leftNow) {
        if (maxPowerTargetInitialized) return;
        double rightFullPowerRpm = maxPowerCaptureSamples > 0
                ? maxPowerRightCaptureRpmSum / maxPowerCaptureSamples : rightNow;
        double leftFullPowerRpm = maxPowerCaptureSamples > 0
                ? maxPowerLeftCaptureRpmSum / maxPowerCaptureSamples : leftNow;
        maxPowerRightIsSlower = rightFullPowerRpm <= leftFullPowerRpm;
        double slowerCapturedRpm = Math.min(rightFullPowerRpm, leftFullPowerRpm);
        double targetFraction = clamp(RobotConfig.LAUNCHER_MAX_POWER_TARGET_FRACTION,
                0.1, 1.0);
        maxPowerReferenceRpm = Math.max(0.0, slowerCapturedRpm * targetFraction);
        selectedTargetRpm = maxPowerReferenceRpm;
        maxPowerTargetInitialized = true;
    }

    private void applySynchronizedPower(double basePower, double rightRpm, double leftRpm) {
        double correction = (rightRpm - leftRpm) * RobotConfig.LAUNCHER_SYNC_KP
                / Math.max(1.0, RobotConfig.LAUNCHER_TARGET_RPM);
        double maxCorrection = basePower * RobotConfig.LAUNCHER_SYNC_MAX_CORRECTION_FRACTION;
        correction = clamp(correction, -maxCorrection, maxCorrection);
        robot.shooterRight.setPower(basePower - Math.max(0.0, correction));
        robot.shooterLeft.setPower(basePower - Math.max(0.0, -correction));
    }

    private static double ticksPerOutputRevolution() {
        return RobotConfig.LAUNCHER_TICKS_PER_REVOLUTION * RobotConfig.LAUNCHER_GEAR_RATIO;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
