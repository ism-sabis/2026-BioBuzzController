package org.firstinspires.ftc.teamcode;

/** Schedules repeated single-feed requests while the TA feed control is held. */
final class TaFeedPulseScheduler {
    private final double pauseSeconds;
    private boolean active;
    private double nextPulseSeconds;

    TaFeedPulseScheduler(double pauseSeconds) {
        this.pauseSeconds = Math.max(0.0, pauseSeconds);
    }

    void start() {
        active = true;
        nextPulseSeconds = Double.NEGATIVE_INFINITY;
    }

    void stop() { active = false; }
    boolean isActive() { return active; }

    boolean shouldQueue(FeedSequencer.State state, double nowSeconds) {
        return active && state == FeedSequencer.State.IDLE && nowSeconds >= nextPulseSeconds;
    }

    void afterUpdate(FeedSequencer.State before, FeedSequencer.State after, double nowSeconds) {
        if (active && before == FeedSequencer.State.OPEN && after == FeedSequencer.State.IDLE) {
            nextPulseSeconds = nowSeconds + pauseSeconds;
        }
    }
}
