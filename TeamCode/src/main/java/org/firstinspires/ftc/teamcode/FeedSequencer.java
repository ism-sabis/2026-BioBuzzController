package org.firstinspires.ftc.teamcode;

/**
 * Times gate-open pulses for a requested number of balls. It has no hardware in it.
 *
 * The caller supplies the feed-start condition. TeleOp uses a fixed spin-up delay rather than
 * measured RPM; once a pulse starts, it always runs for the full open time and counts as one ball.
 */
public final class FeedSequencer {
    public enum State { IDLE, WAIT_READY, OPEN, GAP }

    private State state = State.IDLE;
    private int ballsRemaining;
    private double stateStartedSeconds;

    /** Starts a new sequence, replacing whatever was left of the old one. */
    public void start(int balls) {
        ballsRemaining = Math.max(0, balls);
        state = ballsRemaining > 0 ? State.WAIT_READY : State.IDLE;
    }

    public void cancel() {
        ballsRemaining = 0;
        state = State.IDLE;
    }

    /** Call once per loop. */
    public void update(boolean feedStartAllowed, double nowSeconds, double openSeconds,
                       double gapSeconds) {
        switch (state) {
            case WAIT_READY:
                if (feedStartAllowed) {
                    state = State.OPEN;
                    stateStartedSeconds = nowSeconds;
                }
                break;
            case OPEN:
                if (nowSeconds - stateStartedSeconds >= openSeconds) {
                    ballsRemaining--;
                    state = ballsRemaining > 0 ? State.GAP : State.IDLE;
                    stateStartedSeconds = nowSeconds;
                }
                break;
            case GAP:
                if (nowSeconds - stateStartedSeconds >= gapSeconds) state = State.WAIT_READY;
                break;
            default:
                break;
        }
    }

    /** True while a ball should be passing: gate open and intake running. */
    public boolean gateOpen() {
        return state == State.OPEN;
    }

    public boolean isIdle() {
        return state == State.IDLE;
    }

    public State state() {
        return state;
    }

    public int ballsRemaining() {
        return ballsRemaining;
    }
}
