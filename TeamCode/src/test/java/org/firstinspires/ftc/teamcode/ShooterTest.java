package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import org.junit.Test;

public class ShooterTest {
    @Test
    public void teleOpFeedCannotStartAtDefaultPowerOrRestartAfterStop() {
        Shooter shooter = new Shooter(null);
        assertFalse(shooter.tryFeedPreset(1, 0.0));
        assertFalse(shooter.isSpinning());
        assertEquals(FeedSequencer.State.IDLE, shooter.feedState());

        shooter.selectTargetRpm(5300.0, 0.1);
        assertTrue(shooter.tryFeedPreset(2, 0.2));
        assertEquals(5300.0, shooter.selectedTargetRpm(), 0.0);
        assertEquals(2, shooter.ballsRemaining());
        shooter.shutDown();
        assertFalse(shooter.tryFeedPreset(2, 0.3));
        assertFalse(shooter.isSpinning());
        assertEquals(0, shooter.ballsRemaining());
    }

    @Test
    public void teleOpFeedDistinguishesZeroTrimFromExplicitMaxPower() {
        Shooter shooter = new Shooter(null);
        shooter.selectTargetRpm(5000.0, 0.0);
        shooter.adjustRunningTargetRpm(0.0);
        assertFalse(shooter.tryFeedPreset(2, 0.1));
        assertEquals(FeedSequencer.State.IDLE, shooter.feedState());

        shooter.selectMaxPower(0.2);
        assertTrue(shooter.tryFeedPreset(1, 0.3));
        assertEquals(FeedSequencer.State.WAIT_READY, shooter.feedState());
        assertEquals(1, shooter.ballsRemaining());
        shooter.shutDown();
        assertFalse(shooter.tryFeedPreset(1, 0.4));
        assertFalse(shooter.isSpinning());
    }

    @Test
    public void shutdownPreservesInitialAndManualGatePositions() {
        Shooter shooter = new Shooter(null);
        shooter.shutDown();
        assertTrue(shooter.gateOpen());

        shooter.setManualGate(false);
        shooter.shutDown();
        assertFalse(shooter.gateOpen());

        shooter.setManualGate(true);
        shooter.shutDown();
        shooter.shutDown(); // Back can remain held across multiple loops.
        assertTrue(shooter.gateOpen());
    }

    @Test
    public void shutdownDuringOpenPulseKeepsGateOpenAndCancelsFeed() throws Exception {
        Shooter shooter = new Shooter(null);
        shooter.startFeed(3, 0.0);

        // Advance the sequencer without requiring FTC hardware in this local unit test.
        Field field = Shooter.class.getDeclaredField("feed");
        field.setAccessible(true);
        FeedSequencer feed = (FeedSequencer) field.get(shooter);
        feed.update(true, 0.5, 0.22, 0.16);
        assertTrue(shooter.gateOpen());

        shooter.shutDown();
        assertTrue(shooter.gateOpen());
        assertFalse(shooter.isSpinning());
        assertEquals(FeedSequencer.State.IDLE, shooter.feedState());
        assertEquals(0, shooter.ballsRemaining());

        shooter.startFeed(1, 1.0);
        assertFalse(shooter.gateOpen());
        assertTrue(shooter.isSpinning());
    }

    @Test
    public void shutdownDuringSpinupKeepsGateClosed() {
        Shooter shooter = new Shooter(null);
        shooter.startFeed(2, 0.0);
        assertFalse(shooter.gateOpen());

        shooter.shutDown();
        assertFalse(shooter.gateOpen());
        assertFalse(shooter.isSpinning());
        assertEquals(0, shooter.ballsRemaining());
    }

    @Test
    public void continuousFeedReplacesQueueAndStopsOnRelease() {
        double[] rpm = {4800.0, 4100.0};
        Shooter shooter = new Shooter(null, () -> rpm[0], () -> rpm[1]);
        shooter.selectTargetRpm(4800.0, 0.0);
        shooter.startFeed(3, 0.1);

        shooter.startContinuousFeed(0.2);
        assertTrue(shooter.isContinuousFeeding());
        assertTrue(shooter.isSpinning());
        assertFalse(shooter.gateOpen());
        assertEquals(4800.0, shooter.selectedTargetRpm(), 0.0);
        assertEquals(0, shooter.ballsRemaining());

        rpm[1] = 4800.0;
        shooter.startContinuousFeed(0.3);
        assertTrue(shooter.gateOpen());
        shooter.stopContinuousFeed();
        assertFalse(shooter.isContinuousFeeding());
        assertFalse(shooter.isSpinning());
        assertFalse(shooter.gateOpen());
        assertEquals(4800.0, shooter.selectedTargetRpm(), 0.0);
    }

    @Test
    public void shutdownDuringContinuousFeedPreservesOpenGate() {
        Shooter shooter = new Shooter(null, () -> 5000.0, () -> 5000.0);
        shooter.selectTargetRpm(5000.0, 0.0);
        shooter.startContinuousFeed(0.0);
        assertTrue(shooter.gateOpen());
        shooter.shutDown();

        assertFalse(shooter.isContinuousFeeding());
        assertFalse(shooter.isSpinning());
        assertTrue(shooter.gateOpen());
        shooter.stopContinuousFeed();
        assertTrue(shooter.gateOpen());
    }

    @Test
    public void trimmingAnActivePresetKeepsTheQueueButRechecksReadiness() {
        Shooter shooter = new Shooter(null, () -> 5000.0, () -> 5000.0);
        shooter.selectTargetRpm(5000.0, 0.0);
        shooter.startFeed(2, 0.1);
        assertTrue(shooter.ready());
        shooter.adjustRunningTargetRpm(5250.0);
        assertEquals(5250.0, shooter.selectedTargetRpm(), 0.0);
        assertEquals(2, shooter.ballsRemaining());
        assertEquals(FeedSequencer.State.WAIT_READY, shooter.feedState());
        assertFalse(shooter.ready());
        shooter.shutDown();
        shooter.adjustRunningTargetRpm(5500.0);
        assertFalse(shooter.isSpinning());
        assertEquals(5250.0, shooter.selectedTargetRpm(), 0.0);
    }
}
