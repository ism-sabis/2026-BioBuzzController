package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.lang.reflect.Field;
import org.junit.Test;

public class ShooterTest {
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
        Shooter shooter = new Shooter(null);
        shooter.selectPower(0.8, 0.0);
        shooter.startFeed(3, 0.1);

        shooter.startContinuousFeed(0.2);
        assertTrue(shooter.isContinuousFeeding());
        assertTrue(shooter.isSpinning());
        assertTrue(shooter.gateOpen());
        assertEquals(0.8, shooter.selectedPower(), 0.0);
        assertEquals(0, shooter.ballsRemaining());

        shooter.startContinuousFeed(0.3); // Holding Y across loops keeps feeding.
        assertTrue(shooter.gateOpen());
        shooter.stopContinuousFeed();
        assertFalse(shooter.isContinuousFeeding());
        assertFalse(shooter.isSpinning());
        assertFalse(shooter.gateOpen());
        assertEquals(0.8, shooter.selectedPower(), 0.0);
    }

    @Test
    public void shutdownDuringContinuousFeedPreservesOpenGate() {
        Shooter shooter = new Shooter(null);
        shooter.startContinuousFeed(0.0);
        shooter.shutDown();

        assertFalse(shooter.isContinuousFeeding());
        assertFalse(shooter.isSpinning());
        assertTrue(shooter.gateOpen());
        shooter.stopContinuousFeed();
        assertTrue(shooter.gateOpen());
    }
}
