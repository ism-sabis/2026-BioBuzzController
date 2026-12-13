package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TaFeedPulseSchedulerTest {
    @Test
    public void heldFeedWaitsForWheelsAndPausesAfterEachOneSecondPulse() {
        TaFeedPulseScheduler scheduler = new TaFeedPulseScheduler(0.5);
        FeedSequencer feed = new FeedSequencer();
        scheduler.start();
        assertTrue(scheduler.shouldQueue(feed.state(), 0.0));
        feed.start(1);
        feed.update(false, 0.0, 1.0, 0.16);
        assertEquals(FeedSequencer.State.WAIT_READY, feed.state());
        feed.update(true, 1.0, 1.0, 0.16);
        assertEquals(FeedSequencer.State.OPEN, feed.state());
        feed.update(false, 1.99, 1.0, 0.16);
        assertEquals(FeedSequencer.State.OPEN, feed.state());
        FeedSequencer.State before = feed.state();
        feed.update(false, 2.0, 1.0, 0.16);
        scheduler.afterUpdate(before, feed.state(), 2.0);
        assertEquals(FeedSequencer.State.IDLE, feed.state());
        assertFalse(scheduler.shouldQueue(feed.state(), 2.49));
        assertTrue(scheduler.shouldQueue(feed.state(), 2.5));
        feed.start(1);
        feed.update(false, 2.5, 1.0, 0.16);
        assertEquals(FeedSequencer.State.WAIT_READY, feed.state());
        feed.update(true, 2.6, 1.0, 0.16);
        assertEquals(FeedSequencer.State.OPEN, feed.state());
        scheduler.stop();
        feed.cancel();
        assertEquals(FeedSequencer.State.IDLE, feed.state());
        assertFalse(scheduler.shouldQueue(feed.state(), 10.0));
    }
}
