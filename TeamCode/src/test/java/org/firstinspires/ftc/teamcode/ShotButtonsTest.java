package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class ShotButtonsTest {
    private final ShotButtons buttons = new ShotButtons();
    private final Gamepad pad = new Gamepad();

    @Test public void upThenTriggerSelectsOnceAndNeverBecomesManualIntakeOnRelease() {
        pad.dpad_up = true;
        buttons.sample(pad, false);
        assertFalse(buttons.taRequested());
        assertFalse(buttons.suppressIntakeUp());
        buttons.sample(pad, true);
        assertTrue(buttons.taRequested());
        buttons.sample(pad, true);
        assertFalse(buttons.taRequested());
        buttons.sample(pad, false);
        assertTrue(buttons.suppressIntakeUp());
        buttons.sample(pad, true);
        assertFalse(buttons.taRequested());
        pad.dpad_up = false;
        buttons.sample(pad, true);
        assertFalse(buttons.suppressIntakeUp());
        pad.dpad_up = true;
        buttons.sample(pad, true);
        assertTrue(buttons.taRequested());
    }

    @Test public void triggerThenUpAndSimultaneousPressBothSelect() {
        buttons.sample(pad, true);
        pad.dpad_up = true;
        buttons.sample(pad, true);
        assertTrue(buttons.taRequested());
        ShotButtons simultaneous = new ShotButtons();
        simultaneous.sample(pad, true);
        assertTrue(simultaneous.taRequested());
    }

    @Test public void backWhileHoldingUpRequiresFreshPress() {
        pad.back = pad.dpad_up = true;
        buttons.sample(pad, true);
        assertFalse(buttons.taRequested());
        pad.back = false;
        buttons.sample(pad, false);
        buttons.sample(pad, true);
        assertFalse(buttons.taRequested());
        pad.dpad_up = false;
        buttons.sample(pad, true);
        pad.dpad_up = true;
        buttons.sample(pad, true);
        assertTrue(buttons.taRequested());
    }

    @Test public void heldFeedButtonCannotStartOnTriggerRelease() {
        pad.a = true;
        buttons.sample(pad, true);
        assertTrue(buttons.feedOverlappedLT());
        assertEquals(0, buttons.requestedBalls());
        buttons.sample(pad, false);
        assertEquals(0, buttons.requestedBalls());
        pad.a = false;
        buttons.sample(pad, false);
        assertFalse(buttons.feedOverlappedLT());
        pad.a = true;
        buttons.sample(pad, false);
        assertEquals(1, buttons.requestedBalls());
        buttons.sample(pad, false);
        assertEquals(0, buttons.requestedBalls());
        pad.b = true;
        buttons.sample(pad, false);
        assertEquals(2, buttons.requestedBalls());
    }

    @Test public void pairingStopAndReverseCannotQueueOrTrimOnRelease() {
        for (int key = 0; key < 3; key++) {
            Gamepad controller = new Gamepad();
            ShotButtons state = new ShotButtons();
            controller.start = key == 0;
            controller.back = key == 1;
            controller.left_stick_button = key == 2;
            controller.b = controller.y = true;
            state.sample(controller, false);
            assertEquals(0, state.requestedBalls());
            assertEquals(0, state.trimStep());
            controller.start = controller.back = controller.left_stick_button = false;
            state.sample(controller, false);
            assertEquals(0, state.requestedBalls());
            assertEquals(0, state.trimStep());
        }
    }

    @Test public void trimUsesSingleEdgesInEitherLayerAndNeverFeeds() {
        pad.y = true;
        buttons.sample(pad, false);
        assertEquals(1, buttons.trimStep());
        assertEquals(0, buttons.requestedBalls());
        buttons.sample(pad, true);
        assertEquals(0, buttons.trimStep());
        pad.y = false;
        pad.x = true;
        buttons.sample(pad, true);
        assertEquals(-1, buttons.trimStep());
        assertEquals(0, buttons.requestedBalls());
        buttons.sample(pad, false);
        assertEquals(0, buttons.trimStep());
    }
}
