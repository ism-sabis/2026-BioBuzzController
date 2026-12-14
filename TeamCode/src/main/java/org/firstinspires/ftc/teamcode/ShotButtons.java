package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;

/** Decodes a button press once for both intake priority and shot requests. */
final class ShotButtons {
    private boolean previousA, previousB, previousX, previousY;
    private boolean upConsumed;
    private boolean taRequested;
    private boolean feedOverlappedLT;
    private int requestedBalls;
    private int trimStep;

    void sample(Gamepad pad, boolean layerTwo) {
        boolean a = pad.a, b = pad.b, x = pad.x, y = pad.y;
        boolean up = pad.dpad_up;
        boolean blocked = pad.back || pad.start || pad.left_stick_button;

        // Recognize LT + Up in either order. Once used, require a fresh Up press.
        if (!up) upConsumed = false;
        boolean chord = layerTwo && up && !pad.dpad_down;
        taRequested = chord && !upConsumed && !blocked;
        if (chord || (up && blocked)) upConsumed = true;

        boolean feedA = a && !previousA;
        boolean feedB = b && !previousB;
        feedOverlappedLT = layerTwo && (feedA || feedB) && !blocked;
        // Do not launch a delayed feed when a layer, pairing button or stop is released.
        requestedBalls = blocked || layerTwo ? 0 : feedB ? 2 : feedA ? 1 : 0;

        boolean increase = y && !previousY;
        boolean decrease = x && !previousX;
        trimStep = blocked || increase == decrease ? 0 : increase ? 1 : -1;
        previousA = a;
        previousB = b;
        previousX = x;
        previousY = y;
    }

    boolean taRequested() { return taRequested; }
    boolean suppressIntakeUp() { return upConsumed; }
    boolean feedOverlappedLT() { return feedOverlappedLT; }
    int requestedBalls() { return requestedBalls; }
    int trimStep() { return trimStep; }
}
