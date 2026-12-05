package org.firstinspires.ftc.teamcode;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class TurretMathTest {
    private static final double EPS = 1e-9;

    @Test
    public void ticksConvertToDegrees() {
        assertEquals(180.0, TurretMath.ticksToDegrees(500, 1000.0), EPS);
        assertEquals(0.0, TurretMath.ticksToDegrees(500, 0.0), EPS);
    }

    @Test
    public void holdAfterEncoderOvershootStaysAtTheSameEndOfTravel() {
        double aboveUpperStop = TurretMath.ticksToDegrees(638, 1274.5);
        double belowLowerStop = TurretMath.ticksToDegrees(-744, 1274.5);
        assertEquals(180.0, TurretMath.holdTarget(aboveUpperStop, -210.0, 180.0), EPS);
        assertEquals(-210.0, TurretMath.holdTarget(belowLowerStop, -210.0, 180.0), EPS);
        assertEquals(-190.0, TurretMath.holdTarget(-190.0, -210.0, 180.0), EPS);
    }

    @Test
    public void tagDropoutKeepsTheBearingClosestToTheEncoder() {
        // A centered tag gives a predicted bearing of +170 at either encoder position.
        assertEquals(-190.0, TurretMath.nearestBearingTarget(170.0, -190.0, -210.0, 180.0), EPS);
        assertEquals(170.0, TurretMath.nearestBearingTarget(170.0, 170.0, -210.0, 180.0), EPS);
        assertEquals(-188.0, TurretMath.nearestBearingTarget(172.0, -190.0, -210.0, 180.0), EPS);
    }

    @Test
    public void tagDropoutRespectsTravelLimits() {
        // At -205 the closer equivalent of +140 would be -220, beyond the lower stop.
        assertEquals(140.0, TurretMath.nearestBearingTarget(140.0, -205.0, -210.0, 180.0), EPS);
        // With a narrower travel range this bearing has no reachable equivalent.
        assertEquals(90.0, TurretMath.nearestBearingTarget(100.0, 80.0, -90.0, 90.0), EPS);
    }

    @Test
    public void targetInsideTheLimitsIsUnchanged() {
        assertEquals(120.0, TurretMath.boundTarget(120.0, 360.0), EPS);
        assertEquals(-360.0, TurretMath.boundTarget(-360.0, 360.0), EPS);
    }

    @Test
    public void targetPastTheLimitUnwindsAFullTurn() {
        assertEquals(5.0, TurretMath.boundTarget(365.0, 360.0), EPS);
        assertEquals(-5.0, TurretMath.boundTarget(-365.0, 360.0), EPS);
        assertEquals(-155.0, TurretMath.boundTarget(205.0, 200.0), EPS);
    }

    @Test
    public void targetStopsAtTheLimitWhenUnwindingDoesNotFit() {
        assertEquals(90.0, TurretMath.boundTarget(95.0, 90.0), EPS);
        assertEquals(-90.0, TurretMath.boundTarget(-95.0, 90.0), EPS);
    }

    @Test
    public void asymmetricTargetsUseTheReportedNegativeAndPositiveLimits() {
        assertEquals(80.0, TurretMath.boundTarget(100.0, -200.0, 80.0), EPS);
        assertEquals(-200.0, TurretMath.boundTarget(-220.0, -200.0, 80.0), EPS);
        assertEquals(-90.0, TurretMath.boundTarget(270.0, -200.0, 80.0), EPS);
        assertEquals(60.0, TurretMath.boundTarget(-300.0, -200.0, 80.0), EPS);
    }

    @Test
    public void aimTargetAddsTheTagOffsetToTheCurrentAngle() {
        assertEquals(40.0, TurretMath.aimTarget(30.0, 10.0, 1.0, 360.0), EPS);
        assertEquals(20.0, TurretMath.aimTarget(30.0, 10.0, -1.0, 360.0), EPS);
        assertEquals(10.0, TurretMath.aimTarget(355.0, 15.0, 1.0, 360.0), EPS);
        assertEquals(80.0, TurretMath.aimTarget(70.0, 30.0, 1.0, -200.0, 80.0), EPS);
    }

    @Test
    public void powerIsBlockedOnlyWhenPushingPastALimit() {
        assertEquals(0.0, TurretMath.limitPower(0.3, 360.0, 360.0), EPS);
        assertEquals(-0.3, TurretMath.limitPower(-0.3, 360.0, 360.0), EPS);
        assertEquals(0.0, TurretMath.limitPower(-0.3, -361.0, 360.0), EPS);
        assertEquals(0.3, TurretMath.limitPower(0.3, 100.0, 360.0), EPS);
    }

    @Test
    public void powerRespectsAsymmetricTurretLimits() {
        assertEquals(0.0, TurretMath.limitPower(0.3, 80.0, -200.0, 80.0), EPS);
        assertEquals(-0.3, TurretMath.limitPower(-0.3, 80.0, -200.0, 80.0), EPS);
        assertEquals(0.0, TurretMath.limitPower(-0.3, -200.0, -200.0, 80.0), EPS);
        assertEquals(0.3, TurretMath.limitPower(0.3, -200.0, -200.0, 80.0), EPS);
    }

    @Test
    public void positionPowerIsProportionalCappedAndQuietNearTheTarget() {
        assertEquals(0.06, TurretMath.positionPower(10.0, 0.006, 0.45, 0.5), EPS);
        assertEquals(0.45, TurretMath.positionPower(300.0, 0.006, 0.45, 0.5), EPS);
        assertEquals(-0.45, TurretMath.positionPower(-300.0, 0.006, 0.45, 0.5), EPS);
        assertEquals(0.0, TurretMath.positionPower(0.4, 0.006, 0.45, 0.5), EPS);
    }

    @Test
    public void positionPowerUsesMinimumOnlyOutsideToleranceAndWithinMaximum() {
        assertEquals(0.08, TurretMath.positionPower(1.0, 0.006, 0.45, 0.5, 0.08), EPS);
        assertEquals(-0.08, TurretMath.positionPower(-1.0, 0.006, 0.45, 0.5, 0.08), EPS);
        assertEquals(0.0, TurretMath.positionPower(0.4, 0.006, 0.45, 0.5, 0.08), EPS);
        assertEquals(0.10, TurretMath.positionPower(300.0, 0.006, 0.10, 0.5, 0.25), EPS);
    }
}
