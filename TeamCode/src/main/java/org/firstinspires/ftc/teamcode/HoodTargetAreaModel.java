package org.firstinspires.ftc.teamcode;

/** Piecewise-linear lookup from Limelight target area to hood servo position. */
public final class HoodTargetAreaModel {
    // Each row is {Limelight ta, measured hood servo position}. Add each confirmed sample here.
    private static final double[][] CALIBRATION_POINTS = {
            {0.00484, 0.464}
    };

    private HoodTargetAreaModel() { }

    public static int calibrationPointCount() {
        return CALIBRATION_POINTS.length;
    }

    /** Interpolates between samples and holds the nearest endpoint outside the sampled range. */
    public static double hoodPositionForTargetArea(double targetArea) {
        if (!Double.isFinite(targetArea) || CALIBRATION_POINTS.length == 0) {
            return RobotConfig.clampHoodPosition(RobotConfig.HOOD_POSITION);
        }

        double lowerTa = Double.NEGATIVE_INFINITY;
        double lowerHood = RobotConfig.HOOD_POSITION;
        double upperTa = Double.POSITIVE_INFINITY;
        double upperHood = RobotConfig.HOOD_POSITION;
        boolean hasLower = false;
        boolean hasUpper = false;

        for (double[] point : CALIBRATION_POINTS) {
            double pointTa = point[0];
            double pointHood = point[1];
            if (targetArea == pointTa) return RobotConfig.clampHoodPosition(pointHood);
            if (pointTa < targetArea && (!hasLower || pointTa > lowerTa)) {
                lowerTa = pointTa;
                lowerHood = pointHood;
                hasLower = true;
            }
            if (pointTa > targetArea && (!hasUpper || pointTa < upperTa)) {
                upperTa = pointTa;
                upperHood = pointHood;
                hasUpper = true;
            }
        }

        if (!hasLower) return RobotConfig.clampHoodPosition(upperHood);
        if (!hasUpper) return RobotConfig.clampHoodPosition(lowerHood);

        double fraction = (targetArea - lowerTa) / (upperTa - lowerTa);
        double hood = lowerHood + fraction * (upperHood - lowerHood);
        return RobotConfig.clampHoodPosition(hood);
    }
}
