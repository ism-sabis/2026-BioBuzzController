package org.firstinspires.ftc.teamcode;

/** Paired shot settings measured at known Limelight target areas. */
public final class ShotCalibrationModel {
    // Rows are {target area, hood servo position, open-loop RPM reference}; sorted by target area.
    private static final double[][] POINTS = {
            {0.00300, 0.41, 5300.0},
            {0.00395, 0.41, 5000.0},
            {0.00470, 0.41, 5000.0}
    };

    private ShotCalibrationModel() { }

    public static int pointCount() { return POINTS.length; }

    /** Returns {hood position, RPM reference}; NaNs mean target area is unavailable. */
    public static double[] estimate(double targetArea) {
        if (!Double.isFinite(targetArea)) return new double[] {Double.NaN, Double.NaN};
        if (targetArea <= POINTS[0][0]) return new double[] {POINTS[0][1], POINTS[0][2]};
        for (int i = 1; i < POINTS.length; i++) {
            if (targetArea <= POINTS[i][0]) {
                double[] lower = POINTS[i - 1];
                double[] upper = POINTS[i];
                double fraction = (targetArea - lower[0]) / (upper[0] - lower[0]);
                return new double[] {
                        lower[1] + fraction * (upper[1] - lower[1]),
                        lower[2] + fraction * (upper[2] - lower[2])
                };
            }
        }
        double[] last = POINTS[POINTS.length - 1];
        return new double[] {last[1], last[2]};
    }

    public static boolean withinRange(double targetArea) {
        return Double.isFinite(targetArea)
                && targetArea >= POINTS[0][0] && targetArea <= POINTS[POINTS.length - 1][0];
    }
}
