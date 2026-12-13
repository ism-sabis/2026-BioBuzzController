package org.firstinspires.ftc.teamcode;

import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;

/** Parking-only routes exported from the Pedro visualizer, using Pedro 2.1.2. */
public final class BioBuzzParkingPaths {
    public enum Route { RED_LOADING, RED_GARDEN, BLUE_LOADING, BLUE_GARDEN }

    private BioBuzzParkingPaths() { }

    /** The initial heading matches the first path's interpolation in the visualizer export. */
    public static Pose startingPose(Route route) {
        switch (route) {
            case RED_LOADING: return pose(61.52560050380575, 132.39023689733017, 90);
            case RED_GARDEN: return pose(56, 8, 270);
            case BLUE_LOADING: return pose(109.31450731584454, 8.149338090639944, 270);
            case BLUE_GARDEN: return pose(101.25012508986178, 132.69920844327177, 90);
            default: throw new IllegalArgumentException("Unknown parking route");
        }
    }

    public static PathChain build(Route route) {
        Pose start = startingPose(route);
        switch (route) {
            case RED_LOADING: {
                Pose turn = point(61.824265291319676, 119.77994779923974);
                Path first = new Path(new BezierLine(start, turn));
                first.setTangentHeadingInterpolation();
                first.reverseHeadingInterpolation();
                Path second = new Path(visualizerThrough(turn,
                        point(39.56543270467697, 119.58207987365454),
                        point(14.075328675926833, 115.85078984766334)));
                second.setTangentHeadingInterpolation();
                return new PathChain(first, second);
            }
            case RED_GARDEN: {
                Pose firstEnd = point(55.442946390988325, 27.284588331895854);
                Pose secondEnd = point(15.523055267165857, 29.21819165984582);
                Path first = new Path(new BezierLine(start, firstEnd));
                first.setTangentHeadingInterpolation();
                first.reverseHeadingInterpolation();
                Path second = new Path(new BezierLine(firstEnd, secondEnd));
                second.setTangentHeadingInterpolation();
                Path third = new Path(visualizerThrough(secondEnd,
                        point(16.230566442923987, 62.72968001813208),
                        point(9.893793775412524, 96.28718949370777)));
                third.setTangentHeadingInterpolation();
                return new PathChain(first, second, third);
            }
            case BLUE_LOADING: {
                Pose turn = point(109.91185967840431, 37.94141796585123);
                Path first = line(start, turn, 270, 0);
                Path second = new Path(new BezierLine(turn,
                        point(140.59991474972574, 40.46135700283654)));
                second.setTangentHeadingInterpolation();
                return new PathChain(first, second);
            }
            case BLUE_GARDEN: {
                Pose firstEnd = point(101.39946318050173, 110.22217327309157);
                Pose secondEnd = point(118.63536419890306, 107.98846796268742);
                Path first = line(start, firstEnd, 90, 0);
                Path second = new Path(new BezierLine(firstEnd, secondEnd));
                second.setTangentHeadingInterpolation();
                Path third = new Path(new BezierLine(secondEnd,
                        point(130.8820256781003, 23.496333635629398)));
                third.setTangentHeadingInterpolation();
                return new PathChain(first, second, third);
            }
            default: throw new IllegalArgumentException("Unknown parking route");
        }
    }

    private static Path line(Pose start, Pose end, double startHeading, double endHeading) {
        Path path = new Path(new BezierLine(start, end));
        path.setLinearHeadingInterpolation(Math.toRadians(startHeading), Math.toRadians(endHeading));
        return path;
    }

    private static Pose point(double x, double y) { return new Pose(x, y); }

    /** Pedro 3's visualizer places through-points at equally spaced Bézier parameters.
     * Pedro 2's through() uses different math, so construct the equivalent controls explicitly. */
    private static BezierCurve visualizerThrough(Pose start, Pose middle, Pose end) {
        Pose control = point(2 * middle.getX() - (start.getX() + end.getX()) / 2,
                2 * middle.getY() - (start.getY() + end.getY()) / 2);
        return new BezierCurve(start, control, end);
    }

    private static Pose pose(double x, double y, double headingDegrees) {
        return new Pose(x, y, Math.toRadians(headingDegrees));
    }
}
