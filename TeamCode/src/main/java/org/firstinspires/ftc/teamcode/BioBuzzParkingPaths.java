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
            case RED_LOADING: return pose(34.6443, 139.1106, 89.6991);
            case RED_GARDEN: return pose(37.9298, 7.4026, -90.1179);
            case BLUE_LOADING: return pose(105.581, 8.5974, 270);
            case BLUE_GARDEN: return pose(101.6982, 133.2966, 90);
            default: throw new IllegalArgumentException("Unknown parking route");
        }
    }

    public static PathChain build(Route route) {
        Pose start = startingPose(route);
        switch (route) {
            case RED_LOADING: {
                Pose turn = point(34.495, 110.6702);
                Path first = new Path(new BezierLine(start, turn));
                first.setTangentHeadingInterpolation();
                first.reverseHeadingInterpolation();
                Path second = new Path(new BezierLine(turn,
                        point(13.6273, 110.4745)));
                second.setTangentHeadingInterpolation();
                return new PathChain(first, second);
            }
            case RED_GARDEN: {
                Pose firstEnd = point(37.9701, 26.9859);
                Pose secondEnd = point(18.3605, 27.2768);
                Path first = new Path(new BezierLine(start, firstEnd));
                first.setTangentHeadingInterpolation();
                first.reverseHeadingInterpolation();
                Path second = new Path(new BezierLine(firstEnd, secondEnd));
                second.setTangentHeadingInterpolation();
                Path third = new Path(new BezierLine(secondEnd,
                        point(17.3608, 100.4687)));
                third.setTangentHeadingInterpolation();
                return new PathChain(first, second, third);
            }
            case BLUE_LOADING: {
                Pose turn = point(105.581, 36);
                Path first = line(start, turn, 270, 0);
                Path second = new Path(new BezierLine(turn,
                        point(122.5297, 35.8318)));
                second.setTangentHeadingInterpolation();
                return new PathChain(first, second);
            }
            case BLUE_GARDEN: {
                Pose firstEnd = point(101.8475, 110.3715);
                Pose secondEnd = point(114.9019, 110.3779);
                Path first = line(start, firstEnd, 90, 0);
                Path second = new Path(new BezierLine(firstEnd, secondEnd));
                second.setTangentHeadingInterpolation();
                Path third = new Path(new BezierLine(secondEnd,
                        point(126.5512, 29.1713)));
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
