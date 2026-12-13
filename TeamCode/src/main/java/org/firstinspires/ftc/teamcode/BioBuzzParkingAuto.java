package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.ArrayList;
import java.util.List;

/** Shared runner for the four parking-only visualizer routes. */
public abstract class BioBuzzParkingAuto extends LinearOpMode {
    protected abstract BioBuzzParkingPaths.Route route();
    protected boolean beforePath() throws InterruptedException { return true; }
    protected String initMessage() { return "PARK ONLY; follower gains are untuned. Use a clear test area."; }

    @Override
    public final void runOpMode() throws InterruptedException {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        List<LynxModule.BulkCachingMode> previousModes = new ArrayList<>();
        for (LynxModule hub : hubs) previousModes.add(hub.getBulkCachingMode());
        Follower follower = null;
        List<DcMotorEx> driveMotors = new ArrayList<>();
        try {
            // AUTO caching ensures each follower update sees fresh encoder readings.
            for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            for (String name : new String[] {"frontLeft", "frontRight", "backLeft", "backRight"}) {
                DcMotorEx motor = hardwareMap.get(DcMotorEx.class, name);
                driveMotors.add(motor);
                motor.setPower(0.0);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            // Set motor directions before constructing the encoder localizer.
            driveMotors.get(0).setDirection(DcMotor.Direction.FORWARD);
            driveMotors.get(1).setDirection(DcMotor.Direction.REVERSE);
            driveMotors.get(2).setDirection(DcMotor.Direction.REVERSE);
            driveMotors.get(3).setDirection(DcMotor.Direction.REVERSE);

            BioBuzzParkingPaths.Route selected = route();
            Pose start = BioBuzzParkingPaths.startingPose(selected);
            PathChain path = BioBuzzParkingPaths.build(selected);
            follower = PedroPathingConfig.createFollower(hardwareMap);
            follower.setMaxPower(PedroPathingConfig.AUTO_MAX_POWER);
            telemetry.addData("Route", selected);
            telemetry.addData("Start pose", "x %.1f y %.1f heading %.0f deg",
                    start.getX(), start.getY(), Math.toDegrees(start.getHeading()));
            telemetry.addLine(initMessage());
            telemetry.addLine("Pose uses drive encoders, including heading (not the IMU).");
            telemetry.addLine("Place robot at the shown pose. Driver Station STOP or gamepad 1 Back stops.");
            telemetry.update();

            waitForStart();
            if (isStopRequested()) return;
            if (!beforePath() || !opModeIsActive() || gamepad1.back) return;
            for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            // Reset the drive encoders after START, in case the robot moved during INIT.
            follower.setPose(start);
            follower.followPath(path, false);
            double startSeconds = getRuntime();
            while (opModeIsActive() && !gamepad1.back
                    && getRuntime() - startSeconds < PedroPathingConfig.AUTO_TIMEOUT_SECONDS) {
                follower.update();
                Pose current = follower.getPose();
                if (!Double.isFinite(current.getX()) || !Double.isFinite(current.getY())
                        || !Double.isFinite(current.getHeading())) {
                    telemetry.addLine("Localization invalid; stopping.");
                    telemetry.update();
                    break;
                }
                telemetry.addData("Route / busy", "%s / %s", selected, follower.isBusy());
                telemetry.addData("Pose", "x %.1f y %.1f heading %.0f deg",
                        current.getX(), current.getY(), Math.toDegrees(current.getHeading()));
                telemetry.addData("Path", "segment %.0f, progress %.0f%%",
                        follower.getCurrentPathNumber(), follower.getPathCompletion() * 100.0);
                if (follower.isBusy()) {
                    telemetry.addData("Heading goal / error", "%.0f / %+.0f deg",
                            Math.toDegrees(follower.getClosestPointHeadingGoal()),
                            Math.toDegrees(follower.getHeadingError()));
                }
                telemetry.update();
                if (!follower.isBusy()) break;
                idle();
            }
        } finally {
            if (follower != null) follower.breakFollowing();
            for (DcMotorEx motor : driveMotors) motor.setPower(0.0);
            for (int i = 0; i < previousModes.size(); i++) {
                hubs.get(i).setBulkCachingMode(previousModes.get(i));
            }
        }
    }
}
