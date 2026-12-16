package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.junit.Test;

import java.lang.reflect.Proxy;
import static org.junit.Assert.assertEquals;

public class FieldPoseEstimatorTest {
    private double yaw;
    private int reads;

    private FieldPoseEstimator estimator(double direction) {
        ClassLoader loader = getClass().getClassLoader();
        DcMotorEx wheel = (DcMotorEx) Proxy.newProxyInstance(loader, new Class<?>[] {DcMotorEx.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("getCurrentPosition")) return 0;
                    if (method.getName().equals("getDirection")) return DcMotor.Direction.FORWARD;
                    throw new AssertionError(method);
                });
        IMU imu = (IMU) Proxy.newProxyInstance(loader, new Class<?>[] {IMU.class},
                (proxy, method, args) -> {
                    if (!method.getName().equals("getRobotYawPitchRollAngles")) {
                        throw new AssertionError(method);
                    }
                    reads++;
                    return new YawPitchRollAngles(AngleUnit.RADIANS, yaw, 0.0, 0.0, reads);
                });
        return new FieldPoseEstimator(wheel, wheel, wheel, wheel, imu, direction);
    }

    @Test public void turretAndTelemetryShareThePoseSample() {
        FieldPoseEstimator pose = estimator(1.0);
        yaw = 0.3;
        pose.reset();
        assertEquals(0.0, pose.headingRadians(), 0.0);
        yaw = 0.5;
        pose.update();
        yaw = 0.7;
        assertEquals(0.2, pose.headingRadians(), 1e-6);
        assertEquals(0.2, pose.headingRadians(), 1e-6);
        assertEquals(2, reads);
        pose.update();
        assertEquals(0.4, pose.headingRadians(), 1e-6);
        assertEquals(3, reads);
        pose.reset();
        assertEquals(0.0, pose.headingRadians(), 0.0);
    }

    @Test public void headingStillRespectsDirectionAndWrapsAtPi() {
        FieldPoseEstimator pose = estimator(-1.0);
        yaw = Math.PI - 0.05;
        pose.reset();
        yaw = -Math.PI + 0.05;
        pose.update();
        assertEquals(-0.1, pose.headingRadians(), 1e-6);
        assertEquals(2, reads);
    }
}
