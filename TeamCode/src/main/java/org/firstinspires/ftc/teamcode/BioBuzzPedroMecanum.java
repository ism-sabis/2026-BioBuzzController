package org.firstinspires.ftc.teamcode;

import com.pedropathing.ftc.drivetrains.Mecanum;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Pedro mecanum drive with the autonomous turn output matched to this robot. */
public final class BioBuzzPedroMecanum extends Mecanum {
    public BioBuzzPedroMecanum(HardwareMap hardwareMap, MecanumConstants constants) {
        super(hardwareMap, constants);
    }

    @Override
    public double[] calculateDrive(Vector correctivePower, Vector headingPower,
                                   Vector pathingPower, double robotHeading) {
        return super.calculateDrive(correctivePower, headingPower.times(-1.0),
                pathingPower, robotHeading);
    }
}
