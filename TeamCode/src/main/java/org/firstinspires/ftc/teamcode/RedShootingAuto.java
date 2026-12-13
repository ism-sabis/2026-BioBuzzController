package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Shooting - Red", group = "BioBuzz Parking Test")
public final class RedShootingAuto extends ShootingGardenAuto {
    @Override protected boolean isRed() { return true; }
}
