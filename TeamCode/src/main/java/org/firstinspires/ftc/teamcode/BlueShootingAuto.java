package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Shooting - Blue", group = "BioBuzz Parking Test")
public final class BlueShootingAuto extends ShootingGardenAuto {
    @Override protected boolean isRed() { return false; }
}
