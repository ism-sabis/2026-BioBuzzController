package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Park - Blue Garden", group = "BioBuzz Parking Test")
public final class BlueGardenPark extends BioBuzzParkingAuto {
    @Override protected BioBuzzParkingPaths.Route route() {
        return BioBuzzParkingPaths.Route.BLUE_GARDEN;
    }
}
