package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Autonomous(name = "Park - Red Garden", group = "BioBuzz Parking Test")
@Disabled
public final class RedGardenPark extends BioBuzzParkingAuto {
    @Override protected BioBuzzParkingPaths.Route route() {
        return BioBuzzParkingPaths.Route.RED_GARDEN;
    }
}
