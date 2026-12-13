package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Park - Red Loading", group = "BioBuzz Parking Test")
public final class RedLoadingPark extends BioBuzzParkingAuto {
    @Override protected BioBuzzParkingPaths.Route route() {
        return BioBuzzParkingPaths.Route.RED_LOADING;
    }
}
