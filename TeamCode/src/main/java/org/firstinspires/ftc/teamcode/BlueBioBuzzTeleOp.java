package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BioBuzz TeleOp - Blue", group = "BioBuzz")
public final class BlueBioBuzzTeleOp extends BioBuzzTeleOp {
    @Override protected AllianceSelection.Alliance selectedAlliance() {
        return AllianceSelection.Alliance.BLUE;
    }
}
