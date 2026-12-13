package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BioBuzz TeleOp - Red", group = "BioBuzz")
public final class RedBioBuzzTeleOp extends BioBuzzTeleOp {
    @Override protected AllianceSelection.Alliance selectedAlliance() {
        return AllianceSelection.Alliance.RED;
    }
}
