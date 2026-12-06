package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.utils.Christopher;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "RED TeleOp")
public class RedTeleOp extends TeleOp {
    @Override
    protected Christopher.Alliance selectedAlliance() {
        return Christopher.Alliance.RED;
    }
}
