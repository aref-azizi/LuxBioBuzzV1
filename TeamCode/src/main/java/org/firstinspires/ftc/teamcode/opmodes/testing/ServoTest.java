package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
@TeleOp
public class ServoTest extends OpMode {
    Servo servo, servo1;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "HoodServo");
    }

    @Override
    public void loop() {
        if (gamepad1.left_bumper){
            servo.setPosition(1);
        }
        else {
            servo.setPosition(0);
        }
    }
}
