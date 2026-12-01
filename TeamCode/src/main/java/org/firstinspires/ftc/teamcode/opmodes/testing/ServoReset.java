package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.utils.subsystems.Turret;

/**
 * Sets both turret servos to the "turret facing forward" position so the gears
 * can be meshed. Uses the same PWM range, direction and trims as Turret, so the
 * position matches what Turret commands for 0 degrees.
 *
 * Nothing is sent to the servos until START is pressed. Leave it running while
 * you mesh the gears, then stop it.
 */
@TeleOp(name = "ServoReset", group = "Testing")
public class ServoReset extends LinearOpMode {

    @Override
    public void runOpMode() {
        ServoImplEx left = hardwareMap.get(ServoImplEx.class, "turretLeft");
        ServoImplEx right = hardwareMap.get(ServoImplEx.class, "turretRight");

        // Same setup on both servos (read from Turret so you only tune it once)
        PwmControl.PwmRange range = new PwmControl.PwmRange(Turret.pwmMinUs, Turret.pwmMaxUs);
        left.setPwmRange(range);
        right.setPwmRange(range);

        telemetry.addLine("Ready. Press START to set both servos to the forward position.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        double leftPos = forwardPosition(0.0);
        double rightPos = forwardPosition(Turret.rightServoTrimDeg);

        left.setPosition(leftPos);
        right.setPosition(rightPos);

        while (opModeIsActive()) {
            telemetry.addData("left position", leftPos);
            telemetry.addData("right position", rightPos);
            telemetry.addLine("Holding forward. Mesh the gears, then stop.");
            telemetry.update();
        }
    }

    /** Servo position for a turret angle of 0, matching Turret.angleToPosition(0, trim). */
    private double forwardPosition(double trimDeg) {
        double range = Turret.servoRangeDeg;
        double servoDeg = Turret.reversed
                ? 180.0
                : range - 180.0;
        servoDeg += Turret.homeOffsetDeg + trimDeg;
        return Math.max(0.0, Math.min(1.0, servoDeg / range));
    }
}