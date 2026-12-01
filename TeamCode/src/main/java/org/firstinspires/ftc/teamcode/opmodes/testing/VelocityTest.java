package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.utils.Christopher;
import org.firstinspires.ftc.teamcode.utils.Storage;
import org.firstinspires.ftc.teamcode.utils.subsystems.Shooter;

@TeleOp
@Configurable
public class VelocityTest extends CommandOpMode {
    Shooter shooter;
    public static double hood = 0;
    public static double velo = 0;

    public static double P = 0.001;
    public static double F = 0.000385;

    JoinedTelemetry tele;

    @Override
    public void initialize() {
        tele = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        Christopher.init(hardwareMap, Christopher.MatchState.TELEOP, Storage.alliance);
        shooter = Christopher.shooter;

        Christopher.shooter.resetHood();
        Christopher.shooter.openStopper();

        Command shoot = Christopher.shoot();

        GamepadEx samai = new GamepadEx(gamepad1);

        samai.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(shoot);

        Christopher.turret.enableAim = true;
    }

    @Override
    public void run() {
        Christopher.shooter.setHoodPercent(hood);
        Christopher.shooter.setVelocity(velo);
        Christopher.drivetrain.drive(gamepad1);
        Christopher.update();

        double intakePower = gamepad1.left_trigger;
        double transferPower = gamepad1.right_trigger;

        Christopher.intake.setPower(intakePower, transferPower);

        tele.addData("velocity", Christopher.shooter.getVelocity());
        tele.addData("target", velo);
        tele.addData("hood", hood);
        tele.addData("distance", shooter.distance);
        tele.update();
    }
}