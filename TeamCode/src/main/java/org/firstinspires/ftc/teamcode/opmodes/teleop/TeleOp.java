package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import static com.seattlesolvers.solverslib.util.MathUtils.clamp;

import static org.firstinspires.ftc.teamcode.utils.Christopher.intake;
import static org.firstinspires.ftc.teamcode.utils.Christopher.shooter;
import static org.firstinspires.ftc.teamcode.utils.Christopher.turret;

import org.firstinspires.ftc.teamcode.utils.Christopher;
import org.firstinspires.ftc.teamcode.utils.Storage;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp
@Configurable
public class TeleOp extends CommandOpMode {
    private GamepadEx sowmyan;
    private GamepadEx jonathan;

    // Timer and state tracking for the 400ms shooting sequence delay
    private final ElapsedTime shootDelayTimer = new ElapsedTime();
    private boolean shootingSequenceStarted = false;

    protected Christopher.Alliance selectedAlliance() {
        return Storage.alliance;
    }

    @Override
    public void initialize() {
        Christopher.init(hardwareMap, Christopher.MatchState.TELEOP, selectedAlliance());

        sowmyan = new GamepadEx(gamepad1);
        jonathan = new GamepadEx(gamepad2);

        // sowmyan controls
        sowmyan.getGamepadButton(GamepadKeys.Button.TRIANGLE)
                .whenPressed(new InstantCommand(() -> {
                    shooter.idle = !shooter.idle;
                }));

        sowmyan.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(() -> {
                    turret.enableAim = !turret.enableAim;
                }));

        jonathan.getGamepadButton(GamepadKeys.Button.SHARE)
                .whenPressed(new InstantCommand(() -> { {
                    if (Christopher.drivetrain.follower.pose().y() < 70) {
                        Pose b = new Pose(7.5, 8, Math.toRadians(0));
                        Christopher.drivetrain.follower.setPose(b);
                        Storage.pose = b;
                    }
                    else {
                        Pose b = new Pose(7.5, 133.5, Math.toRadians(0));
                        Christopher.drivetrain.follower.setPose(b);
                        Storage.pose = b;
                    }
                }
                }));

        jonathan.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenPressed(new InstantCommand(() -> {
            shooter.add -= 100;
        }));
        jonathan.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(new InstantCommand(() -> {
            shooter.add += 100;
        }));

        jonathan.getGamepadButton(GamepadKeys.Button.CROSS).whenPressed(new InstantCommand(() -> {
            shooter.add = 0;
        }));

        schedule(new SequentialCommandGroup(
                new InstantCommand(() -> shooter.resetHood()),
                new InstantCommand(() -> shooter.idle = false),
                new InstantCommand(() -> turret.enableAim = false),
                new InstantCommand(() -> intake.isShooting = false),
                new InstantCommand(Christopher::update)
        ));
    }

    public void run() {

        if (!isStarted()) {
            return;
        }

        super.run();
        Christopher.update();
        Christopher.drivetrain.drive(gamepad1);

        // Shooting sequence: Open stopper immediately, wait 400ms, then turn on the intake
        if (gamepad2.right_trigger > 0.2) {
            if (!shootingSequenceStarted) {
                shooter.openStopper();
                shootDelayTimer.reset(); // Starts/resets the 400ms countdown timer
                shootingSequenceStarted = true;
            }

            // Once 400 ms have elapsed, activate the intake to feed/shoot
            if (shootDelayTimer.milliseconds() >= 400) {
                intake.isShooting = true;
                intake.setPower(0.6, 0.6);
            } else {
                // Keep intake off during the initial 400ms window while the stopper opens
                intake.isShooting = false;
                intake.setPower(0, 0);
            }
        }
        else {
            shootingSequenceStarted = false;
            intake.isShooting = false;
            shooter.closeStopper();
        }

        // Standard intake controls (only run if NOT currently in the shooting sequence)
        if (gamepad1.left_trigger > 0.2 && !intake.isShooting) {
            intake.setPower(gamepad1.left_trigger, gamepad1.left_trigger);
        }
        else if (gamepad1.square && !intake.isShooting) {
            intake.setPower(-0.8, -0.8);
        }
        else if (!intake.isShooting){
            intake.setPower(0,0);
        }

        if (gamepad2.squareWasPressed()) {
            intake.rampDown = !intake.rampDown;
        }

        if (intake.intakePresent){
            gamepad1.rumble(500);
            gamepad2.rumble(500);
        }

        telemetry.addData("robot x ",              Christopher.drivetrain.follower.pose().x());
        telemetry.addData("robot y ",              Christopher.drivetrain.follower.pose().y());
        telemetry.addData("heading (deg) ",        Math.toDegrees(Christopher.drivetrain.follower.pose().heading()));
        telemetry.addData("HIVE target", "%s (%.2f, %.2f)", Christopher.alliance,
                Christopher.goalShooter.getX(), Christopher.goalShooter.getY());
        telemetry.addData("turret command (deg)", "%.2f", Math.toDegrees(turret.getCommandedAngle()));
        telemetry.addData("distance ",             shooter.distance);
        telemetry.addData("shooter setpoint ",     shooter.targetVelocity);
        telemetry.addData("shooter velo ",         shooter.getVelocity());
        telemetry.addData("shooter power ",        "%.2f", shooter.power);
        telemetry.addData("velo add ", shooter.add);
        telemetry.addData("ramp ", intake.rampDown);
        telemetry.update();
    }
}
