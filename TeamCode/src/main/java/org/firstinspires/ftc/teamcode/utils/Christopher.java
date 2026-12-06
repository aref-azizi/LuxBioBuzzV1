package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.geometry.Vector2d;

import org.firstinspires.ftc.teamcode.utils.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.utils.subsystems.Intake;
import org.firstinspires.ftc.teamcode.utils.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.utils.subsystems.Turret;

@Configurable
public class Christopher {
    public enum MatchState {
        AUTO,
        TELEOP
    }

    public enum Alliance {
        BLUE,
        RED
    }

    public static final Pose BLUE_START_POSE       = new Pose(30.5, 7.5, Math.toRadians(180));
    public static final Vector2d HIVE_START         = new Vector2d(57.8, 51.5);
    public static final Vector2d HIVE_DOWN          = new Vector2d(57.8, 89.5);
    // Red start-cell aim point from the intersection of two stationary sight lines.
    private static final Vector2d RED_HIVE_START   = new Vector2d(31.78, 54.41);
    private static final Vector2d RED_HIVE_DOWN    = new Vector2d(RED_HIVE_START.getX(), HIVE_DOWN.getY());


    public static MatchState matchState;
    public static Alliance   alliance;
    public static Drivetrain drivetrain;
    public static Turret turret;
    public static Intake     intake;
    public static Shooter    shooter;
    public static Pose       startPose;
    public static Vector2d   goalShooter = HIVE_START;

    public static Vector2d hiveTargetAt(double robotY) {
        boolean goalDown = robotY > 72;
        if (alliance == Alliance.RED) {
            return goalDown ? RED_HIVE_DOWN : RED_HIVE_START;
        }
        return goalDown ? HIVE_DOWN : HIVE_START;
    }

    public static void init(HardwareMap hardwareMap, MatchState matchState, Alliance alliance) {
        Christopher.matchState = matchState;

        Christopher.alliance = alliance;
        Pose initialPose = matchState == MatchState.AUTO ? startPose : Storage.pose;
        goalShooter = hiveTargetAt(initialPose.y());

        drivetrain = new Drivetrain(hardwareMap);
        turret     = new Turret(hardwareMap);   // reads Storage in constructor to restore offset
        intake     = new Intake(hardwareMap);
        shooter    = new Shooter(hardwareMap);

        Storage.alliance = alliance;

        Christopher.drivetrain.follower.setPose(initialPose);
        Christopher.drivetrain.follower.update();

        CommandScheduler.getInstance().registerSubsystem(drivetrain, turret, intake, shooter);
    }

    public static void update() {
        drivetrain.update();
        turret.update();
        intake.update();
        shooter.update();
        Storage.pose = Christopher.drivetrain.follower.pose();
    }

    public static Command shoot() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> shooter.openStopper()),
                new InstantCommand(() -> intake.isShooting = true),
                new WaitUntilCommand(() -> Christopher.shooter.controller.atSetPoint()),
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new InstantCommand(() -> {
                                    intake.setPower(1, 1);
                                }),
                                new WaitCommand(200),
                                new InstantCommand(() -> {
                                    intake.setPower(0, 0);
                                    shooter.closeStopper();
                                    intake.isShooting = false;
                                })
                        ),
                        new InstantCommand(() -> {
                            shooter.closeStopper();
                            intake.isShooting = false;
                        }),
                        () -> Christopher.shooter.controller.atSetPoint()
                )
        );
    }
}
