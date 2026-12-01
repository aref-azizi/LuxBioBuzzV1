package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.utils.Christopher;

import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;

@Disabled
@Autonomous(name = "BLUE partner Auto", group = "Autonomous")
public class BlueAuto_partner extends LinearOpMode {

    private Follower follower;
    private Limelight3A limelight;

    List<Integer> farSideTags = List.of(42, 43, 44, 45);
    List<Integer> closeSideTags = List.of(38, 39, 40, 41);
    private static final double FAR_SIDE_Y = 70;
    private static final long SCAN_TIMEOUT_MS = 1000;

    private List<Integer> activeTags = farSideTags;
    private int seenTag = -1;   // -1 = no relevant tag seen
    private long scanStartMs;

    /* biobuzzsolo_v3: This bot goes from farside flower, to nearside flower, then garden, then parks infront of nearside hive. */
    
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(8.1805, 107.4389, 90);
    private final Pose flowerPick1 = poseFactory.of(46.4471, 128.9207, 90);
    private final Pose flowerPick2Start = poseFactory.of(46.4471, 128.9207, 90);
    private final Pose flowerPick2 = poseFactory.of(11.7222, 45.2989, 180);
    private final Pose gardenPickStart = poseFactory.of(11.7222, 45.2989, 180);
    private final Pose gardenPick = poseFactory.of(11.5212, 9.2008, 180);
    private final Pose gardenPickControl1 = poseFactory.of(28.9422, 52.683, 0);
    private final Pose gardenPickControl2 = poseFactory.of(67.6654, 27.3115, 0);
    private final Pose gardenPickControl3 = poseFactory.of(48.3221, 3.0514, 0);
    private final Pose park = poseFactory.of(56.9259, 8.9486, 179.6817);

    

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                AutoShot(),
                intakeOn(),
                dropRamp(),
                follow(follower, flowerPick1()),
                AutoShot(),
                intakeOff(),
                rampUp(),
                intakeOn(),
                dropRamp(),
                follow(follower, flowerPick2()),
                AutoShot(),
                rampUp(),
                intakeOff(), //this makes no sense physically, it would take so long for it to turn on and off.
                intakeOn(),
                follow(follower, gardenPick()),
                AutoShot(),
                intakeOff(),
                follow(follower, park())

        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Christopher must be initialized before anything touches its subsystems.
        // startPose has to be set first because init() uses it in AUTO.
        Christopher.startPose = start;
        Christopher.init(hardwareMap, Christopher.MatchState.AUTO, Christopher.Alliance.BLUE);
        follower = Christopher.drivetrain.follower;

        limelight = hardwareMap.get(Limelight3A.class, "limelight"); // must match your hardware config name
        limelight.pipelineSwitch(3);
        limelight.start();

        waitForStart();
        if (isStopRequested()) return;
        schedule(autoRoutine());

        while (opModeIsActive()) {
            Christopher.update();
            // If Drivetrain.update() does NOT call follower.update(), uncomment this (it does):
            // follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("seenTag", seenTag);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        limelight.stop();
    }

    public Path flowerPick1() {
        return Paths.line(start, flowerPick1).constant(flowerPick1);
    }

    public Path flowerPick2() {
        return Paths.line(flowerPick2Start, flowerPick2).linear(flowerPick2Start, flowerPick2);
    }

    public Path gardenPick() {
        return Paths.curve(gardenPickStart, gardenPickControl1, gardenPickControl2, gardenPickControl3, gardenPick).linear(gardenPickStart, gardenPick);
    }

    public Path park() {
        return Paths.line(gardenPick, park).reverseTangent();
    }

    private Command AutoShot(){
        return sequential(
                instant(() -> Christopher.intake.isShooting = true),
                instant(() -> Christopher.shooter.openStopper()),
                instant(() -> Christopher.intake.setPower(1,1)),
                waitMs(300),
                instant(() -> Christopher.shooter.closeStopper()),
                instant(() -> Christopher.intake.isShooting = false)
        );
    }

    private Command dropRamp(){
        return instant(() -> Christopher.intake.rampDown = true);
    }

    private Command rampUp(){
        return instant(() -> Christopher.intake.rampDown = false);
    }

    private Command intakeOn(){
        return instant(() -> Christopher.intake.setPower(1,1));
    }

    private Command intakeOff(){
        return instant(() -> Christopher.intake.setPower(0,0));
    }

    private int readTag() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return -1;
        if (result.getStaleness() > 100) return -1;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (activeTags.contains(tag.getFiducialId())) return tag.getFiducialId();
        }
        return -1;
    }

    private Command scanTags() {
        return sequential(
                waitMs(2000),
                instant(() -> {
                    // tag set is chosen here, at the moment the scan starts
                    activeTags = follower.pose().y() > FAR_SIDE_Y ? farSideTags : closeSideTags;
                    seenTag = -1;
                    scanStartMs = System.currentTimeMillis();
                }),
                waitUntil(() -> {
                    int found = readTag();
                    if (found != -1) seenTag = found;
                    return seenTag != -1
                            || System.currentTimeMillis() - scanStartMs > SCAN_TIMEOUT_MS;
                })
        );
    }

}