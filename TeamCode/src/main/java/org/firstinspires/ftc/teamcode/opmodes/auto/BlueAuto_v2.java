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
@Autonomous(name = "BLUE v2 Auto", group = "Autonomous")
public class BlueAuto_v2 extends LinearOpMode {

    private Follower follower;
    private Limelight3A limelight;

    List<Integer> farSideTags = List.of(42, 43, 44, 45);
    List<Integer> closeSideTags = List.of(38, 39, 40, 41);
    private static final double FAR_SIDE_Y = 70;
    private static final long SCAN_TIMEOUT_MS = 1000;

    private List<Integer> activeTags = farSideTags;
    private int seenTag = -1;   // -1 = no relevant tag seen
    private long scanStartMs;

    /* biobuzzsolo_v2: This bot goes from the parked position infront of nearside hive to garden. Then goes to farside flower
    then nearside flower (while picking up deadballs), then goes back to park. */

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(37.8013, 8.549, 180);
    private final Pose gardenPick = poseFactory.of(9.8587, 8.8745, 180);
    private final Pose flowerPick1Start = poseFactory.of(9.8587, 8.8745, 180);
    private final Pose flowerPick1 = poseFactory.of(45.5236, 130.5359, 90);
    private final Pose flowerPick1Control1 = poseFactory.of(23.757, 71.6148, 0);
    private final Pose floorLoot1Start = poseFactory.of(45.5236, 130.5359, 90);
    private final Pose floorLoot1 = poseFactory.of(11.5246, 22.6773, 150);
    private final Pose floorLoot1Control1 = poseFactory.of(2.5359, 94.4385, 0);
    private final Pose floorLoot1Control2 = poseFactory.of(47.0041, 30.0523, 0);
    private final Pose flowerPick2Start = poseFactory.of(11.5246, 22.6773, 150);
    private final Pose flowerPick2 = poseFactory.of(11.0902, 42.833, 150);
    private final Pose parkStart = poseFactory.of(11.0902, 42.833, 150);
    private final Pose park = poseFactory.of(42.624, 10.4929, 270);
    private final Pose parkControl1 = poseFactory.of(19.6066, 19.5768, 0);
    private final Pose parkControl2 = poseFactory.of(40.5943, 26.7306, 0);

    

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                AutoShot(),
                intakeOn(),
                follow(follower, gardenPick()),
                intakeOff(),
                dropRamp(),
                AutoShot(),
                intakeOn(),
                follow(follower, flowerPick1()),
                AutoShot(),
                rampUp(),
                intakeOn(),
                follow(follower, floorLoot1()),
                AutoShot(),
                dropRamp(),
                //Should be condition that checks to see if tag fell. if so then we can take the flower and go to the other side
                //if not then we shoot flower pick 2 to the same hive.
                follow(follower, flowerPick2()),
                AutoShot(),
                rampUp(),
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

    public Path gardenPick() {
        return Paths.line(start, gardenPick).linear(start, gardenPick);
    }

    public Path flowerPick1() {
        return Paths.curve(flowerPick1Start, flowerPick1Control1, flowerPick1).linear(flowerPick1Start, flowerPick1);
    }

    public Path floorLoot1() {
        return Paths.curve(floorLoot1Start, floorLoot1Control1, floorLoot1Control2, floorLoot1).linear(floorLoot1Start, floorLoot1);
    }

    public Path flowerPick2() {
        return Paths.line(flowerPick2Start, flowerPick2).linear(flowerPick2Start, flowerPick2);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, parkControl2, park).linear(parkStart, park);
    }

    private Command AutoShot(){
        return sequential(
                instant(() -> Christopher.intake.isShooting = true),
                instant(() -> Christopher.shooter.openStopper()),
                waitMs(400),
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