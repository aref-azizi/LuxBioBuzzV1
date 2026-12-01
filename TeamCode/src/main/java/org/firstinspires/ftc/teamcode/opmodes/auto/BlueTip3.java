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
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.utils.Christopher;

import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;

@Autonomous(name = "BLUE 3 Tip Auto", group = "Autonomous")
public class BlueTip3 extends LinearOpMode {

    private Follower follower;
    private Limelight3A limelight;

    List<Integer> farSideTags = List.of(42, 43, 44, 45);
    List<Integer> closeSideTags = List.of(38, 39, 40, 41);
    private static final double FAR_SIDE_Y = 70;
    private static final long SCAN_TIMEOUT_MS = 1000;

    private List<Integer> activeTags = farSideTags;
    private int seenTag = -1;   // -1 = no relevant tag seen
    private long scanStartMs;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(30.5, 7.5, 180);
    private final Pose gardenPick = poseFactory.of(8.2923, 7.3085, 180);
    private final Pose shootGardenStart = poseFactory.of(8.2923, 7.3085, 180);
    private final Pose shootGarden = poseFactory.of(46.6721, 116.9817, 90);
    private final Pose shootGardenControl1 = poseFactory.of(27.6776, 108.4366, 0);
    private final Pose flowerPick1 = poseFactory.of(46.6048, 129.3252, 90);
    private final Pose checkLL1 = poseFactory.of(46.7153, 116.6771, 270);
    private final Pose checkLL1Segment1Start = poseFactory.of(46.7153, 116.6771, 90);
    private final Pose checkLL1Segment1End = poseFactory.of(46.7153, 116.6771, 90);
    private final Pose checkLL1Segment2Start = poseFactory.of(46.7153, 116.6771, 90);
    private final Pose checkLL1Segment2End = poseFactory.of(46.7153, 116.6771, 270);
    private final Pose alliancePick = poseFactory.of(9.9564, 114.6882, -87.8949);
    private final Pose alliancePickControl1 = poseFactory.of(8.9709, 141.5, 0);
    private final Pose flowerPick21 = poseFactory.of(20.2537, 46.9651, 180);
    private final Pose flowerPick21Control1 = poseFactory.of(28.02, 105.1629, 0);
    private final Pose flowerPick22 = poseFactory.of(12.4611, 46.9722, 179.9472);
    private final Pose reversePark = poseFactory.of(12.7933, 90.2473, 270);
    private final Pose reverseParkControl1 = poseFactory.of(21.304, 73.3439, 0);
    private final Pose contdShootFlowerStart = poseFactory.of(20.2537, 46.9651, 180);
    private final Pose contdShootFlower = poseFactory.of(20.8791, 15.4851, 0);
    private final Pose lastIntake = poseFactory.of(61.0303, 8.8422, -85.0893);
    private final Pose lastIntakeControl1 = poseFactory.of(57.3682, 51.4659, 0);
    private final Pose contdParkStart = poseFactory.of(61.0303, 8.8422, 270);
    private final Pose contdPark = poseFactory.of(12.1699, 92.4941, 270);
    private final Pose contdParkControl1 = poseFactory.of(21.0341, 47.036, 0);
    private final Pose allianceShotContdStart = poseFactory.of(9.9564, 114.6882, 270);
    private final Pose allianceShotContd = poseFactory.of(43.2506, 11.9453, 180);
    private final Pose allianceShotContdControl1 = poseFactory.of(50.3694, 137.774, 0);
    private final Pose allianceShotContdControl2 = poseFactory.of(11.2682, 32.8842, 0);
    private final Pose flower21Alliance = poseFactory.of(22.6081, 46.5461, 180);
    private final Pose flower22Alliance = poseFactory.of(13.5151, 46.5351, -179.9307);
    private final Pose flower22ShotAlliance = poseFactory.of(46.7231, 12.0977, 180);
    private final Pose allianceContdParkStart = poseFactory.of(46.7231, 12.0977, 180);
    private final Pose allianceContdPark = poseFactory.of(14.9969, 123.8887, 90);
    private final Pose allianceContdParkControl1 = poseFactory.of(8.2462, 41.5083, 0);
    private final Pose allianceContdParkControl2 = poseFactory.of(55.5332, 141.5, 0);


    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(1500),
                AutoShot(),
                intakeOn(),
                follow(follower, gardenPick()),
                intakeOff(),
                follow(follower, shootGarden()),
                waitMs(1500),
                AutoShot(),
                dropRamp(),
                intakeOn(),
                follow(follower, flowerPick1()),
                waitMs(1500),
                follow(follower, checkLL1()),
                intakeOff(),
                rampUp(),
                scanTags(),
                intakeOn(),
                follow(follower, alliancePick()),
                waitMs(1000),
                intakeOff(),
                conditional(
                        // a tag was seen: reverse route
                        () -> seenTag != -1,
                        sequential(
                                follow(follower, shootAllianceReturn()),
                                AutoShot(),
                                scanTags(),
                                follow(follower, flowerPick21()),
                                dropRamp(),
                                intakeOn(),
                                follow(follower, flowerPick22()),
                                waitMs(1000),
                                conditional(
                                        // a tag was seen: reverse route
                                        () -> seenTag != -1,
                                        sequential(
                                                follow(follower, reversePick22()),
                                                rampUp(),
                                                intakeOff(),
                                                follow(follower, reversePick21()),
                                                AutoShot(),
                                                follow(follower, reversePark())
                                        ),
                                        // nothing seen (-1): continued route
                                        sequential(
                                                follow(follower, reversePick22()),
                                                rampUp(),
                                                intakeOff(),
                                                follow(follower, contdShootFlower()),
                                                AutoShot(),
                                                intakeOn(),
                                                follow(follower, lastIntake()),
                                                AutoShot(),
                                                intakeOff(),
                                                follow(follower, contdPark())
                                        )
                                )
                        ),
                        // nothing seen (-1): continued route
                        sequential(
                                follow(follower, allianceShotContd()),
                                AutoShot(),
                                follow(follower, flower21Alliance()),
                                dropRamp(),
                                intakeOn(),
                                follow(follower, flower22Alliance()),
                                waitMs(1000),
                                intakeOff(),
                                follow(follower, flower22ShotAlliance()),
                                rampUp(),
                                AutoShot(),
                                follow(follower, allianceContdPark())
                        )
                )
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
        Christopher.shooter.idle = true;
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
    public Path shootGarden() {
        return Paths.curve(shootGardenStart, shootGardenControl1, shootGarden).linear(shootGardenStart, shootGarden);
    }
    public Path flowerPick1() {
        return Paths.line(shootGarden, flowerPick1).constant(flowerPick1);
    }
    public Path checkLL1() {
        return Paths.line(flowerPick1, checkLL1).heading(Interpolator.piecewise().until(0.7, Interpolator.linear(checkLL1Segment1Start, checkLL1Segment1End)).until(1, Interpolator.linear(checkLL1Segment2Start, checkLL1Segment2End)));
    }
    public Path flowerPick21() {
        return Paths.curve(checkLL1, flowerPick21Control1, flowerPick21).linear(checkLL1, flowerPick21);
    }
    public Path flowerPick22() {
        return Paths.line(flowerPick21, flowerPick22).tangent();
    }
    public Path reversePick22() {
        return Paths.line(flowerPick22, flowerPick21).tangent();
    }
    public Path reversePick21() {
        return Paths.curve(flowerPick21, flowerPick21Control1, checkLL1).linear(flowerPick21, checkLL1);
    }
    public Path reversePark() {
        return Paths.curve(checkLL1, reverseParkControl1, reversePark).constant(reversePark);
    }
    public Path contdShootFlower() {
        return Paths.line(contdShootFlowerStart, contdShootFlower).linear(contdShootFlowerStart, contdShootFlower);
    }
    public Path lastIntake() {
        return Paths.curve(contdShootFlower, lastIntakeControl1, lastIntake).tangent();
    }
    public Path contdPark() {
        return Paths.curve(contdParkStart, contdParkControl1, contdPark).linear(contdParkStart, contdPark);
    }
    public Path alliancePick() {
        return Paths.curve(checkLL1, alliancePickControl1, alliancePick).tangent();
    }
    public Path shootAllianceReturn() {
        return Paths.line(alliancePick, checkLL1).constant(checkLL1);
    }
    public Path allianceShotContd() {
        return Paths.curve(allianceShotContdStart, allianceShotContdControl1, allianceShotContdControl2, allianceShotContd).linear(allianceShotContdStart, allianceShotContd);
    }
    public Path flower21Alliance() {
        return Paths.line(allianceShotContd, flower21Alliance).constant(flower21Alliance);
    }

    public Path flower22Alliance() {
        return Paths.line(flower21Alliance, flower22Alliance).tangent();
    }

    public Path flower22ShotAlliance() {
        return Paths.line(flower22Alliance, flower22ShotAlliance).constant(flower22ShotAlliance);
    }

    public Path allianceContdPark() {
        return Paths.curve(allianceContdParkStart, allianceContdParkControl1, allianceContdParkControl2, allianceContdPark).linear(allianceContdParkStart, allianceContdPark);
    }

    private Command AutoShot(){
        return sequential(
                instant(() -> Christopher.intake.isShooting = true),
                instant(() -> Christopher.shooter.openStopper()),
                waitMs(400),
                instant(() -> Christopher.intake.setPower(1,0.8)),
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
        return instant(() -> Christopher.intake.setPower(1,0.5));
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