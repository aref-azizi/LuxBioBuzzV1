package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@Configurable
@TeleOp(name = "Turret Positional Aim Test", group = "Testing")
public class TurretTest extends OpMode {

    // =========================================
    // Dashboard Editable Robot Pose
    // =========================================

    public static double ROBOT_X       = 30.5;
    public static double ROBOT_Y       = 7.5;
    public static double ROBOT_HEADING = 180; // degrees
    public static double GOAL_X        = 57.8;
    public static double GOAL_Y        = 51.5;

    // =========================================
    // Hardware
    // =========================================
    //
    // ASSUMPTION: two Axon positional servos under "turretLeft" /
    // "turretRight". Rename these hardwareMap.get() keys if your
    // actual config differs.

    public ServoImplEx turretLeft;
    public ServoImplEx turretRight;

    // Full Axon pulse range in microseconds (FTC default is 600-2400,
    // which cuts off part of the Axon's travel). Applied on init.
    public static int PWM_MIN_US = 500;
    public static int PWM_MAX_US = 2500;

    // =========================================
    // Panels: live servo-direction toggles
    // =========================================

    public static boolean reverseLeftServo  = false;
    public static boolean reverseRightServo = false;

    // =========================================
    // Geometry / Range
    // =========================================
    //
    // Turret angle 0 deg = straight ahead relative to the robot = servo
    // position ZERO_POS (center of travel by default). Positive angles are
    // counter-clockwise, same as the field math below.
    //
    // The turret can rotate +/- (servoRangeDeg / gearRatio) / 2 from zero.
    // With gearRatio = 1 and servoRangeDeg = 355, that's +/-177.5 deg.
    // When the target crosses behind the robot (+/-180 deg), the commanded
    // position jumps from one end of the servo range to the other, i.e.
    // the turret just spins back around.

    public static double ZERO_POS      = 0.5;   // servo position that points the turret forward
    public static double gearRatio     = 1.0;   // servo shaft degrees per turret degree
    public static double servoRangeDeg = 355.0; // full travel of the servo

    // =========================================
    // Backlash compensation
    // =========================================
    //
    // Gear slack means the turret sits on one side of the slack depending on
    // which way it last moved. We bias the command by half the slack in the
    // direction of travel so the output stays loaded on the leading tooth
    // face and aims the same regardless of approach direction.
    //
    // Tune: backlashDeg = measured slack in TURRET degrees (wiggle the
    // turret by hand and read the total free play). Set to 0 to disable.
    // backlashDeadbandDeg is hysteresis so tiny target jitter doesn't flip
    // the compensation direction back and forth.

    public static double backlashDeg         = 1.0;
    public static double backlashDeadbandDeg = 0.3;

    private double refTurretDeg = 0;
    private int    backlashDir  = 1;

    // =========================================
    // Debug
    // =========================================

    private double dbgBacklashOffsetDeg = 0;
    private double dbgFieldTargetDeg = 0;
    private double dbgRelativeDeg    = 0;
    private double dbgServoPos       = 0;

    private boolean lastReverseLeft  = false;
    private boolean lastReverseRight = false;

    // =========================================
    // Init
    // =========================================

    @Override
    public void init() {
        turretLeft  = hardwareMap.get(ServoImplEx.class, "turretLeft");
        turretRight = hardwareMap.get(ServoImplEx.class, "turretRight");

        turretLeft.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        turretRight.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));

        applyDirections();
        lastReverseLeft  = reverseLeftServo;
        lastReverseRight = reverseRightServo;

        // Start pointing straight ahead (0 deg relative to robot).
        turretLeft.setPosition(ZERO_POS);
        turretRight.setPosition(ZERO_POS);
    }

    // =========================================
    // Loop
    // =========================================

    @Override
    public void loop() {

        // Live panels toggle for either servo's direction.
        if (reverseLeftServo != lastReverseLeft || reverseRightServo != lastReverseRight) {
            applyDirections();
            lastReverseLeft  = reverseLeftServo;
            lastReverseRight = reverseRightServo;
        }

        // =========================================
        // Field-centric target -> robot-relative angle in (-pi, pi]
        // =========================================

        double robotHeadingRad = Math.toRadians(ROBOT_HEADING);
        double dx = GOAL_X - ROBOT_X;
        double dy = GOAL_Y - ROBOT_Y;

        double fieldTargetAngle = Math.atan2(dy, dx);
        double relativeAngle    = wrapToPi(fieldTargetAngle - robotHeadingRad);

        // =========================================
        // Positional mapping: one linear map, no deadzone
        // =========================================

        // Clamped turret angle in servo space (jumps end-to-end when the
        // target crosses behind the robot, which is the spin-back).
        double turretDeg = clampTurretDeg(relativeAngle);

        // Direction of travel with hysteresis.
        if (Math.abs(turretDeg - refTurretDeg) > backlashDeadbandDeg) {
            backlashDir  = (turretDeg > refTurretDeg) ? 1 : -1;
            refTurretDeg = turretDeg;
        }

        double backlashOffsetDeg = backlashDir * backlashDeg / 2.0;
        double servoPos = turretDegToServoPos(turretDeg + backlashOffsetDeg);

        dbgBacklashOffsetDeg = backlashOffsetDeg;

        turretLeft.setPosition(servoPos);
        turretRight.setPosition(servoPos);

        dbgFieldTargetDeg = Math.toDegrees(fieldTargetAngle);
        dbgRelativeDeg    = Math.toDegrees(relativeAngle);
        dbgServoPos       = servoPos;

        // =========================================
        // Telemetry
        // =========================================

        telemetry.addLine("===== ROBOT =====");
        telemetry.addData("Robot X",       ROBOT_X);
        telemetry.addData("Robot Y",       ROBOT_Y);
        telemetry.addData("Robot Heading", ROBOT_HEADING);

        telemetry.addLine();

        telemetry.addLine("===== GOAL =====");
        telemetry.addData("Goal X", GOAL_X);
        telemetry.addData("Goal Y", GOAL_Y);

        telemetry.addLine();

        telemetry.addLine("===== TURRET =====");
        telemetry.addData("Field Target Deg", dbgFieldTargetDeg);
        telemetry.addData("Relative Aim Deg", dbgRelativeDeg);
        telemetry.addData("Backlash Offset",  dbgBacklashOffsetDeg);
        telemetry.addData("Servo Position",   dbgServoPos);
        telemetry.addData("Reverse Left",     reverseLeftServo);
        telemetry.addData("Reverse Right",    reverseRightServo);

        telemetry.update();
    }

    // =========================================
    // Direction helper (panels-driven)
    // =========================================

    private void applyDirections() {
        turretLeft.setDirection(reverseLeftServo
                ? Servo.Direction.REVERSE
                : Servo.Direction.FORWARD);
        turretRight.setDirection(reverseRightServo
                ? Servo.Direction.REVERSE
                : Servo.Direction.FORWARD);
    }

    // =========================================
    // Positional mapping
    // =========================================

    /**
     * Robot-relative angle (radians, 0 = forward) -> servo position.
     * Angle is wrapped to (-180, 180], scaled by gearRatio onto the servo's
     * travel, and clamped to the physical range. Crossing +/-180 wraps the
     * turret all the way around to the opposite end.
     */
    private static double clampTurretDeg(double robotRelativeRad) {
        double targetDeg = Math.toDegrees(wrapToPi(robotRelativeRad));

        // Max turret travel either side of zero, limited by the servo range.
        double turretHalfRangeDeg = Math.min(180.0, (servoRangeDeg / gearRatio) / 2.0);
        return clamp(targetDeg, -turretHalfRangeDeg, turretHalfRangeDeg);
    }

    private static double turretDegToServoPos(double turretDeg) {
        double servoOffsetDeg = turretDeg * gearRatio;
        double pos = ZERO_POS + servoOffsetDeg / servoRangeDeg;
        return clamp(pos, 0.0, 1.0);
    }

    // =========================================
    // Utility
    // =========================================

    /** Wraps an angle in radians to (-pi, pi]. */
    public static double wrapToPi(double radians) {
        double twoPi = 2.0 * Math.PI;
        radians %= twoPi;
        if (radians <= -Math.PI) {
            radians += twoPi;
        } else if (radians > Math.PI) {
            radians -= twoPi;
        }
        return radians;
    }

    private static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }
}