package org.firstinspires.ftc.teamcode.utils.subsystems;

import org.firstinspires.ftc.teamcode.utils.Christopher;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;

/**
 * Turret driven by two positional Axon Mini+ servos, geared 1:1 to the turret.
 *
 * Angle convention (turret relative to robot, radians):
 *   0      = straight ahead (robot-relative), always servo position ~0.493
 *   reversed = false: +180 max positive travel, -175 max negative travel
 *   reversed = true : +175 max positive travel, -180 max negative travel
 *   (the 5 deg dead zone is always directly behind the turret)
 *
 * Positive direction is counter-clockwise (same as robot heading). If your servos
 * turn the other way, flip {@link #reversed}.
 *
 * Tracking: positional servos have a response delay, so the command is led by
 * (target angular velocity * leadTimeSec). Shoot-on-the-move aims at a virtual
 * target = goal - robotVelocity * timeOfFlight.
 */
@Configurable
public class Turret extends SubsystemBase {

    /** Hook for your time-of-flight code: distance to goal (inches) -> seconds. */
    public interface FlightTime {
        double seconds(double distanceInches);
    }

    // =========================
    // Hardware
    // =========================

    public ServoImplEx leftServo;
    public ServoImplEx rightServo;

    // =========================
    // Servo / PWM / geometry
    // =========================

    /** PWM that maps to servo position 0.0 / 1.0. Set so 0 -> 1 sweeps exactly servoRangeDeg. */
    public static double pwmMinUs = 500.0;
    public static double pwmMaxUs = 2500.0;

    /** Total physical servo travel at pwmMin..pwmMax. */
    public static double servoRangeDeg = 355.0;

    /** Flip if +angle turns the turret clockwise. Forward stays at the same servo position either way. */
    public static boolean reversed = false;

    /**
     * Servo travel (deg) on the min-position side of forward. Forward is mounted here, so a 0
     * command is always servo position servoForwardDeg / servoRangeDeg (~0.493) no matter which
     * way the servos turn. The turret's physical limits and the dead zone are derived from it.
     */
    public static double servoForwardDeg = 175.0;

    /**
     * Dead band (deg) before the turret commits to the long sweep across the dead zone.
     * Stops a target hovering behind the turret from flipping it between the two ends.
     * Raise it if the turret still flips; lower it if it holds at an end too long.
     */
    public static double wrapHysteresisDeg = 3.0;

    /** Fine mechanical trim so a 0 command points the turret straight ahead (degrees). */
    public static double homeOffsetDeg = 0.0;

    /** Per-servo trim so the two servos don't fight each other (degrees). */
    public static double rightServoTrimDeg = 0.0;

    /** Stay this far inside the physical end stops (degrees). */
    public static double edgeMarginDeg = 3;

    // =========================
    // Tracking / lead
    // =========================

    /** Total delay to lead the command by: servo response + loop latency (seconds). */
    public static double leadTimeSec = 0.05;

    /** Max amount the lead can add to the command (degrees). */
    public static double maxLeadDeg = 20.0;

    /** 0..1, higher = less smoothing / less lag on target angular velocity. */
    public static double omegaFilterAlpha = 0.5;

    /** 0..1, smoothing for robot translational velocity used in shoot-on-the-move. */
    public static double velocityFilterAlpha = 0.3;

    // =========================
    // Shoot on the move
    // =========================

    public static boolean shootOnMove = true;
    public static int tofIterations = 3;

    /** Turret axis position relative to robot center (inches): x forward, y left. */
    public static double turretOffsetX = -1.5;
    public static double turretOffsetY = 0.0;

    /** Constant aim trim added to the target (degrees). */
    public static double aimTrimDeg = 0.0;

    /**
     * Distance (inches) -> flight time (seconds), from Shooter's lookup table.
     * Looked up lazily because Christopher builds the shooter after the turret.
     */
    public FlightTime timeOfFlight = d ->
            Christopher.shooter == null ? 0.0 : Christopher.shooter.getTimeOfFlight(d);

    /** Distance (inches) to the virtual (lead-compensated) target. Telemetry only; Shooter does its own radial compensation. */
    public double aimDistance = 0.0;

    // =========================
    // Position estimate (no feedback, so this is a slew model of the commanded angle)
    // =========================

    /** Approx. servo speed, used only for the position estimate / isAtTarget. */
    public static double servoSpeedDegPerSec = 500;

    // =========================
    // Runtime State
    // =========================

    /** Where to point (radians, signed) when aiming is disabled. */
    public static double homePos = 0.0;

    public boolean enableAim = true;

    private double commandedAngle = 0.0;   // what the servos are told (signed rad)
    private double targetAngle = 0.0;      // true target without lead (signed rad)
    private double estimatedAngle = 0.0;   // slew-modeled actual angle (signed rad)

    private final ElapsedTime loopTimer = new ElapsedTime();

    // robot velocity estimation
    private boolean hasPrevPose = false;
    private double vx, vy;

    // target angular velocity estimation
    private boolean hasPrevTarget = false;
    private double prevDesired;
    private double targetOmega = 0.0;

    private boolean goalInit = false;

    // wrap state / debug
    private double lastBase = 0.0;
    private boolean baseInit = false;
    /** Counts long (>180 deg) sweeps across the dead zone. Should go up once per real crossing. */
    public int reversalCount = 0;
    /** Raw wrapped aim angle before range fitting (deg). */
    public double desiredDeg = 0.0;
    private boolean lastGoalDown = false;

    private double appliedPwmMin = -1, appliedPwmMax = -1;

    // =========================
    // Constructor
    // =========================

    public Turret(HardwareMap hMap) {
        leftServo = hMap.get(ServoImplEx.class, "turretLeft");
        rightServo = hMap.get(ServoImplEx.class, "turretRight");

        applyPwmRangeIfChanged();

        // Deliberately NOT commanding the servos here. A servo isn't driven until
        // it is given its first position, so the turret stays put during init in
        // both AUTO and TELEOP. The first update() after START sends the aim
        // target directly.
        commandedAngle = 0.0;
        targetAngle = 0.0;
        estimatedAngle = 0.0;
        loopTimer.reset();
    }

    // =========================
    // Update
    // =========================

    public void update() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        boolean dtValid = dt > 1e-4 && dt < 0.25;

        applyPwmRangeIfChanged();

        final double lo = loRad();
        final double hi = hiRad();

        // ------------------------------------------------------------
        // 1. Desired turret angle relative to robot (unclamped, signed)
        // ------------------------------------------------------------
        double desired;
        if (enableAim) {
            desired = computeAim(dt, dtValid);
        } else {
            desired = homePos;
            resetTracking();
        }

        // ------------------------------------------------------------
        // 2. Target angular velocity (for lead)
        // ------------------------------------------------------------
        if (enableAim) {
            if (hasPrevTarget && dtValid) {
                double raw = wrapToPi(desired - prevDesired) / dt;
                targetOmega += omegaFilterAlpha * (raw - targetOmega);
            } else {
                targetOmega = 0.0;
            }
            prevDesired = desired;
            hasPrevTarget = true;
        }

        // ------------------------------------------------------------
        // 3. Wrap the target into the turret's real travel window [lo, hi]
        //    (not always (-180, 180]). A target in the gap behind the turret
        //    goes to whichever end is closer.
        // ------------------------------------------------------------
        desiredDeg = Math.toDegrees(desired);
        double base = fitWithHysteresis(desired, lo, hi);
        targetAngle = base;

        // ------------------------------------------------------------
        // 4. Lead the command to cancel servo lag (never wraps across the
        //    dead zone, only clamps)
        // ------------------------------------------------------------
        double lead = 0.0;
        if (enableAim) {
            double maxLead = Math.toRadians(maxLeadDeg);
            lead = clamp(targetOmega * leadTimeSec, -maxLead, maxLead);
        }
        commandedAngle = clamp(base + lead, lo, hi);

        finishLoop(dt, dtValid);
    }

    // =========================
    // Aim computation (with shoot-on-the-move)
    // =========================

    private double computeAim(double dt, boolean dtValid) {
        Pose robotPose = Christopher.drivetrain.follower.pose();
        double rx = robotPose.x();
        double ry = robotPose.y();
        double heading = robotPose.heading();

        // Robot velocity straight from the follower (same source Shooter uses),
        // low-pass filtered. hasPrevPose just means "filter already seeded".
        double rawVx = Christopher.drivetrain.follower.velocity().vx;
        double rawVy = Christopher.drivetrain.follower.velocity().vy;
        if (hasPrevPose) {
            vx += velocityFilterAlpha * (rawVx - vx);
            vy += velocityFilterAlpha * (rawVy - vy);
        } else {
            vx = rawVx;
            vy = rawVy;
        }
        hasPrevPose = true;

        // Turret axis position on the field
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double tx = rx + turretOffsetX * cos - turretOffsetY * sin;
        double ty = ry + turretOffsetX * sin + turretOffsetY * cos;

        // Pick the goal
        double gx, gy;
        boolean goalDown = ry > 72;
        if (goalDown) {
            gx = Christopher.HIVE_DOWN.getX();
            gy = Christopher.HIVE_DOWN.getY();
            Christopher.goalShooter = Christopher.HIVE_DOWN;
        } else {
            gx = Christopher.HIVE_START.getX();
            gy = Christopher.HIVE_START.getY();
            Christopher.goalShooter = Christopher.HIVE_START;
        }
        if (goalInit && goalDown != lastGoalDown) {
            // target jumped to a different goal, don't differentiate across it
            hasPrevTarget = false;
            targetOmega = 0.0;
        }
        lastGoalDown = goalDown;
        goalInit = true;

        // Shoot on the move: aim at goal - v * tof (iterate since tof depends on distance)
        double aimX = gx;
        double aimY = gy;
        double dist = Math.hypot(gx - tx, gy - ty);
        if (shootOnMove) {
            for (int i = 0; i < Math.max(1, tofIterations); i++) {
                double tof = timeOfFlight.seconds(dist);
                aimX = gx - vx * tof;
                aimY = gy - vy * tof;
                dist = Math.hypot(aimX - tx, aimY - ty);
            }
        }
        aimDistance = dist;

        double fieldAngle = Math.atan2(aimY - ty, aimX - tx);
        return wrapToPi(fieldAngle - heading + Math.toRadians(aimTrimDeg));
    }

    // =========================
    // Output helpers
    // =========================

    private void finishLoop(double dt, boolean dtValid) {
        writeServos();

        if (dtValid) {
            double maxStep = Math.toRadians(servoSpeedDegPerSec) * dt;
            estimatedAngle += clamp(commandedAngle - estimatedAngle, -maxStep, maxStep);
        }
    }

    private void writeServos() {
        leftServo.setPosition(angleToPosition(commandedAngle, 0.0));
        rightServo.setPosition(angleToPosition(commandedAngle, rightServoTrimDeg));
    }

    /** Maps a signed turret angle (rad) to a 0..1 servo position. */
    private double angleToPosition(double angleRad, double trimDeg) {
        double deg = Math.toDegrees(angleRad);
        // Forward (0 deg) always sits at servoForwardDeg of the servo's travel.
        double servoDeg = servoForwardDeg + (reversed ? -deg : deg);
        servoDeg += homeOffsetDeg + trimDeg;
        return clamp(servoDeg / servoRangeDeg, 0.0, 1.0);
    }

    private void applyPwmRangeIfChanged() {
        if (pwmMinUs != appliedPwmMin || pwmMaxUs != appliedPwmMax) {
            PwmControl.PwmRange range = new PwmControl.PwmRange(pwmMinUs, pwmMaxUs);
            leftServo.setPwmRange(range);
            rightServo.setPwmRange(range);
            appliedPwmMin = pwmMinUs;
            appliedPwmMax = pwmMaxUs;
        }
    }

    private void resetTracking() {
        hasPrevPose = false;
        hasPrevTarget = false;
        targetOmega = 0.0;
        vx = 0.0;
        vy = 0.0;
    }

    /** Upper end of the turret's legal angle window (rad, CCW positive). */
    private static double hiRad() {
        double deg = reversed
                ? (servoForwardDeg - edgeMarginDeg)
                : (servoRangeDeg - servoForwardDeg - edgeMarginDeg);
        return Math.toRadians(deg);
    }

    /** Lower end of the turret's legal angle window (rad, CCW positive). */
    private static double loRad() {
        double deg = reversed
                ? (servoForwardDeg - servoRangeDeg + edgeMarginDeg)
                : (-servoForwardDeg + edgeMarginDeg);
        return Math.toRadians(deg);
    }

    // =========================
    // Public Accessors
    // =========================

    /** Estimated turret angle, 0..2PI (kept for compatibility with the old class). */
    public double getNormalizedAngle() {
        return wrapToTwoPi(estimatedAngle);
    }

    public double getAngle() {
        return getNormalizedAngle();
    }

    /** Estimated turret angle, signed: -175..+180 degrees in radians. */
    public double getSignedAngle() {
        return estimatedAngle;
    }

    /** True target (no lead), 0..2PI. */
    public double getTargetAngle() {
        return wrapToTwoPi(targetAngle);
    }

    /** What the servos are currently commanded to, signed radians. */
    public double getCommandedAngle() {
        return commandedAngle;
    }

    public double getTargetAngularVelocity() {
        return targetOmega;
    }

    /** True when the estimated turret angle is within tolDeg of the true target. */
    public boolean isAtTarget(double tolDeg) {
        return Math.abs(estimatedAngle - targetAngle) < Math.toRadians(tolDeg);
    }

    // =========================
    // Utility
    // =========================

    public static double wrapToTwoPi(double radians) {
        double wrapped = radians % (2.0 * Math.PI);
        if (wrapped < 0) wrapped += 2.0 * Math.PI;
        return wrapped;
    }

    /** Wraps to (-PI, PI]. */
    public static double wrapToPi(double radians) {
        double w = wrapToTwoPi(radians);
        return w > Math.PI ? w - 2.0 * Math.PI : w;
    }

    /**
     * Like fitToRange, but with hysteresis around the dead zone. Inside the gap it stays on the
     * side it was already on, and it only commits to the long reversal sweep once the target is
     * wrapHysteresisDeg clear of the gap, so jitter near the gap can't flip the turret back and forth.
     */
    private double fitWithHysteresis(double angle, double lo, double hi) {
        double plain = fitToRange(angle, lo, hi);
        if (!baseInit) {
            baseInit = true;
            lastBase = plain;
            return plain;
        }

        double h = Math.toRadians(wrapHysteresisDeg);
        double u = lo + wrapToTwoPi(angle - lo);          // [lo, lo + 2PI)
        boolean onHighSide = lastBase >= 0.5 * (lo + hi);
        double base;

        if (u > hi) {
            // In the dead zone: stay on the side we were already on.
            base = onHighSide ? hi : lo;
        } else if (u < lo + h && lastBase - u > Math.PI) {
            // Target just crossed onto the low side but we're parked at the high end: wait.
            base = lastBase;
        } else if (u > hi - h && u - lastBase > Math.PI) {
            // Target just crossed onto the high side but we're parked at the low end: wait.
            base = lastBase;
        } else {
            base = u;
        }

        if (Math.abs(base - lastBase) > Math.PI) reversalCount++;
        lastBase = base;
        return base;
    }

    /**
     * Maps any angle onto the equivalent angle inside [lo, hi] (the turret's real travel).
     * If the angle lands in the dead zone between hi and lo + 2PI, returns the closer end.
     */
    private static double fitToRange(double angle, double lo, double hi) {
        double w = lo + wrapToTwoPi(angle - lo);   // [lo, lo + 2PI)
        if (w <= hi) return w;
        return (w - hi) < (lo + 2.0 * Math.PI - w) ? hi : lo;
    }

    private static double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }
}