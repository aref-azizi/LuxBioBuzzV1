package org.firstinspires.ftc.teamcode.utils.subsystems;

import static com.seattlesolvers.solverslib.util.MathUtils.clamp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.teamcode.utils.Christopher;


@Configurable
public class Shooter extends SubsystemBase {
    public Motor shooter1;
    public Motor shooter2;
    public Servo hood;
    public ServoEx stopper;

    public boolean idle = false;
    public int add;

    public static double P = 0.004;//0.006 0.000389
    public static double D = 0.0;
    public static double F = 0.0007;//0.0008
    public PIDFController controller = new PIDFController(P, 0, D, F);
    public static double TOLERANCE = 100;
    public static final double MAX_TARGET_VELOCITY = 1275; // Encoder ticks per second
    private static final double MAX_MOTOR_POWER = 0.90;
    private final FlywheelPowerLimiter powerLimiter = new FlywheelPowerLimiter();

    public static double STOPPER_OPEN = 0.95;
    public static double STOPPER_CLOSED = 0.5;

    public static double HOOD_MIN = 0;
    public static double HOOD_MAX = 1;

    public static double HOOD_NEAR = 0;

    InterpLUT lutVelocity = new InterpLUT();
    InterpLUT lutHood = new InterpLUT();

    // =========================
    // Time-of-Flight LUT (shoot-on-the-move)
    // =========================
    // Maps distance (inches) -> ball flight time (seconds).
    // PLACEHOLDER VALUES ONLY. These need to be bench/field measured, e.g. with
    // a stopwatch or high-speed camera timing release-to-impact at each distance
    // bucket, then replaced here. Roughly interpolated from the existing
    // velocity LUT for now (higher exit velocity + flatter hood angle at range
    // -> shorter flight time per inch, so the curve isn't perfectly linear).
    InterpLUT lutTimeOfFlight = new InterpLUT();
    public double timeOfFlight;

    public double distance;
    public double power;
    public double targetVelocity;
    public Pose pos;
    //double currentVelocity = 0;

    // =========================
    // Shoot-on-the-move: radial velocity compensation
    // =========================
    // Turret's lead compensation only corrects the TANGENTIAL component of
    // robot velocity (perpendicular to the line to the goal) — it shifts aim
    // angle. The RADIAL component (straight toward/away from the goal)
    // doesn't need a new aim angle, but it does change how far the shot
    // effectively has to travel by the time it arrives, so it needs to
    // change shot power/hood instead. effectiveDistance is `distance`
    // corrected for that, and it's what actually gets fed into the
    // velocity/hood LUTs below (raw `distance` is left alone since Turret
    // still uses it for its own far/close target selection).
    public static boolean enableRadialCompensation = true;
    public static double radialMultiplier = 1.0;

    // TODO(bench-tune): alpha for the radial-velocity low-pass filter below.
    public static double radialVelocityFilterAlpha = 0.15;
    private double filteredRadialVelocity = 0.0;

    // Positive = closing on the goal, negative = moving away. Telemetry only.
    public double radialVelocity = 0.0;
    public double effectiveDistance = 0.0;

    // =========================
    // Flywheel acceleration feedforward
    // =========================
    // The P+F terms on `controller` only react to velocity ERROR (or hold a
    // constant speed via F) — while translating, effectiveDistance keeps
    // moving, so the velocity setpoint itself keeps moving, and a pure
    // feedback loop structurally lags a moving setpoint (same reason Turret
    // has kV: reacting after error is always one step behind). This estimates
    // how fast the setpoint itself is currently changing (by sampling the
    // slope of lutVelocity at the current effectiveDistance, scaled by how
    // fast effectiveDistance is changing) and feeds that forward directly as
    // extra power, so the flywheel is already trying to accelerate/decelerate
    // in step with the target instead of only chasing it after the fact.
    //
    // TODO(bench-tune): wheelAccelKA is 0 (off) until tuned. Units are
    // power-per-(ticks/sec per sec) — highly dependent on flywheel inertia and
    // motor characteristics, so there's no sane default. Bring enableRadialCompensation
    // + the filter above up first, confirm atSetPoint() is behaving, THEN raise
    // this from 0 in small steps while translating toward/away from the goal
    // and watching how much sooner atSetPoint() fires without power overshoot.
    public static boolean enableWheelAccelFeedforward = true;
    public static double wheelAccelKA = 0.0001;
    public static double accelSamplingDt = 0.05; // seconds, for LUT slope sampling

    public Shooter(HardwareMap hMap) {
        shooter1 = new Motor(hMap, "shooterMotor", Motor.GoBILDA.BARE);
        shooter2 = new Motor(hMap, "shooterMotor2", Motor.GoBILDA.BARE);
        shooter1.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);

        hood = hMap.get(Servo.class, "HoodServo");
        stopper = new ServoEx(hMap, "StopperServo");

        shooter1.setInverted(false);
        shooter2.setInverted(false);
        controller.setTolerance(TOLERANCE);
        controller.setSetPoint(0);
        //TODO: Tune all LUT tables
        lutVelocity.add(-30, 42.5);
        lutVelocity.add(0, 552.5);
        lutVelocity.add(27.5, 637.5);
        lutVelocity.add(32, 680);
        lutVelocity.add(49, 773.5);
        lutVelocity.add(61, 850);
        lutVelocity.add(78, 935);
        lutVelocity.add(105.2, 977.5);
        lutVelocity.add(109.25, 1020);
        lutVelocity.add(118, 1105);
        lutVelocity.add(122.5, 1190);
        lutVelocity.add(200, 1232.5);
        lutVelocity.add(300, 1275);

        lutHood.add(-30, 1);
        lutHood.add(0, 1);
        lutHood.add(27.5, 1);
        lutHood.add(32, 0.9);
        lutHood.add(49, 0.8);
        lutHood.add(61, 0.72);
        lutHood.add(78, 0.66);
        lutHood.add(105.2, 0.6);
        lutHood.add(109.25, 0.55);
        lutHood.add(118, 0.5);
        lutHood.add(122.5, 0.47);
        lutHood.add(200, 0.47);
        lutHood.add(300, 0.45);

        lutTimeOfFlight.add(-30, 0.7);
        lutTimeOfFlight.add(0, 0.7);
        lutTimeOfFlight.add(30, 0.8);
        lutTimeOfFlight.add(61, 1);
        lutTimeOfFlight.add(105.2, 1.5);
        lutTimeOfFlight.add(122.5, 1.7);
        lutTimeOfFlight.add(200, 2);
        lutTimeOfFlight.add(300, 3);

        lutVelocity.createLUT();
        lutHood.createLUT();
        lutTimeOfFlight.createLUT();
        controller.setP(P);
        controller.setF(F);

        refreshDistance();
    }

    public void update() {
        refreshDistance();

        // Hood follows distance every loop, independent of the flywheel/idle state.
        hood.setPosition(lutHood.get(effectiveDistance));

        if (!idle) {
            targetVelocity = 0;
        }
        else {
            targetVelocity = limitTargetVelocity(lutVelocity.get(effectiveDistance) + add);
        }
        if (targetVelocity > 0) {
            driveToVelocity(targetVelocity);
        }
        else {
            setPower(0);
        }
    }

    // =========================
    // Distance / radial-velocity refresh
    // =========================

    /**
     * Refreshes pos, distance, timeOfFlight, and the radial-velocity-corrected
     * effectiveDistance. Called once per update() so every branch below works
     * off the same snapshot instead of re-deriving it four separate times.
     */
    private void refreshDistance() {
        pos = Christopher.drivetrain.follower.pose();
        distance = Math.hypot(
                Christopher.goalShooter.getX() - pos.x(),
                Christopher.goalShooter.getY() - pos.y()
        );
        timeOfFlight = lutTimeOfFlight.get(distance);
        updateRadialCompensation();
    }

    /**
     * Projects robot velocity onto the robot->goal unit vector to get the
     * radial (closing/opening) speed, low-pass filters it (raw follower
     * velocity is noisy frame-to-frame, which was making the downstream
     * shooter target velocity chatter every loop and never settle inside
     * atSetPoint() while translating), then shifts distance by how much
     * ground that filtered speed covers over the ball's flight time. A
     * single pass using the raw-distance timeOfFlight is accurate enough
     * given how coarse lutTimeOfFlight already is — no need to iterate to
     * convergence.
     */
    private void updateRadialCompensation() {
        double rawRadialVelocity;
        if (distance > 1e-6) {
            double ux = (Christopher.goalShooter.getX() - pos.x()) / distance;
            double uy = (Christopher.goalShooter.getY() - pos.y()) / distance;
            rawRadialVelocity = Christopher.drivetrain.follower.velocity().vx * ux + Christopher.drivetrain.follower.velocity().vy * uy;
        } else {
            rawRadialVelocity = 0.0;
        }

        filteredRadialVelocity += radialVelocityFilterAlpha * (rawRadialVelocity - filteredRadialVelocity);
        radialVelocity = filteredRadialVelocity;

        if (enableRadialCompensation) {
            effectiveDistance = Math.max(0.0, distance - radialVelocity * timeOfFlight * radialMultiplier);
        } else {
            effectiveDistance = distance;
        }
    }

    /**
     * Samples the slope of lutVelocity at the current effectiveDistance, in the
     * direction effectiveDistance is currently moving, to estimate d(targetVelocity)/dt.
     * effectiveDistance's own rate of change is approximated as -radialVelocity
     * (distance shrinks as radialVelocity/closing-speed increases) — this ignores
     * the smaller effect of timeOfFlight itself changing with distance, consistent
     * with the "single pass, no need to iterate to convergence" approximation
     * already used in updateRadialCompensation().
     */
    private double sampleWheelAccelFeedforward() {
        double effectiveDistanceRate = -radialVelocity;
        double shifted = Math.max(0.0, effectiveDistance + effectiveDistanceRate * accelSamplingDt);
        double targetVelocityRate = (lutVelocity.get(shifted) - lutVelocity.get(effectiveDistance)) / accelSamplingDt;
        return wheelAccelKA * targetVelocityRate;
    }

    private void driveToVelocity(double targetVelocity) {
        controller.setSetPoint(targetVelocity);
        double currentVelocity = getVelocity();
        if (!Double.isFinite(currentVelocity)) {
            controller.reset();
            setPower(0, currentVelocity);
            return;
        }

        double requestedPower = controller.calculate(Math.abs(currentVelocity));
        if (enableWheelAccelFeedforward && !idle) {
            requestedPower += sampleWheelAccelFeedforward();
        }
        setPower(requestedPower, currentVelocity);
    }

    public void setVelocity(double velocity) {
        controller.setSetPoint(limitTargetVelocity(velocity));
    }

    public static double limitTargetVelocity(double velocity) {
        return Double.isFinite(velocity) ? clamp(velocity, 0, MAX_TARGET_VELOCITY) : 0;
    }

    public double getVelocity() {
        return shooter1.getCorrectedVelocity();
    }

    /**
     * Returns the current placeholder time-of-flight estimate (seconds) for the
     * shooter's last-computed distance. Turret.update() reads this to compute
     * the shoot-on-the-move lead offset.
     */
    public double getTimeOfFlight() {
        return timeOfFlight;
    }

    /**
     * Looks up time-of-flight (seconds) for an arbitrary distance (inches).
     */
    public double getTimeOfFlight(double dist) {
        return lutTimeOfFlight.get(dist);
    }

    public void setPower(double requestedPower) {
        setPower(requestedPower, requestedPower > 0 ? getVelocity() : 0);
    }

    private void setPower(double requestedPower, double currentVelocity) {
        power = powerLimiter.apply(requestedPower, currentVelocity);
        shooter1.set(power);
        shooter2.set(-power);
    }

    /** Limits forward flywheel power using the measured encoder speed. */
    public static final class FlywheelPowerLimiter {
        private static final double SPEED_MARGIN_FRACTION = 0.06;
        private static final double POWER_ADJUSTMENT_PER_SEC = 0.45;
        private static final double MAX_RAMP_STEP_SECONDS = 0.05;

        private final ElapsedTime timer = new ElapsedTime();
        private double appliedPower;

        public double apply(double requestedPower, double encoderVelocity) {
            double dt = Math.min(timer.seconds(), MAX_RAMP_STEP_SECONDS);
            timer.reset();

            double speed = Math.abs(encoderVelocity);
            if (!Double.isFinite(requestedPower) || !Double.isFinite(speed) || speed >= MAX_TARGET_VELOCITY) {
                appliedPower = 0;
                return appliedPower;
            }

            // Leave room for the wheel to coast upward between encoder samples.
            double speedErrorFraction = 1 - SPEED_MARGIN_FRACTION - speed / MAX_TARGET_VELOCITY;
            double powerLimit = clamp(appliedPower + POWER_ADJUSTMENT_PER_SEC * speedErrorFraction * dt,
                    0, MAX_MOTOR_POWER);
            appliedPower = clamp(requestedPower, 0, powerLimit);
            return appliedPower;
        }
    }


    public void closeStopper() {
        stopper.set(STOPPER_CLOSED);
    }

    public void openStopper() {
        stopper.set(STOPPER_OPEN);
    }

    public void resetHood() {
        setHoodPercent(100);
    }

    public void raiseHood() {
        setHoodPercent(HOOD_NEAR);
    }

    public void setHoodPercent(double percent) {
        hood.setPosition( HOOD_MAX * percent);
    }
    public void setCurrentHoodPercent(double percent) {hood.setPosition(hood.getPosition()*percent);}
}
