package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.teamcode.utils.subsystems.Shooter;

@TeleOp(name = "Shooter PIDF Tuning", group = "Test")
@Configurable
public class ShooterPIDFTuning extends OpMode {

    // ======= TUNABLES (LIVE VIA DASHBOARD / PANELS) =======
    public static double P = 0.001;
    public static double F = 0.000385;

    public static double TARGET_VELOCITY = Shooter.MAX_TARGET_VELOCITY; // ticks/sec
    public static boolean SHOOTER_ON = false;
    public static double INTAKE_POWER = 0;

    // =====================================================

    private Motor shooter1;
    private Motor shooter2;

    private Motor intake;

    private PIDFController controller;
    private final Shooter.FlywheelPowerLimiter powerLimiter = new Shooter.FlywheelPowerLimiter();

    @Override
    public void init() {
        shooter1 = new Motor(hardwareMap, "shooterMotor", Motor.GoBILDA.BARE);
        shooter2 = new Motor(hardwareMap, "shooterMotor2", Motor.GoBILDA.BARE);
        intake = new Motor(hardwareMap, "Intake", Motor.GoBILDA.RPM_1150);

       shooter1.setInverted(true);

        shooter1.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);

        //shooter1.setInverted(true);
        //shooter2.setInverted(true);

        controller = new PIDFController(P, 0, 0, F);
        controller.setTolerance(50);
        controller.setSetPoint(0);
    }

    @Override
    public void loop() {

        // Update gains live
        controller.setP(P);
        controller.setF(F);

        double currentVelocity = Math.abs(shooter1.getCorrectedVelocity());
        double targetVelocity = Shooter.limitTargetVelocity(TARGET_VELOCITY);
        double requestedPower = 0;

        if (SHOOTER_ON && targetVelocity > 0 && Double.isFinite(currentVelocity)) {
            controller.setSetPoint(targetVelocity);
            requestedPower = controller.calculate(currentVelocity);
        } else {
            controller.reset();
        }
        intake.set(INTAKE_POWER);

        double power = powerLimiter.apply(requestedPower, currentVelocity);
        setPower(power);

        // ===== TELEMETRY =====
        telemetry.addData("Shooter On", SHOOTER_ON);
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addData("Current Velocity", currentVelocity);
        telemetry.addData("Error", targetVelocity - currentVelocity);
        telemetry.addData("P", P);
        telemetry.addData("F", F);
        telemetry.addData("Power Output", power);
        telemetry.update();
    }

    private void setPower(double power) {
        shooter1.set(-power);
        shooter2.set(power);
    }
}
