package org.firstinspires.ftc.teamcode.utils.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

@Configurable
public class Intake extends SubsystemBase {

    public Motor intake, transfer;
    public Servo flower;
    public DigitalChannel transferBeam, intakeBeam;

    // Beam-break debounce (milliseconds). A beam must stay broken for
    // PRESENT_MS before it counts as "present", and stay clear for CLEAR_MS
    // before it counts as "gone". Raise PRESENT_MS if balls passing by still
    // trigger it; lower it if balls overshoot before the motors stop.
    public static double PRESENT_MS = 60;
    public static double CLEAR_MS   = 30;
    private double intakePower = 0.0;
    private double transferPower = 0.0;
    public boolean isShooting = false;
    public boolean transferPresent = false;
    public boolean intakePresent = false;
    public boolean rampDown = false;
    private boolean lastRampDown = false;
    private boolean flowerCommanded = false;
    private final double flower_upPos = 0.5; //TODO: change this to the correct position for the flower servo when it is up
    private final double flower_downPos = 0; //TODO: change this to the correct position for the flower servo when it is down

    public double dist;

    private final Debounce transferFilter = new Debounce();
    private final Debounce intakeFilter   = new Debounce();

    /** Holds an output steady until the raw input has been stable long enough. */
    private static class Debounce {
        private final ElapsedTime timer = new ElapsedTime();
        private boolean lastRaw = false;
        private boolean output  = false;

        boolean update(boolean raw, double presentMs, double clearMs) {
            if (raw != lastRaw) {
                timer.reset();   // raw reading changed, restart the clock
                lastRaw = raw;
            }
            double neededMs = raw ? presentMs : clearMs;
            if (raw != output && timer.milliseconds() >= neededMs) {
                output = raw;    // held long enough, accept it
            }
            return output;
        }
    }

    public Intake(HardwareMap hMap) {
        intake = new Motor(hMap, "intake");
        transfer = new Motor(hMap, "transfer");
        transferBeam = hMap.get(DigitalChannel.class, "tBeam");
        intakeBeam = hMap.get(DigitalChannel.class, "iBeam");
        flower = hMap.get(Servo.class, "flower");

        transferBeam.setMode(DigitalChannel.Mode.INPUT);
        intakeBeam.setMode(DigitalChannel.Mode.INPUT);

        intake.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        transfer.setInverted(false);

        intake.set(0);
        transfer.set(0);
    }

    public void setPower(double intake, double transfer) {
        if (isShooting) {
            this.intakePower = intake;
            this.transferPower = transfer;
        }
        else if (intakePresent && transferPresent && intake > 0) {
            this.intakePower = 0;
            this.transferPower = 0;
        }
        else if (transferPresent && intake > 0) {
            this.intakePower = intake;
            this.transferPower = 0;
        }
        else {
            this.intakePower = intake;
            this.transferPower = transfer;
        }
    }

    @Override
    public void periodic() {
        // Beam state is active-low: getState() == false means the beam is broken.
        transferPresent = transferFilter.update(!transferBeam.getState(), 0, 250);
        intakePresent   = intakeFilter.update(!intakeBeam.getState(), PRESENT_MS, CLEAR_MS);
        intake.set(intakePower*0.9);
        transfer.set(transferPower*0.8);
    }

    public void update() {
        transferPresent = transferFilter.update(!transferBeam.getState(), 0, 250);
        intakePresent   = intakeFilter.update(!intakeBeam.getState(), PRESENT_MS, CLEAR_MS);

        intake.set(intakePower*0.9);
        transfer.set(transferPower*0.8);

        // Command on the first loop and whenever the requested state changes.
        // (Comparing flower.getPosition() to a constant never fires: it is NaN until
        // the servo has been commanded once.)
        if (!flowerCommanded || rampDown != lastRampDown) {
            flower.setPosition(rampDown ? flower_downPos : flower_upPos);
            lastRampDown = rampDown;
            flowerCommanded = true;
        }
    }
}