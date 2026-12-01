package org.firstinspires.ftc.teamcode.opmodes.testing;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

import org.firstinspires.ftc.teamcode.utils.subsystems.Intake;

@TeleOp
public class IntakeTest extends OpMode {

    public DcMotor intake, transfer;
    public DigitalChannel transferBeam, intakeBeam;

    // Beam-break debounce (milliseconds). A beam must stay broken for
    // PRESENT_MS before it counts as "present", and stay clear for CLEAR_MS
    // before it counts as "gone". Raise PRESENT_MS if balls passing by still
    // trigger it; lower it if balls overshoot before the motors stop.
    public static double PRESENT_MS = 60;
    public static double CLEAR_MS   = 30;

    private double minPower = 0.0;
    private double intakePower = 0.0;
    private double transferPower = 0.0;
    public boolean isShooting = false;
    public boolean transferPresent = false;
    public boolean intakePresent = false;
    public boolean rampDown = false;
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

    public void setPower(double intake, double transfer) {
        if (isShooting) {
            this.intakePower = intake;
            this.transferPower = transfer;
        }
        else if (intakePresent && intake > 0) {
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

    public void init() {
        // Beam state is active-low: getState() == false means the beam is broken.
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transferBeam = hardwareMap.get(DigitalChannel.class, "tBeam");
        intakeBeam = hardwareMap.get(DigitalChannel.class, "iBeam");

        transferBeam.setMode(DigitalChannel.Mode.INPUT);
        intakeBeam.setMode(DigitalChannel.Mode.INPUT);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setPower(minPower);
        transfer.setPower(minPower);
    }

    @Override
    public void loop() {
        transferPresent = transferFilter.update(!transferBeam.getState(), PRESENT_MS, CLEAR_MS);
        intakePresent   = intakeFilter.update(!intakeBeam.getState(), PRESENT_MS, CLEAR_MS);
        setPower(gamepad1.left_trigger, gamepad1.left_trigger*0.75);
        intake.setPower(intakePower);
        transfer.setPower(transferPower);

        telemetry.addData("Ibeam: ", intakePresent);
        telemetry.addData("tBeam", transferPresent);
    }
}
