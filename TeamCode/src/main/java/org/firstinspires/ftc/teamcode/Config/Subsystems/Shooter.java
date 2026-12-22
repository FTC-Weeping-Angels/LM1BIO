package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.Config.HardwareConfig;

/**
 * Two-motor flywheel + hood. Both flywheel motors share one PIDF+FF command based on the
 * bottom motor's measured velocity. Targets and measurements are encoder ticks per second.
 */
@Config
public class Shooter extends SubsystemBase {
    public static double P = 0.00083;
    public static double I = 0.0;
    public static double D = 0.000004;
    public static double kV = 0.000354;
    public static double kS = 0.05;
    public static double runVoltage = 12.7;

    private final DcMotorEx bottomShooter;
    private final DcMotorEx frontShooter;
    private final Servo hood;
    private final VoltageSensor voltageSensor;
    private final PIDFController controller;

    private double targetVelocityTicksPerSec;
    private double measuredVelocityTicksPerSec;
    private double voltageCompensation = 1.0;

    public Shooter(HardwareMap hardwareMap) {
        bottomShooter = hardwareMap.get(DcMotorEx.class, HardwareConfig.SHOOTER_NAME);
        frontShooter = hardwareMap.get(DcMotorEx.class, HardwareConfig.FRONT_SHOOTER_NAME);
        hood = hardwareMap.servo.get(HardwareConfig.HOOD_NAME);

        VoltageSensor sensor = null;
        for (VoltageSensor candidate : hardwareMap.voltageSensor) {
            sensor = candidate;
            break;
        }
        voltageSensor = sensor;

        frontShooter.setDirection(HardwareConfig.FRONT_SHOOTER_DIRECTION);
        bottomShooter.setDirection(HardwareConfig.SHOOTER_DIRECTION);
        bottomShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        frontShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        controller = new PIDFController(P, I, D, 0.0);
    }

    /** Sets the target flywheel speed in encoder ticks per second. Zero disables the loop. */
    public void setTargetVelocity(double ticksPerSec) {
        targetVelocityTicksPerSec = Double.isFinite(ticksPerSec) ? Math.max(0.0, ticksPerSec) : 0.0;
    }

    public double getTargetVelocity() {
        return targetVelocityTicksPerSec;
    }

    /** Runs one shooter control update. Call explicitly (not from a scheduler periodic). */
    public void update() {
        if (targetVelocityTicksPerSec <= 0.0) {
            zeroMotors();
            controller.reset();
            measuredVelocityTicksPerSec = 0.0;
            return;
        }

        measuredVelocityTicksPerSec = bottomShooter.getVelocity();
        controller.setPIDF(P, I, D, 0.0);

        double comp = 1.0;
        if (voltageSensor != null) {
            double batteryVolts = voltageSensor.getVoltage();
            if (Double.isFinite(batteryVolts) && batteryVolts > 0.0) {
                comp = runVoltage / batteryVolts;
            }
        }
        voltageCompensation = comp;

        double command = controller.calculate(measuredVelocityTicksPerSec, targetVelocityTicksPerSec)
                + (kV * targetVelocityTicksPerSec + kS);
        double power = Range.clip(command * comp, -1.0, 1.0);
        bottomShooter.setPower(power);
        frontShooter.setPower(power);
    }

    /** Stops the flywheel and clears the controller and target state. */
    public void stop() {
        targetVelocityTicksPerSec = 0.0;
        measuredVelocityTicksPerSec = 0.0;
        controller.reset();
        zeroMotors();
    }

    private void zeroMotors() {
        bottomShooter.setPower(0.0);
        frontShooter.setPower(0.0);
    }

    /** Sets the hood servo position in [0, 1]; NaN is ignored. */
    public void setHoodPosition(double pos) {
        if (!Double.isFinite(pos)) {
            return;
        }
        hood.setPosition(Range.clip(pos, 0.0, 1.0));
    }

    public double getHoodPosition() {
        return hood.getPosition();
    }

    public double getBottomVelocity() {
        return bottomShooter.getVelocity();
    }

    public double getFrontVelocity() {
        return frontShooter.getVelocity();
    }

    public double getBottomPower() {
        return bottomShooter.getPower();
    }

    public double getFrontPower() {
        return frontShooter.getPower();
    }

    public double getVoltageCompensation() {
        return voltageCompensation;
    }

    public Command setHoodPositionCommand(double pos) {
        return new InstantCommand(() -> setHoodPosition(pos), this);
    }

    public Command setTargetVelocityCommand(double ticksPerSec) {
        return new InstantCommand(() -> setTargetVelocity(ticksPerSec), this);
    }

    public Command updateCommand() {
        return new InstantCommand(this::update, this);
    }

    /** Command-based equivalent of calling {@link #update()} every loop. */
    public Command runUpdateCommand() {
        return new RunCommand(this::update, this);
    }

    public Command stopCommand() {
        return new InstantCommand(this::stop, this);
    }
}
