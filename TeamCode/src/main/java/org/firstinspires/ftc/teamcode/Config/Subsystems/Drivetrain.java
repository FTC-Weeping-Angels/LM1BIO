package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.Config.HardwareConfig;

/**
 * Motor directions follow {@link HardwareConfig} (the Pedro convention). The drive helpers use
 * robot-frame signs: speed > 0 drives forward, strafe > 0 drives right, turn > 0 turns CCW.
 * Outputs are negated internally to preserve the hardware polarity.
 */
public class Drivetrain {
    private DcMotorEx leftFront;
    private DcMotorEx rightFront;
    private DcMotorEx leftRear;
    private DcMotorEx rightRear;

    public Drivetrain(HardwareMap hardwareMap) {
        leftFront = hardwareMap.get(DcMotorEx.class, HardwareConfig.LF_NAME);
        leftRear = hardwareMap.get(DcMotorEx.class, HardwareConfig.LB_NAME);
        rightRear = hardwareMap.get(DcMotorEx.class, HardwareConfig.RB_NAME);
        rightFront = hardwareMap.get(DcMotorEx.class, HardwareConfig.RF_NAME);

        leftFront.setDirection(HardwareConfig.LF_DIRECTION);
        leftRear.setDirection(HardwareConfig.LB_DIRECTION);
        rightFront.setDirection(HardwareConfig.RF_DIRECTION);
        rightRear.setDirection(HardwareConfig.RB_DIRECTION);

        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        stop();
    }

    /** Positive speed drives forward, positive strafe drives right, positive turn turns CCW. */
    public void drive(double speed, double strafe, double turn) {
        setWheelPowers(
                speed - strafe + turn,
                speed + strafe + turn,
                speed + strafe - turn,
                speed - strafe - turn);
    }

    public Command driveCommand(double speed, double strafe, double turn) {
        return new InstantCommand(() -> drive(speed, strafe, turn));
    }

    /** Positive turn turns the robot CCW. */
    public void setTurn(double turn) {
        setWheelPowers(turn, turn, -turn, -turn);
    }

    public Command setTurnCommand(double turn) {
        return new InstantCommand(() -> setTurn(turn));
    }

    /**
     * Sets logical wheel powers: matching left/right pairs drive forward. Values are finite-guarded
     * and clipped to [-1, 1].
     */
    public void setWheelPowers(double leftFrontPower, double leftRearPower,
                               double rightFrontPower, double rightRearPower) {
        leftFront.setPower(physical(leftFrontPower));
        leftRear.setPower(physical(leftRearPower));
        rightFront.setPower(physical(rightFrontPower));
        rightRear.setPower(physical(rightRearPower));
    }

    public Command setWheelPowersCommand(double leftFrontPower, double leftRearPower,
                                         double rightFrontPower, double rightRearPower) {
        return new InstantCommand(() -> setWheelPowers(
                leftFrontPower, leftRearPower, rightFrontPower, rightRearPower));
    }

    public void stop() {
        setWheelPowers(0, 0, 0, 0);
    }

    public Command stopCommand() {
        return new InstantCommand(this::stop);
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        leftFront.setZeroPowerBehavior(behavior);
        leftRear.setZeroPowerBehavior(behavior);
        rightFront.setZeroPowerBehavior(behavior);
        rightRear.setZeroPowerBehavior(behavior);
    }

    public Command setZeroPowerBehaviorCommand(DcMotor.ZeroPowerBehavior behavior) {
        return new InstantCommand(() -> setZeroPowerBehavior(behavior));
    }

    private static double physical(double logicalPower) {
        if (!Double.isFinite(logicalPower)) {
            return 0.0;
        }
        return Range.clip(-logicalPower, -1.0, 1.0);
    }
}
