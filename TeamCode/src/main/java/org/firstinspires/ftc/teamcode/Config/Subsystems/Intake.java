package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;




@Config
public class Intake extends SubsystemBase {
    private DcMotor intake1, intake2;
    private Servo blocker;
    private Servo dropdown;
    private DigitalChannel topball;

    AnalogInput rball;
    AnalogInput lball;

    private static final double MAX_VOLTS = 3.3;
    private static final double MAX_DISTANCE_MM = 1000.0;

    private double DOWN = 0.48; //.51
    public double UP = 0.33; //shoot

    public Intake(HardwareMap hardwareMap){
        intake1 = hardwareMap.dcMotor.get("transfer");
        intake2 = hardwareMap.dcMotor.get("intake");
        intake1.setDirection(DcMotor.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.FORWARD);
        blocker = hardwareMap.servo.get("stopper");
        dropdown = hardwareMap.servo.get("flower");



//        this.topball = hardwareMap.get(DigitalChannel.class, "topball");
//        this.rball = hardwareMap.get(AnalogInput.class, "rball");
//        this.lball = hardwareMap.get(AnalogInput.class, "lball");

    }

    public double analogvoltage(double voltinput){
        // Convert voltage to distance in millimeters (linear mapping)
        double distanceMM = (voltinput / MAX_VOLTS) * MAX_DISTANCE_MM;
        return distanceMM;
    }

    public boolean lballdetected(){
        if (analogvoltage(lball.getVoltage())<=80){
            return true;
        }
        return false;
    }
    public boolean rballdetected(){
        if (analogvoltage(rball.getVoltage())<=60){
            return true;
        }
        return false;
    }

    public boolean topballnotdetected(){
        return topball.getState();
    }


    public int getBallCount() {
        int count = 0;
        if (rballdetected()) count++;
        if (lballdetected()) count++;
        if (!topballnotdetected()) count++;
        return count;
    }

    public boolean intakeFull(){
        if (getBallCount() == 3){
            return true;
        }else
            return false;

    }


    public void set(double power) {
        intake1.setPower(power);
        intake2.setPower(power);
        //whatever blocker position is to stop balls
        blocker.setPosition(DOWN);
    }


    public void set(double power, double pos) {
        intake1.setPower(power);
        intake2.setPower(power);
        //whatever blocker position is to Allow balls
        blocker.setPosition(pos);
    }

    public void setdroppos(double pos) {
        dropdown.setPosition(pos);


    }

    public void setblockpos(double pos) {
        blocker.setPosition(pos);


    }

    public AnalogInput rball() {
        return rball;
    }

    public Servo getstopper() {
        return blocker;
    }

    public Servo getDropdown() {
        return dropdown;
    }

    public Command intake(){ return new InstantCommand(() -> set(1));
    }
    public Command transfer(){ return new InstantCommand(() -> set(1,UP));
    }
    public Command outtake() { return new InstantCommand(() -> set(-1));
    }
    public Command idle() { return new InstantCommand(() -> set(0,UP));
    }

}

