package org.firstinspires.ftc.teamcode.Config.Subsystems;

import android.util.Pair;

import com.acmerobotics.dashboard.config.Config;
//import com.pedropathing.math.;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.Util.PIDfController;

@Config
public class shootersauce extends SubsystemBase {
    private DcMotorEx botshooter, frontshooter;
    private Servo hood;
    private VoltageSensor voltageSensor;
    private PIDFController controller; //0.001, 0.0, 0.0003655, 0.085, 0.004
    public static double P = 0.00083, I = 0.000, kV = 0.000354, kS = 0.05, D = 0.000004;

    public static double runVoltage = 12.7;
    private double comp = 1;
    private double cachedMotorPower = Double.NaN;
    public double off = Double.NaN;
    public static double targetvelo, velocity;


    public shootersauce(HardwareMap hardwareMap) {

        this.botshooter = hardwareMap.get(DcMotorEx.class, "shooter");
        this.frontshooter = hardwareMap.get(DcMotorEx.class, "frontshooter");
        this.hood = hardwareMap.get(ServoImplEx.class, "hood1");

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        // this.kicker = hardwareMap.get(ServoImplEx.class, "kicker");

        this.frontshooter.setDirection(DcMotorEx.Direction.REVERSE); //forwardover
        this.botshooter.setDirection(DcMotorEx.Direction.FORWARD); //forwardover


        botshooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        frontshooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        controller = new PIDFController(P, I, D, 0.0);



    }

    public void getTargetRPM(double rpm) {
        targetvelo = rpm;
    }

    public double getTargetVelocity() {
        return targetvelo;
    }

    public void shooterspeed() {
//        lrhino.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        rrhino.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        velocity = botshooter.getVelocity();
        controller.setPIDF(P, I, D, 0);

        comp = runVoltage/voltageSensor.getVoltage();

        botshooter.setPower((controller.calculate(velocity, targetvelo) + (kV * targetvelo + kS) )* comp);
       frontshooter.setPower((controller.calculate(velocity, targetvelo) + (kV * targetvelo + kS) )* comp);

    }

    /** Updates shooter motor power during the robot's regular subsystem loop. */
    @Override
    public void periodic() {
        shooterspeed();
    }

    /** Command for continuously updating shooter motor power while scheduled. */
    public Command runShooterSpeed() {
        return new RunCommand(this::shooterspeed, this);
    }



//    public void shooterspeedFAR() {
//
//        velocity = botshooter.getVelocity();
//        controller.setPIDF(P2, I, 0.0, 0);
//
//        comp = runVoltage/voltageSensor.getVoltage();
//
//        botshooter.setPower((controller.calculate(velocity, targetvelo) + (kV * targetvelo + kS) )* comp);
//
//
//    }

//    public void shooterspeedFARbang() {
////        lrhino.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
////        rrhino.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//
//        velocity = botshooter.getVelocity();
//        controller.setPIDF(P2, I, 0.0, 0);
//
//        comp = runVoltage/voltageSensor.getVoltage();
//
//        //botshooter.setPower((controller.calculate(velocity, targetvelo) + (kV * targetvelo + kS) )* comp);
//        //topshooter.setPower((controller.calculate(targetvelo- velocity ) + (kV * targetvelo + kS) )* comp);
//        if (velocity < targetvelo) {
//            botshooter.setPower(1);
//
//        } else {
//            botshooter.setPower(0);
//
//        }
//    }
//    public void runShooterAuto(){
//        velocity = botshooter.getVelocity();
//        controller.setPIDF(P, I, D, 0);
//
//        double power = controller.calculate(velocity, targetvelo);
//        botshooter.setPower(power);
//
//    }

    public void stopShooter() {
        botshooter.setPower(0);
        frontshooter.setPower(0);


    }

    public double offset = 0;

    public void setOffset(double offset) {
        this.offset = offset;
    }

    public void incrementOffset(boolean up) {
        offset = up ? offset + 30 : offset - 30;
    }



    public void sethoodPosition(double pos) {
        hood.setPosition(pos);
    }



    public Servo gethood() {
        return hood;
    }
    public DcMotorEx getbottomshooter() {
        return botshooter;
    }
    public DcMotorEx getfrontshooter() {
        return frontshooter;
    }



    public Command shootclose() {return new InstantCommand (() -> getTargetRPM(1250));}
    public Command sethood(double pos) {
        return new InstantCommand(() -> { sethoodPosition(pos); }, this);
    }
    public Command setvelo(double ticks) {
        return new InstantCommand(() -> getTargetRPM(ticks), this);
    }



}
