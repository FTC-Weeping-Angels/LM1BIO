package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;




@Config
public class Intake extends SubsystemBase {
    public static double TOP_BALL_TRANSFER_DELAY_MS = 825;
    public static double TOP_BALL_INTAKE_TIMEOUT_MS = 2500;

    private DcMotor intake1, intake2;
    private Servo blocker;
    private Servo dropdown, nectar;
    private DigitalChannel topball, bottomball;
    private Servo transferled;

    AnalogInput rball;
    AnalogInput lball;

    private static final double MAX_VOLTS = 3.3;
    private static final double MAX_DISTANCE_MM = 1000.0;

    public double DOWN = 0.64; //STOP
    public double UP = 0.76; //shoot!!!

    public Intake(HardwareMap hardwareMap){
        intake1 = hardwareMap.dcMotor.get("transfer");
        intake2 = hardwareMap.dcMotor.get("intake");
        intake1.setDirection(DcMotor.Direction.REVERSE);
        intake2.setDirection(DcMotor.Direction.FORWARD);
        blocker = hardwareMap.servo.get("stopper");
        dropdown = hardwareMap.servo.get("flower");
        nectar = hardwareMap.servo.get("nectar");////
        this.transferled = hardwareMap.get(ServoImplEx.class, "ledtransfer");

        this.topball = hardwareMap.get(DigitalChannel.class, "topball");
        this.topball.setMode(DigitalChannel.Mode.INPUT);

        this.bottomball = hardwareMap.get(DigitalChannel.class, "botball");///
        this.bottomball.setMode(DigitalChannel.Mode.INPUT);
//        this.rball = hardwareMap.get(AnalogInput.class, "rball");
//        this.lball = hardwareMap.get(AnalogInput.class, "lball");

    }

    public double analogvoltage(double voltinput){
        // Convert voltage to distance in millimeters (linear mapping)
        double distanceMM = (voltinput / MAX_VOLTS) * MAX_DISTANCE_MM;
        return distanceMM;
    }

//    public boolean lballdetected(){
//        if (analogvoltage(lball.getVoltage())<=80){
//            return true;
//        }
//        return false;
//    }
//    public boolean rballdetected(){
//        if (analogvoltage(rball.getVoltage())<=60){
//            return true;
//        }
//        return false;
//    }

    public boolean topballnotdetected(){
        return topball.getState();
    }



    public void settransferledposition(double position) {
        transferled.setPosition(position);
    }
    public void led2ballsdetected() {
        transferled.setPosition(0.338);
    }

    public void led4ballsdetected() {
        transferled.setPosition(0.5);
    }
    public void noballsdetected() {
        transferled.setPosition(0.285);
    }

    /** Updates the transfer LED from the top-ball sensor state. */
    public void updateBallDetectionLed() {
        if(topball.getState() && bottomball.getState()) {
            led4ballsdetected();
        }   else if (topball.getState()){
            led2ballsdetected();

        } else {
            noballsdetected();
        }
    }

    public void set(double powerintake, double powertransfer) {
        intake1.setPower(powertransfer);
        intake2.setPower(powerintake);
        //whatever blocker position is to stop balls
        blocker.setPosition(DOWN); //stopped
    }

    /** Sets both the intake and transfer motors to the same power. */


    public void set(double powerintake, double powertransfer, double pos) {
        intake1.setPower(powertransfer);
        intake2.setPower(powerintake);
        //whatever blocker position is to Allow balls
        blocker.setPosition(pos);
    }

    public void setdroppos(double pos) {
        dropdown.setPosition(pos);


    }

    public void setNectarPosition(double position) {
        nectar.setPosition(Range.clip(position, 0.0, 1.0));
    }

    public double getNectarPosition() {
        return nectar.getPosition();
    }

    public void setblockpos(double pos) {
        blocker.setPosition(pos);


    }

    public void setnectarup() {
        nectar.setPosition(0.750);
    }
    public void setnectardown() {
        nectar.setPosition(0.33);
    }



    public DigitalChannel topball() {
        return topball;
    }

    public Servo getstopper() {
        return blocker;
    }

    public Servo getDropdown() {
        return dropdown;
    }

    public Servo getnectar() {
        return nectar;
    }
    public Command transfer(){ return new InstantCommand(() -> set(1,.9,UP), this);
    }

    /**
     * Runs intake and transfer until the top-ball sensor reads true,
     * then keeps transfer running for TOP_BALL_TRANSFER_DELAY_MS before stopping it. Intake keeps
     * running after normal completion. If the sensor never reads true, the command ends after
     * TOP_BALL_INTAKE_TIMEOUT_MS so an autonomous sequence can continue.
     */
    public Command intakeUntilTopBall() {
        return new CommandBase() {
            private final ElapsedTime triggeredTimer = new ElapsedTime();
            private final ElapsedTime intakeTimer = new ElapsedTime();
            private boolean topBallTriggered;
            {
                addRequirements(Intake.this);
            }
            @Override
            public void initialize() {
                intakeTimer.reset();
                topBallTriggered = topball.getState();
                if (topBallTriggered) {
                    triggeredTimer.reset();
                }
                set(1,1, DOWN);
            }
            @Override
            public void execute() {
                set(1, 1, DOWN);
                if (!topBallTriggered && topball.getState()) {
                    topBallTriggered = true;
                    triggeredTimer.reset();
                }
            }
            @Override
            public boolean isFinished() {
                boolean postTriggerDelayElapsed = topBallTriggered
                        && triggeredTimer.milliseconds() >= TOP_BALL_TRANSFER_DELAY_MS;
                boolean intakeTimedOut = !topBallTriggered
                        && intakeTimer.milliseconds() >= TOP_BALL_INTAKE_TIMEOUT_MS;
                return postTriggerDelayElapsed || intakeTimedOut;
            }
            @Override
            public void end(boolean interrupted) {
                if (interrupted) {
                    set(0, 0);
                } else {
                    set(1, 0);
                }
            }

        };
    }

    public Command intake(){ return new InstantCommand(() -> set(1, 0.5, DOWN), this);
    }

    public Command idle() { return new InstantCommand(() -> set(0,0,UP), this);
    }

    public Command flowerdown() { return new InstantCommand(() -> setdroppos(0.99), this);}

    public Command flowerup() { return new InstantCommand(() -> setdroppos(0.7), this);}

    public Command blockerOn() { return new InstantCommand(() -> setblockpos(DOWN), this);} // dont allow pass

    public Command blockerOff() { return new InstantCommand(() -> setblockpos(UP), this);} // allow pass

    public Command nectardown() { return new InstantCommand(() -> getnectar().setPosition(0.33), this);
    }
    public Command nectarup() { return new InstantCommand(() -> getnectar().setPosition(0.750), this);
    }


}

