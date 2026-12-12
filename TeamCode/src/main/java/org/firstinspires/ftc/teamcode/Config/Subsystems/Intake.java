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
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;




@Config
public class Intake extends SubsystemBase {
    public static double TOP_BALL_TRANSFER_DELAY_MS = 670;
    public static double TOP_BALL_INTAKE_TIMEOUT_MS = 2500;

    // ---- jam detection (tune on FTC Dashboard) ----
    /** Roller current that counts as a jam on a partially drained battery. */
    public static double JAM_CURRENT_AMPS = 8.75;
    /**
     * Roller current that counts as a jam on a fresh battery. Higher pack voltage pushes more
     * current through the same stalled motor, so the threshold has to rise with the battery.
     */
    public static double JAM_CURRENT_AMPS_HIGH_VOLTS = 8.99;
    /**
     * Battery voltage at which the higher threshold is used. The voltage is latched when a fresh
     * intake starts, so load sag mid-intake cannot flip the threshold back and forth.
     */
    public static double JAM_VOLTS_THRESHOLD = 12.9;
    /** Ignore current for this long after intake starts, so inrush is not a jam. */
    public static double JAM_ARM_DELAY_MS = 250;
    /** Length of the reverse pulse used to unseat a jammed ball. */
    public static double JAM_OUTAKE_MS = 50;
    /** Ignore current for this long after a recovery pulse, so one jam is not retriggered. */
    public static double JAM_COOLDOWN_MS = 400;
    /** How often the roller current is sampled. Keeps getCurrent() off the hot path. */
    public static double JAM_POLL_MS = 20;
    /** Consecutive over-threshold samples required before recovering. */
    public static int JAM_CONFIRM_POLLS = 2;
    /** Power applied to the intake roller during the recovery pulse (reverse = outtake). */
    public static double JAM_OUTAKE_POWER = -0.50;
    /**
     * Transfer power during the recovery pulse. 0 leaves the transfer unpowered; positive values
     * (try 0.6) keep feeding balls away from the roller while it unseats the jam.
     */
    public static double JAM_TRANSFER_POWER = 0.0;
    /** `ledtransfer` servo position for purple (REV Blinkin VIOLET pattern). */
    public static double JAM_LED_PURPLE_POS = 0.7275;
    /** How long the LEDs stay purple each time a jam is detected. */
    public static double JAM_LED_FLASH_MS = 150;

    // ---- transfer() power (tune on FTC Dashboard) ----
    /**
     * Pack voltage above which {@link #transfer()} backs the transfer motor power off. A fresh pack
     * spins the roller harder at the same power, so it gets slightly less than a drained one.
     */
    public static double TRANSFER_VOLTS_THRESHOLD = 12.9;
    /** Transfer motor power used by {@link #transfer()} at or above {@link #TRANSFER_VOLTS_THRESHOLD}. */
    public static double TRANSFER_POWER_HIGH_VOLTS = 0.95;
    /** Transfer motor power used by {@link #transfer()} below {@link #TRANSFER_VOLTS_THRESHOLD}. */
    public static double TRANSFER_POWER_LOW_VOLTS = 1.0;

    private DcMotorEx intake1;
    private DcMotorEx intake2;
    private Servo blocker;
    private Servo dropdown, nectar;
    private DigitalChannel topball, bottomball;
    private Servo transferled;
    private VoltageSensor voltageSensor;

    AnalogInput rball;
    AnalogInput lball;

    private static final double MAX_VOLTS = 3.3;
    private static final double MAX_DISTANCE_MM = 1000.0;

    public double DOWN = 0.64; //STOP
    public double UP = 0.76; //shoot!!!

    // Jam detection state. reqBlockPos follows DOWN/UP, so it comes after them.
    private double reqIntakePower, reqTransferPower, reqBlockPos = DOWN;
    private double intakeAmps, armAfterMs, batteryVoltage, jamCurrentAmps = JAM_CURRENT_AMPS;
    private boolean intaking, unjamming, ledFlashing;
    private int jamHits;
    private final ElapsedTime jamTimer = new ElapsedTime(), ampPollTimer = new ElapsedTime(),
            ledFlashTimer = new ElapsedTime();

    public Intake(HardwareMap hardwareMap){
        intake1 = hardwareMap.get(DcMotorEx.class, "transfer");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake");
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

        // The Control Hub / expansion hub exposes a battery voltage sensor here.
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            this.voltageSensor = sensor;
            break;
        }
    }

    /** Battery pack voltage, or 0 if no voltage sensor is configured. */
    private double readBatteryVoltage() {
        if (voltageSensor == null) {
            return 0;
        }
        double volts = voltageSensor.getVoltage();
        return (Double.isFinite(volts) && volts > 0) ? volts : 0;
    }

    /**
     * Picks the jam-current threshold from the latched battery voltage. Falls back to the low
     * threshold when no voltage sensor is available.
     */
    private double jamThresholdFor(double volts) {
        if (volts <= 0) {
            return JAM_CURRENT_AMPS;
        }
        return volts >= JAM_VOLTS_THRESHOLD ? JAM_CURRENT_AMPS_HIGH_VOLTS : JAM_CURRENT_AMPS;
    }

    /**
     * Transfer motor power for {@link #transfer()}, picked from the battery voltage: slightly backed
     * off on a fresh pack, full power on a drained one. Uses the voltage latched when the current
     * intake session started so load sag cannot flip the power mid-transfer, and reads the pack
     * directly when no session is active. Falls back to full power when no voltage sensor is
     * available.
     */
    private double transferMotorPower() {
        double volts = intaking ? batteryVoltage : readBatteryVoltage();
        if (volts <= 0) {
            return TRANSFER_POWER_LOW_VOLTS;
        }
        return volts >= TRANSFER_VOLTS_THRESHOLD ? TRANSFER_POWER_HIGH_VOLTS : TRANSFER_POWER_LOW_VOLTS;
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
        if (ledFlashing) {
            if (ledFlashTimer.milliseconds() < JAM_LED_FLASH_MS) {
                return; // hold purple until the flash finishes
            }
            ledFlashing = false;
        }
        if(topball.getState() && bottomball.getState()) {
            led4ballsdetected();
        }   else if (topball.getState()){
            led2ballsdetected();

        } else {
            noballsdetected();
        }
    }

    /** Flashes the transfer LED purple once to signal a detected jam. */
    private void flashJamLed() {
        ledFlashing = true;
        ledFlashTimer.reset();
        transferled.setPosition(JAM_LED_PURPLE_POS);
    }

    public void set(double powerintake, double powertransfer) {
        set(powerintake, powertransfer, DOWN);
    }

    /** Sets both the intake and transfer motors to the same power. */


    public void set(double powerintake, double powertransfer, double pos) {
        reqIntakePower = powerintake;
        reqTransferPower = powertransfer;
        reqBlockPos = pos; //whatever blocker position is to Allow balls

        boolean nowIntaking = powerintake > 0;
        if (nowIntaking && !intaking) {
            // Fresh intake: restart the arming delay so inrush is not a jam.
            jamTimer.reset();
            armAfterMs = JAM_ARM_DELAY_MS;
            jamHits = 0;
            // Latch the pack voltage at start so load sag cannot flip the threshold mid-intake.
            batteryVoltage = readBatteryVoltage();
            jamCurrentAmps = jamThresholdFor(batteryVoltage);
        }
        if (!nowIntaking) {
            // Manual outtake/stop always wins over a recovery pulse.
            unjamming = false;
            jamHits = 0;
        }
        intaking = nowIntaking;

        updateJam();
        applyOutputs();
    }

    /** Writes the requested powers, unless a jam recovery pulse is active. */
    private void applyOutputs() {
        if (unjamming) {
            intake2.setVelocity(JAM_OUTAKE_POWER * 5900);
            intake1.setVelocity(JAM_TRANSFER_POWER * 5900);
        } else {
            intake2.setVelocity(reqIntakePower * 5900);
            intake1.setVelocity(reqTransferPower * 5900);
        }
        blocker.setPosition(reqBlockPos);
    }

    /**
     * Jam detection state machine. Called from {@link #periodic()} (auto, via Robot.periodic) and
     * from {@link #set(double, double, double)} (teleop, every loop), so it needs no scheduler.
     */
    private void updateJam() {
        if (!intaking) {
            return;
        }
        if (unjamming) {
            if (jamTimer.milliseconds() >= JAM_OUTAKE_MS) {
                unjamming = false;
                jamHits = 0;
                jamTimer.reset();
                armAfterMs = JAM_COOLDOWN_MS;
                applyOutputs(); // restore the requested powers ("intake again")
            }
            return;
        }
        if (jamTimer.milliseconds() < armAfterMs) {
            return;
        }
        if (ampPollTimer.milliseconds() < JAM_POLL_MS) {
            return;
        }
        ampPollTimer.reset();
        intakeAmps = intake2.getCurrent(CurrentUnit.AMPS);
        jamHits = intakeAmps >= jamCurrentAmps ? jamHits + 1 : 0;
        if (jamHits >= JAM_CONFIRM_POLLS) {
            jamHits = 0;
            unjamming = true;
            jamTimer.reset();
            flashJamLed();
            applyOutputs(); // reverse immediately, do not wait for the next loop
        }
    }

    /** Auto path: Robot.periodic() calls this every loop. */
    @Override
    public void periodic() {
        updateJam();
    }

    public double getIntakeAmps() {
        return intakeAmps;
    }

    /** Battery voltage latched when the current intake session started (0 if unavailable). */
    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    /** Jam-current threshold in use for the current intake session. */
    public double getJamCurrentAmps() {
        return jamCurrentAmps;
    }

    public boolean isUnjamming() {
        return unjamming;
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
        reqBlockPos = pos;
        blocker.setPosition(pos);


    }

    public void setnectarup() {
        nectar.setPosition(1.0);
    }
    public void setnectardown() {
        nectar.setPosition(0.3);
    }



    public DigitalChannel topball() {
        return topball;
    }

    /** True when both ball sensors see a ball, i.e. the robot is full (4 balls). */
    public boolean hasFourBalls() {
        return topball.getState() && bottomball.getState();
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
    public Command transfer(){ return new InstantCommand(() -> set(1, transferMotorPower(), UP), this);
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

    public Command nectardown() { return new InstantCommand(() -> getnectar().setPosition(0.3), this);
    }
    public Command nectarup() { return new InstantCommand(() -> getnectar().setPosition(1.0), this);
    }


}

