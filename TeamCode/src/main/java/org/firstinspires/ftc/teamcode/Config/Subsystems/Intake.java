package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Config.HardwareConfig;

/**
 * Intake/transfer rollers, blocker, flower/nectar servos, ball sensors, and jam recovery.
 */
@Config
public class Intake extends SubsystemBase {
    public static double TOP_BALL_TRANSFER_DELAY_MS = 670;
    public static double TOP_BALL_INTAKE_TIMEOUT_MS = 2500;

    public static double BLOCKER_BLOCKED_POS = 0.64;
    public static double BLOCKER_OPEN_POS = 0.76;
    public static double FLOWER_DOWN_POS = 0.99;
    public static double FLOWER_UP_POS = 0.7;
    public static double NECTAR_DOWN_POS = 0.3;
    public static double NECTAR_UP_POS = 1.0;

    /** Calibrated full-scale roller speed in encoder ticks/s; not a universal motor maximum. */
    public static double MAX_ROLLER_TICKS_PER_SEC = 5900;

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
     * Transfer power during the recovery pulse. Zero is an active zero-velocity hold in encoder
     * mode, not coasting; positive values (try 0.6) keep feeding balls away from the jammed roller.
     */
    public static double JAM_TRANSFER_POWER = 0.0;
    /** Servo position for the REV Blinkin VIOLET pattern on ledtransfer. */
    public static double JAM_LED_PURPLE_POS = 0.7275;
    /** How long the LEDs stay purple each time a jam is detected. */
    public static double JAM_LED_FLASH_MS = 150;

    /**
     * Pack voltage above which {@link #transfer()} backs the transfer motor power off. A fresh pack
     * spins the roller harder at the same power, so it gets slightly less than a drained one.
     */
    public static double TRANSFER_VOLTS_THRESHOLD = 12.9;
    /** Transfer motor power used by {@link #transfer()} at or above {@link #TRANSFER_VOLTS_THRESHOLD}. */
    public static double TRANSFER_POWER_HIGH_VOLTS = 0.95;
    /** Transfer motor power used by {@link #transfer()} below {@link #TRANSFER_VOLTS_THRESHOLD}. */
    public static double TRANSFER_POWER_LOW_VOLTS = 1.0;

    private final DcMotorEx intakeMotor;
    private final DcMotorEx transferMotor;
    private final Servo blocker;
    private final Servo dropdown;
    private final Servo nectar;
    private final DigitalChannel topball;
    private final DigitalChannel bottomball;
    private final Servo transferled;
    private final VoltageSensor voltageSensor;

    private double reqIntakePower;
    private double reqTransferPower;
    private double reqBlockPos = BLOCKER_BLOCKED_POS;

    private double intakeAmps;
    private double armAfterMs;
    private double batteryVoltage;
    private double jamCurrentAmps = JAM_CURRENT_AMPS;
    private boolean intaking;
    private boolean unjamming;
    private boolean ledFlashing;
    private int jamHits;
    private final ElapsedTime jamTimer = new ElapsedTime();
    private final ElapsedTime ampPollTimer = new ElapsedTime();
    private final ElapsedTime ledFlashTimer = new ElapsedTime();

    public Intake(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.get(DcMotorEx.class, HardwareConfig.TRANSFER_NAME);
        intakeMotor = hardwareMap.get(DcMotorEx.class, HardwareConfig.INTAKE_NAME);
        transferMotor.setDirection(HardwareConfig.TRANSFER_DIRECTION);
        intakeMotor.setDirection(HardwareConfig.INTAKE_DIRECTION);
        for (DcMotorEx motor : new DcMotorEx[]{intakeMotor, transferMotor}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        blocker = hardwareMap.servo.get(HardwareConfig.STOPPER_NAME);
        dropdown = hardwareMap.servo.get(HardwareConfig.FLOWER_NAME);
        nectar = hardwareMap.servo.get(HardwareConfig.NECTAR_NAME);
        transferled = hardwareMap.servo.get(HardwareConfig.LED_TRANSFER_NAME);

        topball = hardwareMap.get(DigitalChannel.class, HardwareConfig.TOP_BALL_NAME);
        topball.setMode(DigitalChannel.Mode.INPUT);
        bottomball = hardwareMap.get(DigitalChannel.class, HardwareConfig.BOTTOM_BALL_NAME);
        bottomball.setMode(DigitalChannel.Mode.INPUT);

        VoltageSensor sensor = null;
        for (VoltageSensor candidate : hardwareMap.voltageSensor) {
            sensor = candidate;
            break;
        }
        voltageSensor = sensor;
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
     * Uses the latched intake-session voltage, or the live pack voltage when idle, to pick transfer
     * power. Falls back to full power when no voltage sensor is available.
     */
    private double transferMotorPower() {
        double volts = intaking ? batteryVoltage : readBatteryVoltage();
        if (volts <= 0) {
            return TRANSFER_POWER_LOW_VOLTS;
        }
        return volts >= TRANSFER_VOLTS_THRESHOLD ? TRANSFER_POWER_HIGH_VOLTS : TRANSFER_POWER_LOW_VOLTS;
    }

    public boolean isTopBallDetected() {
        return topball.getState();
    }

    public boolean isBottomBallDetected() {
        return bottomball.getState();
    }

    /** True when both ball sensors see a ball, i.e. the robot is full (4 balls). */
    public boolean hasFourBalls() {
        return isTopBallDetected() && isBottomBallDetected();
    }

    public void setTransferLedPosition(double position) {
        if (Double.isFinite(position)) {
            transferled.setPosition(Range.clip(position, 0.0, 1.0));
        }
    }

    public Command setTransferLedPositionCommand(double position) {
        return new InstantCommand(() -> setTransferLedPosition(position), this);
    }

    private void led2ballsdetected() {
        setTransferLedPosition(0.338);
    }

    private void led4ballsdetected() {
        setTransferLedPosition(0.5);
    }

    private void noballsdetected() {
        setTransferLedPosition(0.285);
    }

    public Command updateBallDetectionLedCommand() {
        return new InstantCommand(this::updateBallDetectionLed, this);
    }

    public void updateBallDetectionLed() {
        if (ledFlashing) {
            if (ledFlashTimer.milliseconds() < JAM_LED_FLASH_MS) {
                return; // Hold purple until the flash finishes.
            }
            ledFlashing = false;
        }
        if (hasFourBalls()) {
            led4ballsdetected();
        } else if (isTopBallDetected()) {
            led2ballsdetected();
        } else {
            noballsdetected();
        }
    }

    private void flashJamLed() {
        ledFlashing = true;
        ledFlashTimer.reset();
        setTransferLedPosition(JAM_LED_PURPLE_POS);
    }

    public void set(double intakePower, double transferPower) {
        set(intakePower, transferPower, BLOCKER_BLOCKED_POS);
    }

    public Command setCommand(double intakePower, double transferPower) {
        return new InstantCommand(() -> set(intakePower, transferPower), this);
    }

    public Command setCommand(double intakePower, double transferPower, double blockerPosition) {
        return new InstantCommand(() -> set(intakePower, transferPower, blockerPosition), this);
    }

    public void set(double intakePower, double transferPower, double blockerPosition) {
        reqIntakePower = intakePower;
        reqTransferPower = transferPower;
        reqBlockPos = clampServo(blockerPosition, BLOCKER_BLOCKED_POS);

        boolean nowIntaking = intakePower > 0;
        if (nowIntaking && !intaking) {
            // Fresh intake: restart the arming delay so inrush is not a jam.
            jamTimer.reset();
            ampPollTimer.reset();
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
            writeRoller(intakeMotor, JAM_OUTAKE_POWER);
            writeRoller(transferMotor, JAM_TRANSFER_POWER);
        } else {
            writeRoller(intakeMotor, reqIntakePower);
            writeRoller(transferMotor, reqTransferPower);
        }
        blocker.setPosition(reqBlockPos);
    }

    private void writeRoller(DcMotorEx motor, double powerFraction) {
        double fraction = Double.isFinite(powerFraction) ? Range.clip(powerFraction, -1.0, 1.0) : 0.0;
        motor.setVelocity(fraction * MAX_ROLLER_TICKS_PER_SEC);
    }

    private static double clampServo(double position, double fallback) {
        if (!Double.isFinite(position)) {
            return fallback;
        }
        return Range.clip(position, 0.0, 1.0);
    }

    /**
     * Jam detection state machine. Called from {@link #update()} (auto, via Robot.periodic) and
     * from {@link #set(double, double, double)} (teleop, every loop).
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
                applyOutputs(); // Restore the requested powers after recovery.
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
        intakeAmps = intakeMotor.getCurrent(CurrentUnit.AMPS);
        jamHits = intakeAmps >= jamCurrentAmps ? jamHits + 1 : 0;
        if (jamHits >= JAM_CONFIRM_POLLS) {
            jamHits = 0;
            unjamming = true;
            jamTimer.reset();
            flashJamLed();
            applyOutputs(); // Reverse immediately instead of waiting for the next loop.
        }
    }

    /** Auto path: Robot.periodic() calls this every loop. Not driven by the scheduler. */
    public void update() {
        updateJam();
    }

    public Command updateCommand() {
        return new InstantCommand(this::update, this);
    }

    /** Stops the rollers and leaves the blocker where it was last requested. */
    public void stop() {
        set(0, 0, reqBlockPos);
    }

    public Command stopCommand() {
        return new InstantCommand(this::stop, this);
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

    public void setFlowerPosition(double pos) {
        if (Double.isFinite(pos)) {
            dropdown.setPosition(Range.clip(pos, 0.0, 1.0));
        }
    }

    public Command setFlowerPositionCommand(double pos) {
        return new InstantCommand(() -> setFlowerPosition(pos), this);
    }

    public double getFlowerPosition() {
        return dropdown.getPosition();
    }

    public void setNectarPosition(double position) {
        if (Double.isFinite(position)) {
            nectar.setPosition(Range.clip(position, 0.0, 1.0));
        }
    }

    public Command setNectarPositionCommand(double position) {
        return new InstantCommand(() -> setNectarPosition(position), this);
    }

    public double getNectarPosition() {
        return nectar.getPosition();
    }

    public void setBlockerPosition(double pos) {
        reqBlockPos = clampServo(pos, reqBlockPos);
        blocker.setPosition(reqBlockPos);
    }

    public Command setBlockerPositionCommand(double pos) {
        return new InstantCommand(() -> setBlockerPosition(pos), this);
    }

    public double getBlockerPosition() {
        return reqBlockPos;
    }

    public void flowerDown() {
        setFlowerPosition(FLOWER_DOWN_POS);
    }

    public void flowerUp() {
        setFlowerPosition(FLOWER_UP_POS);
    }

    public void nectarDown() {
        setNectarPosition(NECTAR_DOWN_POS);
    }

    public void nectarUp() {
        setNectarPosition(NECTAR_UP_POS);
    }

    public void transfer() {
        set(1, transferMotorPower(), BLOCKER_OPEN_POS);
    }

    public Command transferCommand() {
        return new InstantCommand(this::transfer, this);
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
                topBallTriggered = isTopBallDetected();
                if (topBallTriggered) {
                    triggeredTimer.reset();
                }
                set(1, 1, BLOCKER_BLOCKED_POS);
            }

            @Override
            public void execute() {
                set(1, 1, BLOCKER_BLOCKED_POS);
                if (!topBallTriggered && isTopBallDetected()) {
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

    public void intake() {
        set(1, 0.5, BLOCKER_BLOCKED_POS);
    }

    public Command intakeCommand() {
        return new InstantCommand(this::intake, this);
    }

    public void idle() {
        set(0, 0, BLOCKER_OPEN_POS);
    }

    public Command idleCommand() {
        return new InstantCommand(this::idle, this);
    }

    public Command flowerDownCommand() {
        return new InstantCommand(this::flowerDown, this);
    }

    public Command flowerUpCommand() {
        return new InstantCommand(this::flowerUp, this);
    }

    public void blockerOn() {
        setBlockerPosition(BLOCKER_BLOCKED_POS);
    }

    public void blockerOff() {
        setBlockerPosition(BLOCKER_OPEN_POS);
    }

    public Command blockerOnCommand() {
        return new InstantCommand(this::blockerOn, this);
    }

    public Command blockerOffCommand() {
        return new InstantCommand(this::blockerOff, this);
    }

    public Command nectarDownCommand() {
        return new InstantCommand(this::nectarDown, this);
    }

    public Command nectarUpCommand() {
        return new InstantCommand(this::nectarUp, this);
    }
}
