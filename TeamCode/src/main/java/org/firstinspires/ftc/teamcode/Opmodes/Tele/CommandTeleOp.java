package org.firstinspires.ftc.teamcode.Opmodes.Tele;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;

import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.FieldTags;
import org.firstinspires.ftc.teamcode.Util.OpModeCommand;
import org.firstinspires.ftc.teamcode.Util.RayCasting;

/**
 * Command-based version of {@link testingtele}. Continuous control runs from one scheduler
 * {@link RunCommand}; button presses are edge-detected by SolversLib {@link Trigger}s and mapped
 * to instant or sequential commands.
 */
@TeleOp(name = "LM2 TELEOP COMMAND", group = "Command OpMode")
@Config
public class CommandTeleOp extends OpModeCommand {
    public static boolean debug = false;
    private static final double SHOOTER_VELOCITY_ADJUST_STEP = 25.0;
    private static final double MAX_SHOOTER_VELOCITY_TICKS_PER_SEC = 5200.0;
    private static final double HOOD_ADJUST_STEP = 0.01;
    private static final double HOOD_TRIGGER_THRESHOLD = 0.5;
    private static final double TURRET_AIM_OFFSET_STEP_DEG = 1.0;
    private static final double INTAKE_BURST_DURATION_SECONDS = 1.1;
    private static final double NECTAR_DROPDOWN_DELAY_MS = 300.0;
    private static final int BURST_END_RUMBLE_MS = 250;
    private static final double BURST_END_RUMBLE_POWER = 1.0;
    private static final double BLOCKER_ADJUST_STEP = 0.005;

    public static double distanceINCH;

    private Localizer localizer;
    private RayCasting rayCast;
    private Drivetrain drive;
    private Intake intake;
    private Turret turret;
    private Shooter shooter;

    private boolean shooterEnabled = true;
    private boolean turretEnabled = true;
    private boolean debugVisionActive = false;
    private double shooterVelocityOffset = 0;
    private double hoodOffset = -0.001;
    private double manualBlockerPosition = Intake.BLOCKER_BLOCKED_POS;
    private boolean manualBlockerAdjusted = false;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime intakeBurstTimer = new ElapsedTime();
    private boolean intakeBurstActive = false;

    private double looptime = 0;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();

        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap, true);
        turret.setMode(Turret.Mode.odo);
        shooter = new Shooter(hardwareMap);
        localizer = new Localizer(hardwareMap);
        rayCast = Robot.createFieldHalves();

        // TeleOp inherits the auto pose because Pinpoint keeps counting across OpMode switches.
        localizer.setStartFromPinpoint(true);

        shooterEnabled = true;
        turretEnabled = true;
        debugVisionActive = false;
        shooterVelocityOffset = 0;
        hoodOffset = -0.001;
        manualBlockerPosition = Intake.BLOCKER_BLOCKED_POS;
        manualBlockerAdjusted = false;
        intakeBurstActive = false;
        looptime = 0;

        bindTriggers();
    }

    @Override
    public void init_loop() {
        localizer.initLoop();
        if (localizer.isReady()) {
            telemetry.addData("Start pose (Pinpoint) x, y, deg", "%.2f, %.2f, %.1f",
                    localizer.getX(), localizer.getY(), Math.toDegrees(localizer.getHeading()));
        }
        telemetry.update();
    }

    @Override
    public void start() {
        telemetry.addData("Status", "Ready");
        telemetry.update();

        schedule(new RunCommand(this::updateTeleop));
        schedule(new SequentialCommandGroup(
                intake.nectarDownCommand(),
                new WaitCommand((long) NECTAR_DROPDOWN_DELAY_MS),
                intake.setFlowerPositionCommand(Intake.FLOWER_UP_POS)));
    }

    private void bindTriggers() {
        // Pose presets.
        new Trigger(() -> gamepad1.square).whenActive(
                localizer.setPoseCommand(38, 72, Math.toRadians(0)));
        new Trigger(() -> gamepad2.circle).whenActive( // Garden corner preset.
                localizer.setPoseCommand(7.7, 8.8, Math.toRadians(0)));
        new Trigger(() -> gamepad2.square).whenActive( // HP corner preset.
                localizer.setPoseCommand(10, 134.5, Math.toRadians(0)));

        // Intake burst start; the burst duration and end rumble are handled in updateIntake().
        new Trigger(() -> gamepad1.right_bumper).whenActive(() -> {
            intakeBurstTimer.reset();
            intakeBurstActive = true;
        });

        // Hood offset adjustment on trigger press.
        new Trigger(() -> gamepad2.left_trigger >= HOOD_TRIGGER_THRESHOLD).whenActive(() -> {
            hoodOffset = Range.clip(hoodOffset - HOOD_ADJUST_STEP, -1.0, 1.0);
        });
        new Trigger(() -> gamepad2.right_trigger >= HOOD_TRIGGER_THRESHOLD).whenActive(() -> {
            hoodOffset = Range.clip(hoodOffset + HOOD_ADJUST_STEP, -1.0, 1.0);
        });

        // Shooter and turret toggles / offsets.
        new Trigger(() -> gamepad1.triangle).whenActive(() -> {
            turretEnabled = !turretEnabled;
            if (turretEnabled) {
                turret.setMode(Turret.Mode.odo);
            } else {
                turret.setMode(Turret.Mode.fixed);
                turret.setTargetDegrees(Turret.MANUAL_TARGET_ANGLE_DEG);
            }
        });
        new Trigger(() -> gamepad1.cross).whenActive(() -> {
            shooterEnabled = !shooterEnabled;
        });
        new Trigger(() -> gamepad2.left_bumper).whenActive(
                turret.adjustAimOffsetDegCommand(-TURRET_AIM_OFFSET_STEP_DEG));
        new Trigger(() -> gamepad2.right_bumper).whenActive(
                turret.adjustAimOffsetDegCommand(TURRET_AIM_OFFSET_STEP_DEG));
        new Trigger(() -> gamepad2.triangle).whenActive(() -> {
            shooterVelocityOffset += SHOOTER_VELOCITY_ADJUST_STEP;
        });
        new Trigger(() -> gamepad2.cross).whenActive(() -> {
            shooterVelocityOffset -= SHOOTER_VELOCITY_ADJUST_STEP;
        });

        // Delayed flower/nectar dropdown sequences.
        new Trigger(() -> gamepad1.dpad_down).whenActive(() -> scheduleIntakeSequence(
                intake.setFlowerPositionCommand(Intake.FLOWER_DOWN_POS),
                new WaitCommand((long) NECTAR_DROPDOWN_DELAY_MS),
                intake.nectarUpCommand()));
        new Trigger(() -> gamepad1.dpad_up).whenActive(this::scheduleNectarDownThenFlowerUp);
        new Trigger(() -> gamepad1.start).whenActive(this::scheduleNectarDownThenFlowerUp);

        new Trigger(() -> gamepad2.dpad_up).whenActive(this::scheduleNectarDownThenFlowerUp);
        new Trigger(() -> gamepad2.dpad_down).whenActive(() -> scheduleIntakeSequence(
                intake.setFlowerPositionCommand(Intake.FLOWER_DOWN_POS),
                new WaitCommand((long) NECTAR_DROPDOWN_DELAY_MS),
                intake.nectarUpCommand()));
        new Trigger(() -> gamepad2.dpad_left).whenActive(() -> scheduleIntakeSequence(
                intake.setFlowerPositionCommand(Intake.FLOWER_DOWN_POS),
                new WaitCommand((long) NECTAR_DROPDOWN_DELAY_MS),
                intake.nectarDownCommand()));
        new Trigger(() -> gamepad2.dpad_right).whenActive(() -> scheduleIntakeSequence(
                intake.setFlowerPositionCommand(Intake.FLOWER_DOWN_POS),
                new WaitCommand((long) NECTAR_DROPDOWN_DELAY_MS),
                intake.nectarUpCommand(),
                new WaitCommand((long) NECTAR_DROPDOWN_DELAY_MS),
                intake.setFlowerPositionCommand(Intake.FLOWER_UP_POS)));

        // Manual blocker adjustment.
        new Trigger(() -> gamepad1.dpad_left).whenActive(() -> {
            manualBlockerPosition = Range.clip(
                    manualBlockerPosition + BLOCKER_ADJUST_STEP, 0.0, 1.0);
            manualBlockerAdjusted = true;
            intake.setBlockerPosition(manualBlockerPosition);
        });
        new Trigger(() -> gamepad1.dpad_right).whenActive(() -> {
            manualBlockerPosition = Range.clip(
                    manualBlockerPosition - BLOCKER_ADJUST_STEP, 0.0, 1.0);
            manualBlockerAdjusted = true;
            intake.setBlockerPosition(manualBlockerPosition);
        });
    }

    private void scheduleNectarDownThenFlowerUp() {
        scheduleIntakeSequence(
                intake.nectarDownCommand(),
                new WaitCommand((long) NECTAR_DROPDOWN_DELAY_MS),
                intake.setFlowerPositionCommand(Intake.FLOWER_UP_POS));
    }

    /**
     * Schedules a new intake servo sequence. The group requires {@link Intake}, so starting a new
     * sequence interrupts any previous one instead of letting stale delayed steps run.
     */
    private void scheduleIntakeSequence(Command... commands) {
        schedule(new SequentialCommandGroup(commands));
    }

    private void updateTeleop() {
        loopTimer.reset();

        drive.drive(gamepad1.left_stick_y, gamepad1.left_stick_x,
                -gamepad1.right_stick_x * 0.9);

        localizer.update();
        double xPos = localizer.getX();
        double yPos = localizer.getY();
        double heading = localizer.getHeading();

        rayCast.update(xPos, yPos);
        turret.setTargetingHpHive(FieldTags.BLUE_GARDEN.equals(rayCast.getFirstZoneId()));
        turret.setPose(xPos, yPos, Math.toDegrees(heading));
        if (!turretEnabled) {
            turret.setTargetDegrees(Turret.MANUAL_TARGET_ANGLE_DEG);
        }
        turret.update();

        distanceINCH = turret.distanceToGoal(xPos, yPos);
        double hoodPosition = Range.clip(
                LookUpTable.getHood(distanceINCH) + hoodOffset, 0.0, 1.0);
        shooter.setHoodPosition(hoodPosition);

        if (shooterEnabled) {
            double targetVelocity = Range.clip(
                    LookUpTable.getRPM(distanceINCH) + shooterVelocityOffset,
                    0, MAX_SHOOTER_VELOCITY_TICKS_PER_SEC);
            shooter.setTargetVelocity(targetVelocity);
            shooter.update();
        } else {
            shooter.stop();
        }

        updateIntake();

        Robot.teleTelemetry(telemetry, xPos, yPos, heading, turretEnabled,
                turret.getAimOffsetDeg(), shooterVelocityOffset);
        telemetry.addData("Zone(s)",
                rayCast.isInside() ? rayCast.getZoneIds().toString() : "none");
        if (debug) {
            debugVisionActive = true;
            Localizer.Snapshot snapshot = localizer.pollTags();
            Robot.addDebug(telemetry, looptime, distanceINCH, shooter, turret, intake);
            localizer.debugTelemetry(telemetry, snapshot);
        } else if (debugVisionActive) {
            localizer.pause();
            debugVisionActive = false;
        }
        telemetry.update();

        looptime = loopTimer.milliseconds();
    }

    private void updateIntake() {
        if (intakeBurstActive
                && intakeBurstTimer.seconds() >= INTAKE_BURST_DURATION_SECONDS) {
            intakeBurstActive = false;
            gamepad1.rumble(BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_MS);
            gamepad2.rumble(BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_MS);
        }

        if (intakeBurstActive) {
            // Pause the burst during a turret dead-zone snap; skip the write to hold the last output.
            if (!turret.isWrapping()) {
                intake.set(1, 0.71, blockerOrDefault(Intake.BLOCKER_OPEN_POS));
            }
        } else if (gamepad1.right_trigger >= 0.5) {
            if (!intake.isTopBallDetected()) {
                intake.set(1, 1, blockerOrDefault(Intake.BLOCKER_BLOCKED_POS));
            } else {
                intake.set(1, 0, blockerOrDefault(Intake.BLOCKER_BLOCKED_POS));
            }
        } else if (gamepad1.left_trigger >= 0.5) {
            intake.set(-1, -1, blockerOrDefault(Intake.BLOCKER_OPEN_POS));
        } else if (gamepad1.left_bumper) {
            intake.set(0, 0.8, blockerOrDefault(Intake.BLOCKER_OPEN_POS));
        } else {
            intake.set(0, 0, blockerOrDefault(Intake.BLOCKER_BLOCKED_POS));
        }
        intake.updateBallDetectionLed();
    }

    private double blockerOrDefault(double branchDefault) {
        return manualBlockerAdjusted ? manualBlockerPosition : branchDefault;
    }

    @Override
    public void stop() {
        super.stop();
        if (drive != null) {
            drive.stop();
        }
        if (intake != null) {
            intake.stop();
        }
        if (shooter != null) {
            shooter.stop();
        }
        if (localizer != null) {
            localizer.stop();
        }
    }
}
