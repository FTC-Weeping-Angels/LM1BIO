package org.firstinspires.ftc.teamcode.Opmodes.Tele;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.FieldTags;
import org.firstinspires.ftc.teamcode.Util.RayCasting;

@TeleOp(name = "LM2 TELEOP", group = "Linear OpMode")
@Config
public class testingtele extends LinearOpMode {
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
    private final ElapsedTime nectarDropdownTimer = new ElapsedTime();
    private int nectarDropdownPhase = 0;
    private final ElapsedTime gamepad2IntakeTimer = new ElapsedTime();
    private int gamepad2IntakePhase = 0;

    private double looptime = 0;

    @Override
    public void runOpMode() {
        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap, true);
        turret.setMode(Turret.Mode.odo);
        shooter = new Shooter(hardwareMap);
        localizer = new Localizer(hardwareMap);
        rayCast = Robot.createFieldHalves();

        // TeleOp inherits the auto pose because Pinpoint keeps counting across OpMode switches.
        localizer.setStartFromPinpoint(true);

        Gamepad currentGamepad1 = new Gamepad();
        Gamepad currentGamepad2 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();
        Gamepad previousGamepad2 = new Gamepad();

        while (!opModeIsActive() && opModeInInit()) {
            localizer.initLoop();
            if (localizer.isReady()) {
                telemetry.addData("Start pose (Pinpoint) x, y, deg", "%.2f, %.2f, %.1f",
                        localizer.getX(), localizer.getY(), Math.toDegrees(localizer.getHeading()));
            }
            telemetry.update();
        }

        telemetry.addData("Status", "Ready");
        telemetry.update();

        intake.nectarDown();
        nectarDropdownTimer.reset();
        nectarDropdownPhase = 2;

        try {
            while (opModeIsActive() && !isStopRequested()) {
                loopTimer.reset();
                previousGamepad1.copy(currentGamepad1);
                previousGamepad2.copy(currentGamepad2);
                currentGamepad1.copy(gamepad1);
                currentGamepad2.copy(gamepad2);

                handlePosePresets(currentGamepad1, previousGamepad1, currentGamepad2, previousGamepad2);
                handleShooterAndTurretControls(currentGamepad1, previousGamepad1,
                        currentGamepad2, previousGamepad2);
                handleIntakeControls(currentGamepad1, previousGamepad1,
                        currentGamepad2, previousGamepad2);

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
        } finally {
            drive.stop();
            intake.stop();
            shooter.stop();
            localizer.stop();
            FieldTags.setBlueFlip(false);
        }
    }

    private void handlePosePresets(Gamepad current1, Gamepad previous1,
                                   Gamepad current2, Gamepad previous2) {
        if (pressed(current1.square, previous1.square)) {
            localizer.setPose(38, 72, Math.toRadians(0));
        }
        if (pressed(current2.circle, previous2.circle)) { // Garden corner preset.
            localizer.setPose(7.7, 8.8, Math.toRadians(0));
        }
        if (pressed(current2.square, previous2.square)) { // HP corner preset.
            localizer.setPose(10, 134.5, Math.toRadians(0));
        }
    }

    private void handleShooterAndTurretControls(Gamepad current1, Gamepad previous1,
                                                Gamepad current2, Gamepad previous2) {
        if (pressed(current1.right_bumper, previous1.right_bumper)) {
            intakeBurstTimer.reset();
            intakeBurstActive = true;
        }
        if (intakeBurstActive && intakeBurstTimer.seconds() >= INTAKE_BURST_DURATION_SECONDS) {
            intakeBurstActive = false;
            gamepad1.rumble(BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_MS);
            gamepad2.rumble(BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_MS);
        }

        if (current2.left_trigger >= HOOD_TRIGGER_THRESHOLD
                && previous2.left_trigger < HOOD_TRIGGER_THRESHOLD) {
            hoodOffset = Range.clip(hoodOffset - HOOD_ADJUST_STEP, -1.0, 1.0);
        }
        if (current2.right_trigger >= HOOD_TRIGGER_THRESHOLD
                && previous2.right_trigger < HOOD_TRIGGER_THRESHOLD) {
            hoodOffset = Range.clip(hoodOffset + HOOD_ADJUST_STEP, -1.0, 1.0);
        }

        if (pressed(current1.triangle, previous1.triangle)) {
            turretEnabled = !turretEnabled;
            if (turretEnabled) {
                turret.setMode(Turret.Mode.odo);
            } else {
                turret.setMode(Turret.Mode.fixed);
                turret.setTargetDegrees(Turret.MANUAL_TARGET_ANGLE_DEG);
            }
        }

        if (pressed(current1.cross, previous1.cross)) {
            shooterEnabled = !shooterEnabled;
        }

        if (pressed(current2.left_bumper, previous2.left_bumper)) {
            turret.adjustAimOffsetDeg(-TURRET_AIM_OFFSET_STEP_DEG);
        }
        if (pressed(current2.right_bumper, previous2.right_bumper)) {
            turret.adjustAimOffsetDeg(TURRET_AIM_OFFSET_STEP_DEG);
        }
        if (pressed(current2.triangle, previous2.triangle)) {
            shooterVelocityOffset += SHOOTER_VELOCITY_ADJUST_STEP;
        }
        if (pressed(current2.cross, previous2.cross)) {
            shooterVelocityOffset -= SHOOTER_VELOCITY_ADJUST_STEP;
        }
    }

    private void handleIntakeControls(Gamepad current1, Gamepad previous1,
                                      Gamepad current2, Gamepad previous2) {
        if (pressed(current1.dpad_down, previous1.dpad_down)) {
            intake.setFlowerPosition(Intake.FLOWER_DOWN_POS);
            nectarDropdownTimer.reset();
            nectarDropdownPhase = 1;
        } else if (pressed(current1.dpad_up, previous1.dpad_up)) {
            intake.nectarDown();
            nectarDropdownTimer.reset();
            nectarDropdownPhase = 2;
        }
        if (pressed(current1.start, previous1.start)) {
            intake.nectarDown();
            nectarDropdownTimer.reset();
            nectarDropdownPhase = 2;
        }
        if (nectarDropdownPhase != 0
                && nectarDropdownTimer.milliseconds() >= NECTAR_DROPDOWN_DELAY_MS) {
            if (nectarDropdownPhase == 1) {
                intake.nectarUp();
            } else {
                intake.setFlowerPosition(Intake.FLOWER_UP_POS);
            }
            nectarDropdownPhase = 0;
        }

        if (pressed(current2.dpad_up, previous2.dpad_up)) {
            intake.nectarDown();
            nectarDropdownTimer.reset();
            nectarDropdownPhase = 2;
        }
        if (pressed(current2.dpad_down, previous2.dpad_down)) {
            intake.setFlowerPosition(Intake.FLOWER_DOWN_POS);
            nectarDropdownTimer.reset();
            nectarDropdownPhase = 1;
        }
        if (pressed(current2.dpad_left, previous2.dpad_left)) {
            intake.setFlowerPosition(Intake.FLOWER_DOWN_POS);
            gamepad2IntakeTimer.reset();
            gamepad2IntakePhase = 1;
        }
        if (pressed(current2.dpad_right, previous2.dpad_right)) {
            intake.setFlowerPosition(Intake.FLOWER_DOWN_POS);
            gamepad2IntakeTimer.reset();
            gamepad2IntakePhase = 2;
        }
        if ((gamepad2IntakePhase == 1 || gamepad2IntakePhase == 2)
                && gamepad2IntakeTimer.milliseconds() >= NECTAR_DROPDOWN_DELAY_MS) {
            if (gamepad2IntakePhase == 1) {
                intake.nectarDown();
                gamepad2IntakePhase = 0;
            } else {
                intake.nectarUp();
                gamepad2IntakeTimer.reset();
                gamepad2IntakePhase = 3;
            }
        } else if (gamepad2IntakePhase == 3
                && gamepad2IntakeTimer.milliseconds() >= NECTAR_DROPDOWN_DELAY_MS) {
            intake.setFlowerPosition(Intake.FLOWER_UP_POS);
            gamepad2IntakePhase = 0;
        }

        if (pressed(current1.dpad_left, previous1.dpad_left)) {
            manualBlockerPosition = Range.clip(
                    manualBlockerPosition + BLOCKER_ADJUST_STEP, 0.0, 1.0);
            manualBlockerAdjusted = true;
            intake.setBlockerPosition(manualBlockerPosition);
        }
        if (pressed(current1.dpad_right, previous1.dpad_right)) {
            manualBlockerPosition = Range.clip(
                    manualBlockerPosition - BLOCKER_ADJUST_STEP, 0.0, 1.0);
            manualBlockerAdjusted = true;
            intake.setBlockerPosition(manualBlockerPosition);
        }

        if (intakeBurstActive) {
            // Pause the burst during a turret dead-zone snap; skip the write to hold the last output.
            if (!turret.isWrapping()) {
                intake.set(1, 0.71, blockerOrDefault(Intake.BLOCKER_OPEN_POS));
            }
        } else if (current1.right_trigger >= 0.5) {
            if (!intake.isTopBallDetected()) {
                intake.set(1, 1, blockerOrDefault(Intake.BLOCKER_BLOCKED_POS));
            } else {
                intake.set(1, 0, blockerOrDefault(Intake.BLOCKER_BLOCKED_POS));
            }
        } else if (current1.left_trigger >= 0.5) {
            intake.set(-1, -1, blockerOrDefault(Intake.BLOCKER_OPEN_POS));
        } else if (current1.left_bumper) {
            intake.set(0, 0.8, blockerOrDefault(Intake.BLOCKER_OPEN_POS));
        } else {
            intake.set(0, 0, blockerOrDefault(Intake.BLOCKER_BLOCKED_POS));
        }
        intake.updateBallDetectionLed();
    }

    private double blockerOrDefault(double branchDefault) {
        return manualBlockerAdjusted ? manualBlockerPosition : branchDefault;
    }

    private static boolean pressed(boolean current, boolean previous) {
        return current && !previous;
    }
}
