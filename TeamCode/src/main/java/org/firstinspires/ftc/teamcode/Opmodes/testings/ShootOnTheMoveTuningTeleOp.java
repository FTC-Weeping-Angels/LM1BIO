package org.firstinspires.ftc.teamcode.Opmodes.testings;

import android.util.Pair;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Config.Subsystems.shootersauce;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;

/** SOTM-only tuning TeleOp with the standard testingtele drive and mechanism controls. */
@TeleOp(name = "Shoot On The Move Tuning", group = "Testing")
public class ShootOnTheMoveTuningTeleOp extends LinearOpMode {
    private static final double SHOOTER_VELOCITY_ADJUST_STEP = 25.0;
    private static final double MAX_SHOOTER_VELOCITY_TICKS_PER_SEC = 5200.0;
    private static final double SERVO_STARTUP_WAIT_MS = 250.0;
    private static final double HOOD_ADJUST_STEP = 0.01;
    private static final double HOOD_TRIGGER_THRESHOLD = 0.5;
    private static final double TURRET_AIM_OFFSET_STEP_DEG = 1.0;
    private static final double HIVE_SELECTION_Y_IN = 70.75;
    private static final double DASHBOARD_CENTER_IN = 70.75;

    @Override
    public void runOpMode() {
        Drivetrain drive = new Drivetrain();
        drive.init(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Localizer localizer = new Localizer(hardwareMap);
        Turret turret = new Turret(hardwareMap, false);
        turret.setMode(Turret.Mode.sotm);
        shootersauce shooter = new shootersauce(hardwareMap);
        LookUpTable shooterTable = new LookUpTable();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        Gamepad current1 = new Gamepad();
        Gamepad previous1 = new Gamepad();
        Gamepad current2 = new Gamepad();
        Gamepad previous2 = new Gamepad();
        ElapsedTime servoStartupTimer = new ElapsedTime();
        int servoStartupPhase = 0;

        telemetry.addLine("G1 sticks: drive | Square/Circle: reset pose | Cross: shooter on/off");
        telemetry.addLine("G1 RB: intake/transfer | RT: intake until top ball | LT: reverse");
        telemetry.addLine("G1 D-pad: stopper/flower | G2 D-pad: shooter offset/nectar");
        telemetry.addLine("G2 triggers: hood offset | bumpers: turret aim offset | turret is SOTM only");
        telemetry.update();

        while (opModeInInit() && !isStopRequested()) {
            localizer.initLoop();
            idle();
        }
        waitForStart();

        boolean shooterEnabled = true;
        double shooterTargetVelocity = 0;
        double shooterVelocityOffset = 0;
        double hoodOffset = -0.001;

        try {
            while (opModeIsActive()) {
                previous1.copy(current1);
                current1.copy(gamepad1);
                previous2.copy(current2);
                current2.copy(gamepad2);

                // Match testingtele's startup servo sequence: flower down, nectar down, flower up.
                if (servoStartupPhase == 0) {
                    intake.setdroppos(0.99);
                    servoStartupTimer.reset();
                    servoStartupPhase = 1;
                } else if (servoStartupPhase == 1
                        && servoStartupTimer.milliseconds() >= SERVO_STARTUP_WAIT_MS) {
                    intake.getnectar().setPosition(0.33);
                    servoStartupTimer.reset();
                    servoStartupPhase = 2;
                } else if (servoStartupPhase == 2
                        && servoStartupTimer.milliseconds() >= 800) {
                    intake.setdroppos(0.7);
                    servoStartupPhase = 3;
                }

                // Same field pose presets as testingtele.
                if (current1.square && !previous1.square) {
                    localizer.setPose(38, 72, Math.toRadians(0));
                }
                if (current1.circle && !previous1.circle) {
                    localizer.setPose(113, 72, Math.toRadians(180));
                }

                if (current2.left_trigger >= HOOD_TRIGGER_THRESHOLD
                        && previous2.left_trigger < HOOD_TRIGGER_THRESHOLD) {
                    hoodOffset = Range.clip(hoodOffset - HOOD_ADJUST_STEP, -1.0, 1.0);
                }
                if (current2.right_trigger >= HOOD_TRIGGER_THRESHOLD
                        && previous2.right_trigger < HOOD_TRIGGER_THRESHOLD) {
                    hoodOffset = Range.clip(hoodOffset + HOOD_ADJUST_STEP, -1.0, 1.0);
                }

                if (current1.cross && !previous1.cross) {
                    shooterEnabled = !shooterEnabled;
                }
                if (current2.left_bumper && !previous2.left_bumper) {
                    turret.adjustAimOffsetDeg(-TURRET_AIM_OFFSET_STEP_DEG);
                }
                if (current2.right_bumper && !previous2.right_bumper) {
                    turret.adjustAimOffsetDeg(TURRET_AIM_OFFSET_STEP_DEG);
                }
                if (current2.dpad_up && !previous2.dpad_up) {
                    shooterVelocityOffset += SHOOTER_VELOCITY_ADJUST_STEP;
                }
                if (current2.dpad_down && !previous2.dpad_down) {
                    shooterVelocityOffset -= SHOOTER_VELOCITY_ADJUST_STEP;
                }
                if (current2.dpad_left && !previous2.dpad_left) {
                    intake.setnectarup();
                }
                if (current2.dpad_right && !previous2.dpad_right) {
                    intake.setnectardown();
                }

                // Keep drive axes and mecanum mixing identical to testingtele.
                drive.Speed = gamepad1.left_stick_y;
                drive.Strafe = gamepad1.left_stick_x;
                drive.Turn = -gamepad1.right_stick_x * 0.9;
                drive.leftFrontPower = Range.clip(drive.Speed - drive.Strafe + drive.Turn, -1, 1);
                drive.rightFrontPower = Range.clip(drive.Speed + drive.Strafe - drive.Turn, -1, 1);
                drive.leftRearPower = Range.clip(drive.Speed + drive.Strafe + drive.Turn, -1, 1);
                drive.rightRearPower = Range.clip(drive.Speed - drive.Strafe - drive.Turn, -1, 1);
                drive.updateMotorPowers();

                // Copy testingtele intake and transfer behavior.
                if (current1.right_bumper) {
                    intake.set(1, 0.71, intake.UP);
                } else if (current1.right_trigger >= 0.5) {
                    if (!intake.topball().getState()) {
                        intake.set(1, 1);
                    } else {
                        intake.set(1, 0);
                    }
                } else if (current1.left_trigger >= 0.5) {
                    intake.set(-1, -1, intake.UP);
                } else {
                    intake.set(0, 0);
                }
                intake.updateBallDetectionLed();

                if (current1.dpad_left) {
                    intake.setblockpos(intake.getstopper().getPosition() + 0.005);
                }
                if (current1.dpad_right) {
                    intake.setblockpos(intake.getstopper().getPosition() - 0.005);
                }
                if (current1.dpad_up) {
                    intake.setdroppos(0.7);
                }
                if (current1.dpad_down) {
                    intake.setdroppos(0.99);
                }

                localizer.update();
                double x = localizer.getX();
                double y = localizer.getY();
                double headingRad = localizer.getHeading();
                double headingDeg = Math.toDegrees(headingRad);
                double velocityX = localizer.getVelocityXInchesPerSecond();
                double velocityY = localizer.getVelocityYInchesPerSecond();
                boolean targetingHpHive = y >= HIVE_SELECTION_Y_IN;

                turret.setTargetingHpHive(targetingHpHive);
                turret.setPose(new Pair<>(x, y), headingDeg);
                turret.setSotmVelocity(velocityX, velocityY);
                turret.update();

                double distance = turret.distanceToGoal(x, y);
                double lookupVelocity = shooterTable.getRPM(distance);
                double lookupHoodPosition = shooterTable.getHood(distance);
                double appliedHoodPosition = Range.clip(lookupHoodPosition + hoodOffset, 0.0, 1.0);
                shooter.sethoodPosition(appliedHoodPosition);

                if (shooterEnabled) {
                    shooterTargetVelocity = Range.clip(
                            lookupVelocity + shooterVelocityOffset,
                            0,
                            MAX_SHOOTER_VELOCITY_TICKS_PER_SEC);
                    shooter.getTargetRPM(shooterTargetVelocity);
                    shooter.shooterspeed();
                } else {
                    shooterTargetVelocity = 0;
                    shooter.stopShooter();
                }

                double dashboardX = x - DASHBOARD_CENTER_IN;
                double dashboardY = y - DASHBOARD_CENTER_IN;
                TelemetryPacket dashboardPacket = new TelemetryPacket();
                dashboardPacket.put("Pinpoint X (in)", x);
                dashboardPacket.put("Pinpoint Y (in)", y);
                dashboardPacket.put("Pinpoint heading (deg)", headingDeg);
                dashboardPacket.put("Pinpoint velocity X (in/s)", velocityX);
                dashboardPacket.put("Pinpoint velocity Y (in/s)", velocityY);
                dashboardPacket.fieldOverlay()
                        .setStroke("#00A6FF")
                        .setStrokeWidth(2)
                        .strokeCircle(dashboardX, dashboardY, 6)
                        .strokeLine(dashboardX, dashboardY,
                                dashboardX + 8 * Math.cos(headingRad),
                                dashboardY + 8 * Math.sin(headingRad))
                        .setStroke("#FFFFFF")
                        .strokeCircle(dashboardX, dashboardY, 1.2)
                        .setStroke("#FF5555")
                        .strokeCircle(RobotConstants.HP_HIVE_X - DASHBOARD_CENTER_IN,
                                RobotConstants.HP_HIVE_Y - DASHBOARD_CENTER_IN, 3)
                        .setStroke("#55FF55")
                        .strokeCircle(RobotConstants.GARDEN_HIVE_X - DASHBOARD_CENTER_IN,
                                RobotConstants.GARDEN_HIVE_Y - DASHBOARD_CENTER_IN, 3);
                dashboard.sendTelemetryPacket(dashboardPacket);

                telemetry.addData("Turret mode", "SOTM");
                telemetry.addData("Target hive", turret.getTargetName());
                telemetry.addData("X / Y", "%.1f / %.1f in", x, y);
                telemetry.addData("Heading", "%.1f deg", headingDeg);
                telemetry.addData("Field velocity", "vx %.1f, vy %.1f in/s", velocityX, velocityY);
                telemetry.addData("SOTM flight time", "%.3f s", turret.getSotmFlightTime());
                telemetry.addData("Turret target angle", "%.1f deg", turret.getTargetAngle());
                telemetry.addData("Turret servo position", "%.3f", turret.getServoPosition());
                telemetry.addData("Turret aim offset", "%.1f deg", turret.getAimOffsetDeg());
                telemetry.addData("Distance to hive", "%.1f in", distance);
                telemetry.addData("Nectar / stopper position", "%.2f / %.2f",
                        intake.getnectar().getPosition(), intake.getstopper().getPosition());
                telemetry.addData("Flower position", "%.3f", intake.getDropdown().getPosition());
                telemetry.addData("Top ball sensor", intake.topball().getState());
                telemetry.addData("Shooter", shooterEnabled ? "ON" : "OFF");
                telemetry.addData("Shooter target", "%.0f ticks/s", shooterTargetVelocity);
                telemetry.addData("Shooter velocity offset", "%+.0f ticks/s", shooterVelocityOffset);
                telemetry.addData("Shooter measured", "%.0f ticks/s",
                        shooter.getbottomshooter().getVelocity());
                telemetry.addData("Hood position / offset", "%.3f / %+.3f",
                        appliedHoodPosition, hoodOffset);
                telemetry.update();
            }
        } finally {
            shooter.stopShooter();
            intake.set(0, 0);
            drive.leftFrontPower = 0;
            drive.rightFrontPower = 0;
            drive.leftRearPower = 0;
            drive.rightRearPower = 0;
            drive.updateMotorPowers();
        }
    }
}
