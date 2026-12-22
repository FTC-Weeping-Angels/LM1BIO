package org.firstinspires.ftc.teamcode.Opmodes.testings;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;


import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.shootersauce;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;

/** Tune shootersauce velocity and hood settings independently. */
@Config
@TeleOp(name = "Shooter Tuning", group = "Testing")
public class ShooterTuningTeleOp extends LinearOpMode {
    public static double TARGET_VELOCITY_TICKS_PER_SEC = RobotConstants.TEST_SHOOTER_RPM;
    private static final double VELOCITY_STEP_TICKS_PER_SEC = 25.0;
    private static final double FINE_VELOCITY_STEP_TICKS_PER_SEC = 5.0;
    private static final double HOOD_STEP = 0.01;
    private static final double MAX_TEST_VELOCITY_TICKS_PER_SEC = 5200.0;
    private static final double MIN_TEST_HOOD_POSITION = 0.54;
    private static final double MAX_TEST_HOOD_POSITION = 0.99;
    private static final double HIVE_SELECTION_Y_IN = 70.75; // Pedro field centerline; hives share X=64, differ in Y

    @Override
    public void runOpMode() {
        Drivetrain drive = new Drivetrain();
        drive.init(hardwareMap);
        shootersauce shooter = new shootersauce(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        // Shared Localizer: same Pinpoint config as pedro/Constants.java, Pedro-frame poses.
        Localizer localizer = new Localizer(hardwareMap);
        TARGET_VELOCITY_TICKS_PER_SEC = Range.clip(TARGET_VELOCITY_TICKS_PER_SEC,
                0, MAX_TEST_VELOCITY_TICKS_PER_SEC);
        double targetHood = Range.clip(RobotConstants.TEST_HOOD_POSITION,
                MIN_TEST_HOOD_POSITION, MAX_TEST_HOOD_POSITION);

        Gamepad current = new Gamepad();
        Gamepad previous = new Gamepad();
        Gamepad currentGamepad2 = new Gamepad();
        Gamepad previousGamepad2 = new Gamepad();
        FtcDashboard dashboard = FtcDashboard.getInstance();
        shooter.sethoodPosition(targetHood);

        telemetry.addLine("G1 Y/A: velocity +/- 25 | Square/Circle: +/- 5 ticks/s");
        telemetry.addLine("D-pad up/down: hood +/- 0.01");
        telemetry.addLine("G1 left stick: drive/strafe | right stick X: turn");
        telemetry.addLine("G1 B: stop shooter | G2 Square/Circle: relocate Pinpoint pose");
        telemetry.addLine("G2 LB/RB: intake/transfer controls");
        telemetry.update();

        // Same start pose as testingtele (Localizer.START_*, Pedro frame), assigned once.
        while (opModeInInit() && !isStopRequested()) {
            localizer.setPose(71,71,Math.toRadians(-90));
            localizer.initLoop();
            localizer.update();
            idle();
        }
        waitForStart();
        intake.flowerup();

        try {
            while (opModeIsActive()) {
                previous.copy(current);
                current.copy(gamepad1);
                previousGamepad2.copy(currentGamepad2);
                currentGamepad2.copy(gamepad2);

                // Match testingtele's field relocation presets, on gamepad 2 to
                // keep gamepad 1 Square/Circle available for fine velocity tuning.
                if (current.right_stick_button && !previous.right_stick_button) {
                    localizer.setPose(12, 106, Math.toRadians(0)); // Pedro frame
                }

                drive.Speed = gamepad1.left_stick_y;
                drive.Strafe = gamepad1.left_stick_x;
                drive.Turn = -gamepad1.right_stick_x * 0.9;
                drive.leftFrontPower = Range.clip(drive.Speed - drive.Strafe + drive.Turn, -1, 1);
                drive.rightFrontPower = Range.clip(drive.Speed + drive.Strafe - drive.Turn, -1, 1);
                drive.leftRearPower = Range.clip(drive.Speed + drive.Strafe + drive.Turn, -1, 1);
                drive.rightRearPower = Range.clip(drive.Speed - drive.Strafe - drive.Turn, -1, 1);
                drive.updateMotorPowers();

                localizer.update();
                double robotX = localizer.getPose().x();   // Pedro inches
                double robotY = localizer.getPose().y();
                double headingDegrees = Math.toDegrees(localizer.getPose().heading());
                double hpHiveDistance = Math.hypot(
                        RobotConstants.HP_HIVE_X - robotX,
                        RobotConstants.HP_HIVE_Y - robotY);
                double gardenHiveDistance = Math.hypot(
                        RobotConstants.GARDEN_HIVE_X - robotX,
                        RobotConstants.GARDEN_HIVE_Y - robotY);
                boolean gardenHiveSelected = robotY < HIVE_SELECTION_Y_IN;
                String selectedHive = gardenHiveSelected ? "Garden Hive" : "HP Hive";
                double selectedHiveDistance = gardenHiveSelected
                        ? gardenHiveDistance : hpHiveDistance;

                if (current.y && !previous.y) {
                    TARGET_VELOCITY_TICKS_PER_SEC = Range.clip(TARGET_VELOCITY_TICKS_PER_SEC + VELOCITY_STEP_TICKS_PER_SEC,
                            0, MAX_TEST_VELOCITY_TICKS_PER_SEC);
                }
                if (current.a && !previous.a) {
                    TARGET_VELOCITY_TICKS_PER_SEC = Range.clip(TARGET_VELOCITY_TICKS_PER_SEC - VELOCITY_STEP_TICKS_PER_SEC,
                            0, MAX_TEST_VELOCITY_TICKS_PER_SEC);
                }
                if (current.square && !previous.square) {
                    TARGET_VELOCITY_TICKS_PER_SEC = Range.clip(TARGET_VELOCITY_TICKS_PER_SEC + FINE_VELOCITY_STEP_TICKS_PER_SEC,
                            0, MAX_TEST_VELOCITY_TICKS_PER_SEC);
                }
                if (current.circle && !previous.circle) {
                    TARGET_VELOCITY_TICKS_PER_SEC = Range.clip(TARGET_VELOCITY_TICKS_PER_SEC - FINE_VELOCITY_STEP_TICKS_PER_SEC,
                            0, MAX_TEST_VELOCITY_TICKS_PER_SEC);
                }
                if (current.dpad_up && !previous.dpad_up) {
                    targetHood = Range.clip(targetHood + HOOD_STEP,
                            MIN_TEST_HOOD_POSITION, MAX_TEST_HOOD_POSITION);
                }
                if (current.dpad_down && !previous.dpad_down) {
                    targetHood = Range.clip(targetHood - HOOD_STEP,
                            MIN_TEST_HOOD_POSITION, MAX_TEST_HOOD_POSITION);
                }
                if (current.b && !previous.b) {
                    TARGET_VELOCITY_TICKS_PER_SEC = 0;
                }

                TARGET_VELOCITY_TICKS_PER_SEC = Range.clip(TARGET_VELOCITY_TICKS_PER_SEC,
                        0, MAX_TEST_VELOCITY_TICKS_PER_SEC);
                shooter.getTargetRPM(TARGET_VELOCITY_TICKS_PER_SEC);
                shooter.sethoodPosition(targetHood);
                if (TARGET_VELOCITY_TICKS_PER_SEC > 0) {
                    shooter.shooterspeed();
                } else {
                    shooter.stopShooter();
                }

                double measuredVelocity = shooter.getbottomshooter().getVelocity();
                TelemetryPacket graphPacket = new TelemetryPacket();
                graphPacket.put("Target velocity (ticks/s)", TARGET_VELOCITY_TICKS_PER_SEC);
                graphPacket.put("Measured velocity (ticks/s)", measuredVelocity);
                graphPacket.put("Shooter motor power", shooter.getbottomshooter().getPower());
                dashboard.sendTelemetryPacket(graphPacket);

                // Stop transfer once the top-ball sensor detects a ball.
                boolean topBallDetected = intake.topball().getState();
                if (gamepad1.left_bumper && gamepad1.right_bumper) {
                    intake.set(1, topBallDetected ? 0 : 0.65, intake.UP);
                } else if (gamepad1.left_bumper) {
                    intake.set(1, 0.65, intake.UP);
                } else if (gamepad1.right_bumper) {
                    intake.set(1, topBallDetected ? 0 : 1);
                } else {
                    intake.set(0, 0);
                }
                intake.updateBallDetectionLed();

                telemetry.addData("Controls", "Y/A: +/- %.0f | Square/Circle: +/- %.0f ticks/s | D-pad: hood +/- %.2f | B: stop",
                        VELOCITY_STEP_TICKS_PER_SEC, FINE_VELOCITY_STEP_TICKS_PER_SEC, HOOD_STEP);
                telemetry.addData("POSE:", "x %.1f, y %.1f in, heading %.1f deg",
                        robotX, robotY, headingDegrees);

                telemetry.addData("Intake / transfer", "G2 LB / RB / both");
                telemetry.addData("Top ball sensor", intake.topball().getState());
                telemetry.addData("Target velocity", "%.0f ticks/s", TARGET_VELOCITY_TICKS_PER_SEC);
                telemetry.addData("Shooter velocity", "%.0f ticks/s", measuredVelocity);
                telemetry.addData("Velocity error", "%.0f ticks/s",
                        TARGET_VELOCITY_TICKS_PER_SEC - measuredVelocity);
                telemetry.addData("backShooter motor power", "%.3f", shooter.getbottomshooter().getPower());
                telemetry.addData("frontShooter motor power", "%.3f", shooter.getfrontshooter().getPower());
                telemetry.addData("Target hood position", "%.3f", targetHood);
                telemetry.addData("Applied hood position", "%.3f", shooter.gethood().getPosition());

                telemetry.addData("Pinpoint relocation", "G1 right stick button: (12, 106, 0 deg) Pedro");
                telemetry.addData("Selected hive", "%s (y < %.2f selects Garden)",
                        selectedHive, HIVE_SELECTION_Y_IN);
                telemetry.addData("Distance to selected hive", "%.1f in", selectedHiveDistance);
                telemetry.addData("Distance to HP / Garden", "%.1f / %.1f in",
                        hpHiveDistance, gardenHiveDistance);
                telemetry.addData("Sauce PID P/I", "%.6f / %.6f", shootersauce.P, shootersauce.I);
                telemetry.addData("Sauce feedforward kV/kS", "%.6f / %.6f", shootersauce.kV,
                        shootersauce.kS);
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
