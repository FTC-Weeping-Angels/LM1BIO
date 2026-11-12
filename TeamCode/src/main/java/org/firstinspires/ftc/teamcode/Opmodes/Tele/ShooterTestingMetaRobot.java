package org.firstinspires.ftc.teamcode.Opmodes.Tele;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.Config.MetaRobot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;

import java.util.List;

/** Tunes the Shooter PID used by MetaRobot, separately from the shootersauce test OpMode. */
@TeleOp(name = "Shooter Testing (MetaRobot PID)", group = "Testing")
public class ShooterTestingMetaRobot extends LinearOpMode {
    private static final double RPM_STEP = 25.0;
    private static final double HOOD_STEP = 0.01;
    private static final double MAX_TEST_RPM = 5200.0;
    private static final double MIN_HOOD_POSITION = 0.54;
    private static final double MAX_HOOD_POSITION = 0.99;

    @Override
    public void runOpMode() {
        MetaRobot robot = new MetaRobot(hardwareMap, Alliance.BLUE, new Pose(0, 0, 0));
        Shooter shooter = robot.shooter;
        Intake intake = new Intake(hardwareMap);
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        FtcDashboard dashboard = FtcDashboard.getInstance();

        double targetRPM = Range.clip(RobotConstants.TEST_SHOOTER_RPM, 0, MAX_TEST_RPM);
        double targetHood = Range.clip(RobotConstants.TEST_HOOD_POSITION,
                MIN_HOOD_POSITION, MAX_HOOD_POSITION);
        Gamepad current = new Gamepad();
        Gamepad previous = new Gamepad();

        shooter.setHood(targetHood - RobotConstants.OFFSET_HOOD);

        waitForStart();

        try {
            while (opModeIsActive()) {
                robot.clearCache();
                previous.copy(current);
                current.copy(gamepad1);

                if (current.y && !previous.y) {
                    targetRPM = Range.clip(targetRPM + RPM_STEP, 0, MAX_TEST_RPM);
                }
                if (current.a && !previous.a) {
                    targetRPM = Range.clip(targetRPM - RPM_STEP, 0, MAX_TEST_RPM);
                }
                if (current.dpad_up && !previous.dpad_up) {
                    targetHood = Range.clip(targetHood + HOOD_STEP,
                            MIN_HOOD_POSITION, MAX_HOOD_POSITION);
                }
                if (current.dpad_down && !previous.dpad_down) {
                    targetHood = Range.clip(targetHood - HOOD_STEP,
                            MIN_HOOD_POSITION, MAX_HOOD_POSITION);
                }
                if (current.b && !previous.b) {
                    targetRPM = 0;
                }

                // Compensate Shooter.setRPM() offsets so targetRPM remains the requested effective RPM.
                double speedScale = RobotConstants.SPEED_SCALE;
                double rpmInput = Math.abs(speedScale) > 1e-6
                        ? targetRPM / speedScale - RobotConstants.OFFSET_RPM : 0;
                shooter.setRPM(rpmInput);
                shooter.setHood(targetHood - RobotConstants.OFFSET_HOOD);

                if (gamepad1.left_bumper && gamepad1.right_bumper) {
                    intake.set(1, 1, intake.UP);
                } else if (gamepad1.left_bumper) {
                    intake.set(0.75, 0.75);
                } else if (gamepad1.right_bumper) {
                    intake.set(1, 1, intake.UP);
                } else {
                    intake.set(0, 0);
                }
                intake.updateBallDetectionLed();

                double voltage = 12.0;
                if (!hubs.isEmpty()) {
                    voltage = hubs.get(0).getInputVoltage(VoltageUnit.VOLTS);
                }

                // Run only MetaRobot's Shooter PID here; MetaRobot.update() would also update the turret.
                shooter.update(0, voltage);
                double measuredRPM = shooter.getCurrentRPM();
                double motorPower = shooter.getMotorPower();

                TelemetryPacket packet = new TelemetryPacket();
                packet.put("Target RPM", targetRPM);
                packet.put("Measured RPM", measuredRPM);
                packet.put("Shooter motor power", motorPower);
                dashboard.sendTelemetryPacket(packet);

                telemetry.addData("Target RPM", "%.0f", targetRPM);
                telemetry.addData("Measured RPM", "%.0f", measuredRPM);
                telemetry.addData("RPM error", "%.0f", targetRPM - measuredRPM);
                telemetry.addData("Motor power", "%.3f", motorPower);
                telemetry.addData("Target hood", "%.3f", targetHood);
                telemetry.addData("Applied hood", "%.3f", shooter.getHoodPosition());
                telemetry.addData("Voltage", "%.2f V", voltage);
                telemetry.addData("Shooter PID P/I/D/F", "%.5f / %.5f / %.5f / %.5f",
                        RobotConstants.SHOOTER_P, RobotConstants.SHOOTER_I,
                        RobotConstants.SHOOTER_D, RobotConstants.SHOOTER_F);
                telemetry.addData("Intake / transfer", "G1 LB / RB / both");
                telemetry.addData("Top ball sensor", intake.topball().getState());
                telemetry.update();
            }
        } finally {
            shooter.stop();
            intake.set(0, 0);
        }
    }
}
