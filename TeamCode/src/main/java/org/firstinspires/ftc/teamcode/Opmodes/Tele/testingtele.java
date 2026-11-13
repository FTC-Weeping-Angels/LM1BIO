package org.firstinspires.ftc.teamcode.Opmodes.Tele;


import android.util.Pair;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Config.Subsystems.shootersauce;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;


@TeleOp(name="testing", group="Linear OpMode")
@Config
public class testingtele extends LinearOpMode {
    private static final double SHOOTER_VELOCITY_ADJUST_STEP = 25.0;
    private static final double MAX_SHOOTER_VELOCITY_TICKS_PER_SEC = 5200.0;
    private static final double SERVO_STARTUP_WAIT_MS = 250.0;
    private static final double HOOD_ADJUST_STEP = 0.01;
    private static final double HOOD_TRIGGER_THRESHOLD = 0.5;
    public static double PINPOINT_X_OFFSET_IN = 3.1;
    public static double PINPOINT_Y_OFFSET_IN = -6.9;

    private enum TurretTarget {
        HP_HIVE("HP Hive", RobotConstants.HP_HIVE_X, RobotConstants.HP_HIVE_Y),
        GARDEN_HIVE("Garden Hive", RobotConstants.GARDEN_HIVE_X, RobotConstants.GARDEN_HIVE_Y);

        final String label;
        final double x;
        final double y;

        TurretTarget(String label, double x, double y) {
            this.label = label;
            this.x = x;
            this.y = y;
        }
    }

    private GoBildaPinpointDriver pinpoint;
//    private double appliedPinpointXOffsetIn = Double.NaN;
//    private double appliedPinpointYOffsetIn = Double.NaN;
    public static GoBildaPinpointDriver.EncoderDirection yDirection, xDirection;
    public boolean pinpointReady = false;
    private Drivetrain drive;
    private Intake intake;
    private Turret turret;
    private shootersauce shooter;
    private LookUpTable shooterTable;
    private boolean shooterEnabled = true;
    private boolean previousGamepad1Cross = false;
    private double shooterTargetVelocity = 0;
    private double shooterVelocityOffset = -5;
    private double hoodOffset = -0.001;

    ElapsedTime waitTime1 = new ElapsedTime();
    ElapsedTime waitTime2 = new ElapsedTime();
    ElapsedTime looptimer = new ElapsedTime();

    double looptime = 0;
    public static double distanceINCH;

    public double xPos, yPos,meters;
    private boolean isDpadDownPressed = false, isBPressed = false, isAPressed = false, isDpadUpPressed = false, shootingMode = true, turrettrack = true, close = true, turretIncrPressed = false,shooterIncrPressed = false;
    private TurretTarget turretTarget = TurretTarget.HP_HIVE;
    private boolean turretTargetButtonPressed = false;
    private boolean previousGamepad2LeftBumper = false;
    private boolean previousGamepad2RightBumper = false;
    private boolean turretEnabled = false;
    private boolean previousGamepad1Triangle = false;
    @Override
    public void runOpMode() {

        this.drive = new Drivetrain();
        drive.init(hardwareMap);
        this.intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap, 0);
        turret.startTrack();
        shooter = new shootersauce(hardwareMap);
        shooterTable = new LookUpTable();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setOffsets(3.1,-6.9,DistanceUnit.INCH);

        Gamepad currentGamepad1 = new Gamepad();
        Gamepad currentGamepad2 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();

        Gamepad previousGamepad2 = new Gamepad();
        ElapsedTime servoStartupTimer = new ElapsedTime();
        int servoStartupPhase = 0;


        while (!opModeIsActive() && opModeInInit() ) {


            if (!pinpointReady) {
                pinpoint.resetPosAndIMU();

                pinpoint.update();
            }
            if (pinpoint.getLoopTime() > 0) {
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 15, 92.1, AngleUnit.DEGREES, -90));
                if (pinpointReady) {
                    pinpoint.update();
                }
                pinpointReady = true;
            }

            // shooter.sethoodPosition(0.5);

        }

       // intake.setdroppos(0.0);
        telemetry.addData("Status", "Ready");
        telemetry.update();


        while (opModeIsActive() && !isStopRequested()) {

            // Non-blocking startup sequence: dropdown down, nectar down, dropdown up.
            if (servoStartupPhase == 0) {
                intake.setdroppos(0.45);
                servoStartupTimer.reset();
                servoStartupPhase = 1;
            } else if (servoStartupPhase == 1
                    && servoStartupTimer.milliseconds() >= SERVO_STARTUP_WAIT_MS) {
                intake.getnectar().setPosition(0.2);
                servoStartupTimer.reset();
                servoStartupPhase = 2;
            } else if (servoStartupPhase == 2
                    && servoStartupTimer.milliseconds() >= 800) {
                intake.setdroppos(0.0);
                servoStartupPhase = 3;
            }

            looptimer.reset();
            if(currentGamepad1.square && !previousGamepad1.square){
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 63, 133,AngleUnit.RADIANS, Math.toRadians(-90)));
            }

            if(currentGamepad1.circle && !previousGamepad1.circle){
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 59.5, 8.2, AngleUnit.RADIANS, Math.toRadians(90)));
            }




            previousGamepad1.copy(currentGamepad1);
            previousGamepad2.copy(currentGamepad2);
            currentGamepad1.copy(gamepad1);
            currentGamepad2.copy(gamepad2);

            if (currentGamepad2.left_trigger >= HOOD_TRIGGER_THRESHOLD
                    && previousGamepad2.left_trigger < HOOD_TRIGGER_THRESHOLD) {
                hoodOffset = Range.clip(hoodOffset - HOOD_ADJUST_STEP, -1.0, 1.0);
            }
            if (currentGamepad2.right_trigger >= HOOD_TRIGGER_THRESHOLD
                    && previousGamepad2.right_trigger < HOOD_TRIGGER_THRESHOLD) {
                hoodOffset = Range.clip(hoodOffset + HOOD_ADJUST_STEP, -1.0, 1.0);
            }

            if (currentGamepad1.triangle && !previousGamepad1Triangle) {
                turretEnabled = !turretEnabled;
                if (turretEnabled) {
                    turret.startTrack();
                } else {
                    turret.stopTrack();
                    // setAngle adds the current offset, so cancel it to command exactly 0 degrees.
                    turret.setAngle(-turret.getOffsetDegrees());
                }
            }
            previousGamepad1Triangle = currentGamepad1.triangle;

            // Gamepad 1 cross toggles lookup-table shooter control.
            if (currentGamepad1.cross && !previousGamepad1Cross) {
                shooterEnabled = !shooterEnabled;
            }
            previousGamepad1Cross = currentGamepad1.cross;

            // Gamepad 2 bumpers adjust the turret aim offset by one degree per press.
            if (currentGamepad2.left_bumper && !previousGamepad2LeftBumper) {
                turret.addOffSetDegrees(-1.0);
            }
            if (currentGamepad2.right_bumper && !previousGamepad2RightBumper) {
                turret.addOffSetDegrees(1.0);
            }
            if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) {
                shooterVelocityOffset += SHOOTER_VELOCITY_ADJUST_STEP;
            }
            if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
                shooterVelocityOffset -= SHOOTER_VELOCITY_ADJUST_STEP;
            }
            if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) {
                intake.setnectarup();
            }
            if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
                intake.setnectardown();
            }
            previousGamepad2LeftBumper = currentGamepad2.left_bumper;
            previousGamepad2RightBumper = currentGamepad2.right_bumper;

            drive.Speed = gamepad1.left_stick_y;  // Inverted forward/backward movement
            drive.Strafe = gamepad1.left_stick_x;
            drive.Turn = -gamepad1.right_stick_x * 0.9;  // Turning speed cut by 10%

            drive.leftFrontPower = Range.clip(drive.Speed - drive.Strafe + drive.Turn, -1, 1);
            drive.rightFrontPower = Range.clip(drive.Speed + drive.Strafe - drive.Turn, -1, 1);
            drive.leftRearPower = Range.clip(drive.Speed + drive.Strafe + drive.Turn, -1, 1);
            drive.rightRearPower = Range.clip(drive.Speed - drive.Strafe - drive.Turn, -1, 1);
            drive.updateMotorPowers();
            // Right bumper always runs both motors. Right trigger stops transfer once topball is true.
            if (currentGamepad1.right_bumper) {
                intake.set(0.8, 0.75, intake.UP);
            } else if (currentGamepad1.right_trigger >= 0.5) {
                if (!intake.topball().getState()) {
                    intake.set(1, 1);

                } else {
                    intake.set(1, 0);


                }
            } else if (currentGamepad1.left_trigger >= 0.5) {
                intake.set(-1, -1, intake.UP);
            } else {
                intake.set(0, 0);
            }

            intake.updateBallDetectionLed();


            if (currentGamepad1.dpad_left) {
                intake.setblockpos(intake.getstopper().getPosition()+0.005);
            }
            if (currentGamepad1.dpad_right) {
                intake.setblockpos(intake.getstopper().getPosition()-0.005);
            }
            if (currentGamepad1.dpad_up) {
                intake.setdroppos(0.0);
            }
            if (currentGamepad1.dpad_down) {
                intake.setdroppos(0.915);
            }


            telemetry.addData("pose x", xPos);
            telemetry.addData("pose y", yPos);
            telemetry.addData("Pinpoint X/Y offsets (in)", "%.4f / %.4f",
                    PINPOINT_X_OFFSET_IN, PINPOINT_Y_OFFSET_IN);
            telemetry.addData("droppos", intake.getDropdown().getPosition());
            telemetry.addData("topball raw state", intake.topball().getState());
            telemetry.addData("stopperpos", intake.getstopper().getPosition());
            telemetry.addData("nectar position (G2 left/right)", intake.getNectarPosition());
            telemetry.addData("startup servo sequence phase", servoStartupPhase);


            double heading = pinpoint.getHeading(AngleUnit.RADIANS);
            double angularVelocity = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            xPos = pinpoint.getPosX(DistanceUnit.INCH);
            yPos = pinpoint.getPosY(DistanceUnit.INCH);
            double dashboardX = xPos - 72.0;
            double dashboardY = yPos - 72.0;
            TelemetryPacket dashboardPacket = new TelemetryPacket();
            dashboardPacket.put("Pinpoint X (in)", xPos);
            dashboardPacket.put("Pinpoint Y (in)", yPos);
            dashboardPacket.put("Pinpoint heading (deg)", Math.toDegrees(heading));
            dashboardPacket.fieldOverlay()
                    .setStroke("#00A6FF")
                    .setStrokeWidth(2)
                    .strokeCircle(dashboardX, dashboardY, 6)
                    .strokeLine(dashboardX, dashboardY,
                            dashboardX + 8 * Math.cos(heading),
                            dashboardY + 8 * Math.sin(heading))
                    .setStroke("#FF5555")
                    .strokeCircle(RobotConstants.HP_HIVE_X - 72.0,
                            RobotConstants.HP_HIVE_Y - 72.0, 3)
                    .setStroke("#55FF55")
                    .strokeCircle(RobotConstants.GARDEN_HIVE_X - 72.0,
                            RobotConstants.GARDEN_HIVE_Y - 72.0, 3);
            dashboard.sendTelemetryPacket(dashboardPacket);

            if (yPos < 70.75) {
                turretTarget = TurretTarget.GARDEN_HIVE;
            } else {
                turretTarget = TurretTarget.HP_HIVE;
            }
            if (!turretEnabled) {
                turret.setManualTargetAngle(Turret.MANUAL_TARGET_ANGLE_DEG);
            }
            turret.update(turretTarget.x - xPos, turretTarget.y - yPos, heading, angularVelocity);

            distanceINCH = Math.hypot(turretTarget.x - xPos, turretTarget.y - yPos);
            double lookupHoodPosition = shooterTable.getHood(distanceINCH);
            double appliedHoodPosition = Range.clip(lookupHoodPosition + hoodOffset, 0.0, 1.0);
            shooter.sethoodPosition(appliedHoodPosition);

            if (shooterEnabled) {
                double lookupVelocity = shooterTable.getRPM(distanceINCH);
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
            // Telemetry
            telemetry.addData("loop time (ms)", looptime);
            telemetry.addData("pose x", xPos);
            telemetry.addData("pose y", yPos);
            telemetry.addData("heading", Math.toDegrees(heading));
            telemetry.addData("turret", turretEnabled ? "ON" : "OFF (target 0 deg)");
            telemetry.addData("elcvolts", turret.volts());
            telemetry.addData("rawencoderdegrees: ", turret.readRawEncoderDeg());



            if (!turretEnabled) {
                telemetry.addData("manual turret angle (deg)", Turret.MANUAL_TARGET_ANGLE_DEG);
            }
            telemetry.addData("turret target (y < 70.75 selects Garden Hive)", turretTarget.label);
            telemetry.addData("turret encoder (deg)", turret.getCurrentAngle());
            telemetry.addData("turret target angle (deg)", turret.getTargetAngle());
            telemetry.addData("turret offset (deg)", turret.getOffsetDegrees());
            telemetry.addData("turret PID error (deg)", turret.dbg_pidError);
            telemetry.addData("turret PID output", turret.dbg_pidOutput);
            telemetry.addData("turret commanded power", turret.dbg_commandedPower);
            telemetry.addData("turret PID P/I/D/F", "%.4f / %.4f / %.4f / %.4f",
                    RobotConstants.TURRET_P, RobotConstants.TURRET_I,
                    RobotConstants.TURRET_D, RobotConstants.TURRET_F);
            telemetry.addData("distance from goal (in)", distanceINCH);
            telemetry.addData("shooter (gamepad 1 cross)", shooterEnabled ? "ON" : "OFF");
            telemetry.addData("lookup shooter velocity target", shooterTable.getRPM(distanceINCH));
            telemetry.addData("shooter velocity offset (G2 dpad up/down)",
                    "%+.0f ticks/s", shooterVelocityOffset);
            telemetry.addData("adjusted shooter velocity target", shooterTargetVelocity);
            telemetry.addData("hood controls", "G2 LT: -%.2f / RT: +%.2f per press",
                    HOOD_ADJUST_STEP, HOOD_ADJUST_STEP);
            telemetry.addData("lookup hood position", lookupHoodPosition);
            telemetry.addData("hood trim", "%+.3f", hoodOffset);
            telemetry.addData("applied hood position", "%.3f", appliedHoodPosition);
            telemetry.addData("measured shooter velocity", shooter.getbottomshooter().getVelocity());
            telemetry.addData("shooter PID P/I, kV/kS", "%.5f / %.5f, %.6f / %.5f",
                    shootersauce.P, shootersauce.I, shootersauce.kV, shootersauce.kS);
            telemetry.update();
            pinpoint.update();

            looptime = looptimer.milliseconds();

        }
        shooter.stopShooter();
    }


}
