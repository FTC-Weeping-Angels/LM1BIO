package org.firstinspires.ftc.teamcode.Opmodes.Tele;


import android.util.Pair;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Config.MetaRobot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import com.pedropathing.math.Pose;

@Disabled
@TeleOp(name="testing SOTM", group="Linear OpMode")
public class testingSOTM extends LinearOpMode {

    private GoBildaPinpointDriver pinpoint;
    public static GoBildaPinpointDriver.EncoderDirection yDirection, xDirection;
    public boolean pinpointReady = false;
    private MetaRobot metaRobot;
    private Drivetrain drive;
    private Intake intake;
    private Turret turret;
    private Shooter shooter;
    private boolean shooterEnabled = false;
    private boolean previousGamepad2Y = false;

    ElapsedTime waitTime1 = new ElapsedTime();
    ElapsedTime waitTime2 = new ElapsedTime();
    ElapsedTime looptimer = new ElapsedTime();

    double looptime = 0;
    public static double distanceINCH;

    public double xPos, yPos,meters;
    private boolean isDpadDownPressed = false, isBPressed = false, isAPressed = false, isDpadUpPressed = false, shootingMode = true, turrettrack = true, close = true, turretIncrPressed = false,shooterIncrPressed = false;
    private boolean previousGamepad2LeftBumper = false;
    private boolean previousGamepad2RightBumper = false;
    private boolean turretEnabled = true;
    private boolean previousGamepad1Triangle = false;
    private boolean sotmEnabled = false;
    private boolean previousGamepad2B = false;
    private double velocityXInPerSec = 0;
    private double velocityYInPerSec = 0;
    private double predictedRobotX = 0;
    private double predictedRobotY = 0;
    private double predictedDx = 0;
    private double predictedDy = 0;
    private double appliedFlightTimeSec = 0;
    @Override
    public void runOpMode() {

        Pose startPose = new Pose(71, 38, Math.toRadians(91));
        metaRobot = new MetaRobot(hardwareMap, Alliance.BLUE, startPose);
        drive = metaRobot.drivetrain;
        this.intake = new Intake(hardwareMap);
        turret = metaRobot.turret;
        turret.startTrack();
        shooter = metaRobot.shooter;

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setOffsets(3.1206007829801305, -5.435134407103531, DistanceUnit.INCH);

        Gamepad currentGamepad1 = new Gamepad();
        Gamepad currentGamepad2 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();

        Gamepad previousGamepad2 = new Gamepad();


        while (!opModeIsActive() && opModeInInit() ) {

            if (!pinpointReady) {
                pinpoint.resetPosAndIMU();

                pinpoint.update();
            }
            if (pinpoint.getLoopTime() > 0) {
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 71, 38, AngleUnit.DEGREES, 91));
                if (pinpointReady) {
                    pinpoint.update();
                }
                pinpointReady = true;
            }

            // shooter.sethoodPosition(0.5);

        }


        telemetry.addData("Status", "Ready");
        telemetry.update();

        while (opModeIsActive() && !isStopRequested()) {

            looptimer.reset();
            metaRobot.clearCache();
            if(currentGamepad1.square && !previousGamepad1.square){
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 134, 12, AngleUnit.RADIANS, Math.toRadians(0)));
            }

            if(currentGamepad1.circle && !previousGamepad1.circle){
                pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 12, 106, AngleUnit.RADIANS, Math.toRadians(0)));
            }




            previousGamepad1.copy(currentGamepad1);
            previousGamepad2.copy(currentGamepad2);
            currentGamepad1.copy(gamepad1);
            currentGamepad2.copy(gamepad2);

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

            // Gamepad 2 B toggles translational shooting-on-the-move prediction.
            if (currentGamepad2.b && !previousGamepad2B) {
                sotmEnabled = !sotmEnabled;
                if (sotmEnabled) {
                    metaRobot.sotmOn();
                } else {
                    metaRobot.sotmOff();
                }
            }
            previousGamepad2B = currentGamepad2.b;

            // Gamepad 2 Y enables/disables distance-based shooter RPM and hood control.
            if (currentGamepad2.y && !previousGamepad2Y) {
                shooterEnabled = !shooterEnabled;
                if (shooterEnabled) {
                    shooter.startTrack();
                } else {
                    shooter.stopTrack();
                }
            }
            previousGamepad2Y = currentGamepad2.y;

            // Gamepad 2 bumpers adjust the turret aim offset by one degree per press.
            if (currentGamepad2.left_bumper && !previousGamepad2LeftBumper) {
                turret.addOffSetDegrees(-1.0);
            }
            if (currentGamepad2.right_bumper && !previousGamepad2RightBumper) {
                turret.addOffSetDegrees(1.0);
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
                intake.set(1, 1, intake.UP);
            } else if (currentGamepad1.right_trigger >= 0.5) {
                if (!intake.topball().getState()) {
                    intake.set(1, 1);

                } else {
                    intake.set(1, 0);


                }
            } else if (currentGamepad1.left_trigger >= 0.5) {
                intake.set(-1, -1);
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
            telemetry.addData("droppos", intake.getDropdown().getPosition());
            telemetry.addData("topball raw state", intake.topball().getState());
            telemetry.addData("stopperpos", intake.getstopper().getPosition());


            // Refresh Pinpoint, then pass its pose into MetaRobot for turret, shooter, and SOTM updates.
            pinpoint.update();
            double heading = pinpoint.getHeading(AngleUnit.RADIANS);
            double angularVelocity = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            xPos = pinpoint.getPosX(DistanceUnit.INCH);
            yPos = pinpoint.getPosY(DistanceUnit.INCH);
            velocityXInPerSec = pinpoint.getVelX(DistanceUnit.INCH);
            velocityYInPerSec = pinpoint.getVelY(DistanceUnit.INCH);
            metaRobot.setTargetGardenHive(yPos < 70.75);
            if (!turretEnabled) {
                turret.setManualTargetAngle(Turret.MANUAL_TARGET_ANGLE_DEG);
            }
            metaRobot.update(new Pose(xPos, yPos, heading));

            appliedFlightTimeSec = metaRobot.getAppliedFlightTimeSec();
            distanceINCH = metaRobot.getDistanceToGoal();
            Pose compensatedTarget = metaRobot.getTrackPose();
            predictedRobotX = xPos + velocityXInPerSec * appliedFlightTimeSec;
            predictedRobotY = yPos + velocityYInPerSec * appliedFlightTimeSec;
            predictedDx = compensatedTarget.x() - xPos;
            predictedDy = compensatedTarget.y() - yPos;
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
            telemetry.addData("turret target", metaRobot.getTargetName());
            telemetry.addData("SOTM (gamepad 2 B)", sotmEnabled ? "ON" : "OFF");
            telemetry.addData("SOTM flight time applied (s)", appliedFlightTimeSec);
            telemetry.addData("shooter (gamepad 2 Y)", shooterEnabled ? "ON" : "OFF");
            telemetry.addData("predicted shot distance (in)", distanceINCH);
            telemetry.addData("lookup RPM target", metaRobot.storage.getRPM(distanceINCH));
            telemetry.addData("measured shooter RPM", shooter.getCurrentRPM());
            telemetry.addData("hood position", shooter.getHoodPosition());
            telemetry.addData("robot velocity X/Y (in/s)", "%.2f / %.2f", velocityXInPerSec, velocityYInPerSec);
            telemetry.addData("current robot X/Y (in)", "%.2f / %.2f", xPos, yPos);
            telemetry.addData("predicted robot X/Y (in)", "%.2f / %.2f", predictedRobotX, predictedRobotY);
            telemetry.addData("aim delta X/Y (in)", "%.2f / %.2f", predictedDx, predictedDy);
            telemetry.addData("turret angular lead (s)", RobotConstants.TURRET_ANG_VEL_LEAD_SEC);
            telemetry.addData("turret encoder (deg)", turret.getCurrentAngle());
            telemetry.addData("turret target angle (deg)", turret.getTargetAngle());
            telemetry.addData("turret offset (deg)", turret.getOffsetDegrees());
            telemetry.addData("turret PID error (deg)", turret.dbg_pidError);
            telemetry.addData("turret PID output", turret.dbg_pidOutput);
            telemetry.addData("turret commanded power", turret.dbg_commandedPower);
            telemetry.addData("turret PID P/I/D/F", "%.4f / %.4f / %.4f / %.4f",
                    RobotConstants.TURRET_P, RobotConstants.TURRET_I,
                    RobotConstants.TURRET_D, RobotConstants.TURRET_F);
            telemetry.addData("distance from goal", distanceINCH);
            telemetry.update();


            looptime = looptimer.milliseconds();

        }
        shooter.stop();
    }
}
