package org.firstinspires.ftc.teamcode.Opmodes.Tele;


import android.util.Pair;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;


@TeleOp(name="testing", group="Linear OpMode")
public class testingtele extends LinearOpMode {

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
    public static GoBildaPinpointDriver.EncoderDirection yDirection, xDirection;
    public boolean pinpointReady = false;
    private Drivetrain drive;
    private Intake intake;
    private Turret turret;
    private Shooter shooter;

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
    private boolean turretEnabled = true;
    private boolean previousGamepad1Triangle = false;
    @Override
    public void runOpMode() {

        this.drive = new Drivetrain();
        drive.init(hardwareMap);
        this.intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap, 0);
        turret.startTrack();
//        this.shooter = new Shooter(hardwareMap);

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

            // Manual target toggle is kept here for later use; automatic x-based selection is active.
            // if (currentGamepad1.cross && !turretTargetButtonPressed) {
            //     turretTarget = turretTarget == TurretTarget.HP_HIVE
            //             ? TurretTarget.GARDEN_HIVE : TurretTarget.HP_HIVE;
            //     turretTargetButtonPressed = true;
            // } else if (!currentGamepad1.cross) {
            //     turretTargetButtonPressed = false;
            // }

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
            /*
             * Below is the current intake code, all are labeled, there are 2 current set functions
             * intake.set(power) which controls motor power and
             * intake.set(power,pos) which controls motor power and the transfer servo position
             */
            if (currentGamepad1.right_trigger >= 0.5) {
                //Intaking 3 balls
                intake.set(1);

            }else if(currentGamepad1.right_bumper){
                //Transfer

                if(close) {
                    intake.set(1, intake.UP);
                } else{
                    intake.set(0.85, intake.UP);
                }

            } else if (currentGamepad1.left_trigger >= 0.5) {
                //Outtake
                intake.set(-1);

            } else{
                intake.set(0);
            }


            if (currentGamepad1.dpad_left) {
                intake.setblockpos(intake.getDropdown().getPosition()+0.005);
            }
            if (currentGamepad1.dpad_right) {
                intake.setblockpos(intake.getDropdown().getPosition()-0.005);
            }
            if (currentGamepad1.dpad_up) {
                intake.setdroppos(0.0);
            }
            if (currentGamepad1.dpad_down) {
                intake.setdroppos(0.9);
            }


            telemetry.addData("pose x", xPos);
            telemetry.addData("pose y", yPos);
            telemetry.addData("droppos", intake.getDropdown().getPosition());
            telemetry.addData("stopperpos", intake.getstopper().getPosition());


            double heading = pinpoint.getHeading(AngleUnit.RADIANS);
            xPos = pinpoint.getPosX(DistanceUnit.INCH);
            yPos = pinpoint.getPosY(DistanceUnit.INCH);
            if (yPos < 70.75) {
                turretTarget = TurretTarget.GARDEN_HIVE;
            } else {
                turretTarget = TurretTarget.HP_HIVE;
            }
            if (!turretEnabled) {
                turret.setManualTargetAngle(Turret.MANUAL_TARGET_ANGLE_DEG);
            }
            turret.update(turretTarget.x - xPos, turretTarget.y - yPos, heading);
            // Telemetry
            telemetry.addData("loop time (ms)", looptime);
            telemetry.addData("pose x", xPos);
            telemetry.addData("pose y", yPos);
            telemetry.addData("heading", Math.toDegrees(heading));
            telemetry.addData("turret", turretEnabled ? "ON" : "OFF (target 0 deg)");
            if (!turretEnabled) {
                telemetry.addData("manual turret angle (deg)", Turret.MANUAL_TARGET_ANGLE_DEG);
            }
            telemetry.addData("turret target (x > 60 selects Garden Hive)", turretTarget.label);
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


            pinpoint.update();

            looptime = looptimer.milliseconds();

        }
    }
}
