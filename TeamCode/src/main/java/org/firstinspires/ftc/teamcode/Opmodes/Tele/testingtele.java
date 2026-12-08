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
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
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
    private static final double TURRET_AIM_OFFSET_STEP_DEG = 1.0;
    private static final double INTAKE_BURST_DURATION_SECONDS = 1.1;
    private static final double NECTAR_DROPDOWN_DELAY_MS = 300.0;

    private static final double HIVE_SELECTION_Y_IN = 70.75; // matches ShooterTuningTeleOp
    private static final double DASHBOARD_CENTER_IN = 70.75; // Pedro -> Dashboard display offset
    private Localizer localizer;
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
    private double shooterVelocityOffset = 0;
    private double hoodOffset = -0.001;

    ElapsedTime waitTime1 = new ElapsedTime();
    ElapsedTime waitTime2 = new ElapsedTime();
    ElapsedTime looptimer = new ElapsedTime();

    double looptime = 0;
    public static double distanceINCH;

    public double xPos, yPos,meters;
    private boolean isDpadDownPressed = false, isBPressed = false, isAPressed = false, isDpadUpPressed = false, shootingMode = true, turrettrack = true, close = true, turretIncrPressed = false,shooterIncrPressed = false;
    private boolean turretTargetButtonPressed = false;
    private boolean previousGamepad2LeftBumper = false;
    private boolean previousGamepad2RightBumper = false;
    private boolean turretEnabled = false;
    private boolean previousGamepad1Triangle = false;
    private final ElapsedTime intakeBurstTimer = new ElapsedTime();
    private boolean intakeBurstActive = false;
    private final ElapsedTime nectarDropdownTimer = new ElapsedTime();
    private int nectarDropdownPhase = 0;
    private final ElapsedTime gamepad2IntakeTimer = new ElapsedTime();
    private int gamepad2IntakePhase = 0;
    @Override
    public void runOpMode() {

        this.drive = new Drivetrain();
        drive.init(hardwareMap);
        this.intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap, true);
        turret.setMode(Turret.Mode.fixed);
        turret.setTargetDegrees(Turret.MANUAL_TARGET_ANGLE_DEG);
        shooter = new shootersauce(hardwareMap);
        shooterTable = new LookUpTable();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        localizer = new Localizer(hardwareMap);

        Gamepad currentGamepad1 = new Gamepad();
        Gamepad currentGamepad2 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();

        Gamepad previousGamepad2 = new Gamepad();
        ElapsedTime servoStartupTimer = new ElapsedTime();
        int servoStartupPhase = 0;
        ElapsedTime flowerNectarTimer = new ElapsedTime();
        int flowerNectarPhase = 0;


        while (!opModeIsActive() && opModeInInit() ) {


            localizer.initLoop();

            // shooter.sethoodPosition(0.5);

        }

        // intake.setdroppos(0.0);
        telemetry.addData("Status", "Ready");
        telemetry.update();


        while (opModeIsActive() && !isStopRequested()) {

            // Non-blocking startup sequence: dropdown down, nectar down, dropdown up.
            if (servoStartupPhase == 0) {
                intake.setdroppos(0.99);
                servoStartupTimer.reset();
                servoStartupPhase = 1;
            } else if (servoStartupPhase == 1
                    && servoStartupTimer.milliseconds() >= SERVO_STARTUP_WAIT_MS) {
                intake.getnectar().setPosition(0.345);
                servoStartupTimer.reset();
                servoStartupPhase = 2;
            } else if (servoStartupPhase == 2
                    && servoStartupTimer.milliseconds() >= 800) {
                intake.setdroppos(0.7);
                servoStartupPhase = 3;
            }

            looptimer.reset();


            if(currentGamepad1.square && !previousGamepad1.square){
                localizer.setPose(38, 72, Math.toRadians(0));
            }

            //gamepad2

            if(currentGamepad2.circle && !previousGamepad2.circle){ //gardencorner
                localizer.setPose(113, 72, Math.toRadians(180));
            }

            if(currentGamepad2.square && !previousGamepad2.square){ //hpcorner
                localizer.setPose(113, 72, Math.toRadians(180));
            }




            previousGamepad1.copy(currentGamepad1);
            previousGamepad2.copy(currentGamepad2);
            currentGamepad1.copy(gamepad1);
            currentGamepad2.copy(gamepad2);

            if (currentGamepad1.right_bumper && !previousGamepad1.right_bumper) {
                intakeBurstTimer.reset();
                intakeBurstActive = true;
            }

            if (currentGamepad1.dpad_down && !previousGamepad1.dpad_down) {
                intake.setdroppos(0.99);
                nectarDropdownTimer.reset();
                nectarDropdownPhase = 1;
            } else if (currentGamepad1.dpad_up && !previousGamepad1.dpad_up) {
                intake.setnectardown();
                nectarDropdownTimer.reset();
                nectarDropdownPhase = 2;
            }

            if (nectarDropdownPhase != 0
                    && nectarDropdownTimer.milliseconds() >= NECTAR_DROPDOWN_DELAY_MS) {
                if (nectarDropdownPhase == 1) {
                    intake.setnectarup();
                } else {
                    intake.setdroppos(0.7);
                }
                nectarDropdownPhase = 0;
            }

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
                    turret.setMode(Turret.Mode.odo);
                } else {
                    turret.setMode(Turret.Mode.fixed);
                    turret.setTargetDegrees(0);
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
                turret.adjustAimOffsetDeg(-TURRET_AIM_OFFSET_STEP_DEG);
            }
            if (currentGamepad2.right_bumper && !previousGamepad2RightBumper) {
                turret.adjustAimOffsetDeg(TURRET_AIM_OFFSET_STEP_DEG);
            }
            if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) {
                shooterVelocityOffset += SHOOTER_VELOCITY_ADJUST_STEP;
            }
            if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
                shooterVelocityOffset -= SHOOTER_VELOCITY_ADJUST_STEP;
            }
            if (currentGamepad2.dpad_left && !previousGamepad2.dpad_left) {
                intake.setdroppos(0.99);
                gamepad2IntakeTimer.reset();
                gamepad2IntakePhase = 1;
            }
            if (currentGamepad2.dpad_right && !previousGamepad2.dpad_right) {
                intake.setdroppos(0.99);
                gamepad2IntakeTimer.reset();
                gamepad2IntakePhase = 2;
            }
            if ((gamepad2IntakePhase == 1 || gamepad2IntakePhase == 2)
                    && gamepad2IntakeTimer.milliseconds() >= NECTAR_DROPDOWN_DELAY_MS) {
                if (gamepad2IntakePhase == 1) {
                    intake.setnectardown();
                    gamepad2IntakePhase = 0;
                } else {
                    intake.setnectarup();
                    gamepad2IntakeTimer.reset();
                    gamepad2IntakePhase = 3;
                }
            } else if (gamepad2IntakePhase == 3
                    && gamepad2IntakeTimer.milliseconds() >= NECTAR_DROPDOWN_DELAY_MS) {
                    intake.setdroppos(0.7);
                gamepad2IntakePhase = 0;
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
            if (intakeBurstActive && intakeBurstTimer.seconds() >= INTAKE_BURST_DURATION_SECONDS) {
                intakeBurstActive = false;
            }
            // Pause only the timed right-bumper burst while the turret crosses its wrap boundary.
            if (intakeBurstActive && !turret.isWrapping()) {
                intake.set(1, 0.71, intake.UP);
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
            telemetry.addData("droppos", intake.getDropdown().getPosition());
            telemetry.addData("topball raw state", intake.topball().getState());
            telemetry.addData("stopperpos", intake.getstopper().getPosition());

            double heading = localizer.getHeading();
            double angularVelocity = localizer.getAngularVelocity();
            xPos = localizer.getX();
            yPos = localizer.getY();
            // Dashboard display only: translate Pedro (origin bottom-left) to Dashboard's field-centered
            // origin. Axes already agree (+X right, +Y up), so no rotation. Localization stays in Pedro.


            // Pedro field centerline: hives share X=64; Garden (y=59) below, HP (y=83) above.
            boolean targetingHpHive = yPos >= HIVE_SELECTION_Y_IN;
            turret.setTargetingHpHive(targetingHpHive);
            turret.setPose(new Pair<>(xPos, yPos), Math.toDegrees(heading));
            if (!turretEnabled) {
                turret.setTargetDegrees(Turret.MANUAL_TARGET_ANGLE_DEG);
            }
            turret.update();


            distanceINCH = turret.distanceToGoal(xPos, yPos);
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
            telemetry.addData("X:", xPos);
            telemetry.addData("Y:", yPos);
            telemetry.addData("Heading:", heading);
            telemetry.addData("loop time (ms)", looptime);
            telemetry.addData("turret", turretEnabled ? "ON" : "OFF (target 0 deg)");
            if (!turretEnabled) {
                telemetry.addData("manual turret angle (deg)", Turret.MANUAL_TARGET_ANGLE_DEG);
            }
            telemetry.addData("turret target (y < 70.75 selects Garden Hive)", turret.getTargetName());
            telemetry.addData("turret target angle (deg)", turret.getTargetAngle());
            telemetry.addData("turret calculated position angle (deg)",
                    turret.getCalculatedAngleByPosition());
            telemetry.addData("turret servo position", turret.getServoPosition());
            telemetry.addData("turret aim offset (G2 bumpers)", "%.1f deg",
                    turret.getAimOffsetDeg());
            telemetry.addData("distance from goal (in)", distanceINCH);
            telemetry.addData("shooter (gamepad 1 cross)", shooterEnabled ? "ON" : "OFF");
            telemetry.addData("lookup shooter velocity target", shooterTable.getRPM(distanceINCH));
            telemetry.addData("shooter velocity offset (G2 dpad up/down)",
                    "%+.0f ticks/s", shooterVelocityOffset);
            telemetry.addData("adjusted shooter velocity target", shooterTargetVelocity);
            telemetry.addData("applied hood position", "%.3f", appliedHoodPosition);
            telemetry.addData("measured shooter velocity", shooter.getbottomshooter().getVelocity());
            telemetry.addData("shooter PID P/I, kV/kS", "%.5f / %.5f, %.6f / %.5f",
                    shootersauce.P, shootersauce.I, shootersauce.kV, shootersauce.kS);
            telemetry.update();
            localizer.update();

            looptime = looptimer.milliseconds();

        }
        shooter.stopShooter();
    }


}
