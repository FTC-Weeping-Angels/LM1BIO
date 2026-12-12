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
import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Config.Subsystems.shootersauce;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.FieldTags;
import org.firstinspires.ftc.teamcode.Util.RayCasting;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;


@TeleOp(name="LM2 TELEOP", group="Linear OpMode")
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

    private static final double DASHBOARD_CENTER_IN = 70.75; // Pedro -> Dashboard display offset
    private Localizer localizer;
    private RayCasting rayCast;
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
        turret.setMode(Turret.Mode.odo);
        turret.setTargetDegrees(Turret.MANUAL_TARGET_ANGLE_DEG);
        shooter = new shootersauce(hardwareMap);
        shooterTable = new LookUpTable();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        localizer = new Localizer(hardwareMap);
        rayCast = Robot.createFieldHalves();
        // Start TeleOp from the auto's last pose: Pinpoint keeps counting through the end-of-auto
        // glide and across the OpMode switch, and its pose is already in Pedro coordinates (Pedro
        // writes Pinpoint directly), so adopt it instead of resetting to Localizer.START_*.
        localizer.setStartFromPinpoint(true);

        Gamepad currentGamepad1 = new Gamepad();
        Gamepad currentGamepad2 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();

        Gamepad previousGamepad2 = new Gamepad();


        while (!opModeIsActive() && opModeInInit() ) {


            localizer.initLoop();
            if (localizer.pinpointReady) {
                telemetry.addData("Start pose (Pinpoint) x, y, deg", "%.2f, %.2f, %.1f",
                        localizer.getX(), localizer.getY(), Math.toDegrees(localizer.getHeading()));
            }
            telemetry.update();

            // shooter.sethoodPosition(0.5);

        }

        // intake.setdroppos(0.0);
        telemetry.addData("Status", "Ready");
        telemetry.update();

        intake.setnectardown();
        nectarDropdownTimer.reset();
        nectarDropdownPhase = 2;

        while (opModeIsActive() && !isStopRequested()) {

            looptimer.reset();


            if(currentGamepad1.square && !previousGamepad1.square){
                localizer.setPose(38, 72, Math.toRadians(0));
            }

            //gamepad2

            if(currentGamepad2.circle && !previousGamepad2.circle){ //gardencorner
                localizer.setPose(7.7, 8.8, Math.toRadians(0));
            }

            if(currentGamepad2.square && !previousGamepad2.square){ //hpcorner
                localizer.setPose(10, 134.5, Math.toRadians(0));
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

            // Gamepad 1 START: nectar blocker down, then flower up 300 ms later.
            if (currentGamepad1.start && !previousGamepad1.start) {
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
            if (currentGamepad2.triangle && !previousGamepad2.triangle) {
                shooterVelocityOffset += SHOOTER_VELOCITY_ADJUST_STEP;
            }
            if (currentGamepad2.cross && !previousGamepad2.cross) {
                shooterVelocityOffset -= SHOOTER_VELOCITY_ADJUST_STEP;
            }
            if (currentGamepad2.dpad_up && !previousGamepad2.dpad_up) {
                intake.setnectardown();
                nectarDropdownTimer.reset();
                nectarDropdownPhase = 2;
            }
            if (currentGamepad2.dpad_down && !previousGamepad2.dpad_down) {
                intake.setdroppos(0.99);
                nectarDropdownTimer.reset();
                nectarDropdownPhase = 1;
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
                // Burst is over: the four balls should be out, so buzz both controllers.
                gamepad1.rumble(BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_MS);
                gamepad2.rumble(BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_POWER, BURST_END_RUMBLE_MS);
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
            } else if (currentGamepad1.left_bumper) {
                intake.set(0, .8, intake.UP);
            }else {
                intake.set(0, 0);
            }


            intake.updateBallDetectionLed();


            if (currentGamepad1.dpad_left) {
                intake.setblockpos(intake.getstopper().getPosition()+0.005);
            }
            if (currentGamepad1.dpad_right) {
                intake.setblockpos(intake.getstopper().getPosition()-0.005);
            }

            double heading = localizer.getHeading();
            double angularVelocity = localizer.getAngularVelocity();
            xPos = localizer.getX();
            yPos = localizer.getY();
            // Dashboard display only: translate Pedro (origin bottom-left) to Dashboard's field-centered
            // origin. Axes already agree (+X right, +Y up), so no rotation. Localization stays in Pedro.


            // Pedro field centerline: hives share X=64; Garden (y=59) below, HP (y=83) above.
            rayCast.update(xPos, yPos);
            boolean targetingHpHive = FieldTags.BLUE_GARDEN.equals(rayCast.getFirstZoneId());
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
            Robot.teleTelemetry(telemetry, xPos, yPos, heading, turretEnabled,
                    turret.getAimOffsetDeg(), shooterVelocityOffset);
            telemetry.addData("Zone(s)", rayCast.isInside() ? rayCast.getZoneIds().toString() : "none");
            if (debug) {
                localizer.pollLimelight(); // refresh the cached frame for the vision debug section
                Robot.addDebug(telemetry, looptime, distanceINCH, shooter, turret, intake);
                localizer.debugTelemetry(telemetry);
            }
            telemetry.update();
            localizer.update();

            looptime = looptimer.milliseconds();

        }
        shooter.stopShooter();
    }


}