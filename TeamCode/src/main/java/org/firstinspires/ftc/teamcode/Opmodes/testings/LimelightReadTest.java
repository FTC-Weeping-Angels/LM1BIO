package org.firstinspires.ftc.teamcode.Opmodes.testings;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Config.Robot;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.FieldTags;
import org.firstinspires.ftc.teamcode.Util.RayCasting;

import java.util.Arrays;

@Config
@TeleOp(name = "Limelight Read Test", group = "Testing")
public class LimelightReadTest extends LinearOpMode {
    // Camera pose relative to robot center (inches, degrees), tunable in Dashboard
    public static double CAM_X_IN = 0;
    public static double CAM_Y_IN = 0;
    public static double CAM_YAW_DEG = 0;
    /** Alliance whose HIVE this robot scores in; narrows the allowed tag set. Dashboard-tunable. */
    public static boolean RED_ALLIANCE = true;

    // Pinpoint stats window (Dashboard only). Restarts whenever the pose is reset (same keys as the TeleOp).
    private static class Stat {
        int n = 0;
        double sum = 0, min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;
        void add(double v) { n++; sum += v; min = Math.min(min, v); max = Math.max(max, v); }
        double mean() { return n == 0 ? 0 : sum / n; }
        double range() { return n == 0 ? 0 : max - min; }
        void clear() { n = 0; sum = 0; min = Double.POSITIVE_INFINITY; max = Double.NEGATIVE_INFINITY; }
    }
    private final Stat xStat = new Stat(), yStat = new Stat(), hStat = new Stat();
    private final ElapsedTime statsTimer = new ElapsedTime();
    private boolean statsRestart = true;
    private double prevHeadingRad = 0, unwrappedHeadingDeg = 0;

    private Drivetrain drive;
    public double xPos, yPos,meters;
    private boolean isDpadDownPressed = false, isBPressed = false, isAPressed = false, isDpadUpPressed = false, shootingMode = true, turrettrack = true, close = true, turretIncrPressed = false,shooterIncrPressed = false;
    private boolean turretTargetButtonPressed = false;
    private boolean previousGamepad2LeftBumper = false;
    private boolean previousGamepad2RightBumper = false;
    private boolean turretEnabled = false;
    private RayCasting zones;

    @Override
    public void runOpMode() {
        this.drive = new Drivetrain();
        drive.init(hardwareMap);
        Turret turret = new Turret(hardwareMap, true);
        turret.setMode(Turret.Mode.fixed);
        turret.setTargetDegrees(0);

        Localizer localizer = new Localizer(hardwareMap);
        zones = Robot.createFieldHalves();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        Gamepad currentGamepad1 = new Gamepad();
        Gamepad currentGamepad2 = new Gamepad();
        Gamepad previousGamepad1 = new Gamepad();
        Gamepad previousGamepad2 = new Gamepad();

        while (!opModeIsActive() && opModeInInit()) {
            localizer.initLoop();
            telemetry.addLine("Press play. Turret holds zero, Limelight is read only.");
            telemetry.addLine("G1 Triangle: switch alliance (RED/BLUE tag set).");
            telemetry.update();
        }

        localizer.setPipeline(9);

        while (opModeIsActive() && !isStopRequested()) {
            localizer.update();
            localizer.LLoffset(CAM_X_IN, CAM_Y_IN, CAM_YAW_DEG);

            previousGamepad1.copy(currentGamepad1);
            previousGamepad2.copy(currentGamepad2);
            currentGamepad1.copy(gamepad1);
            currentGamepad2.copy(gamepad2);

            drive.Speed = gamepad1.left_stick_y;  // Inverted forward/backward movement
            drive.Strafe = gamepad1.left_stick_x;
            drive.Turn = -gamepad1.right_stick_x * 0.9;  // Turning speed cut by 10%

            drive.leftFrontPower = Range.clip(drive.Speed - drive.Strafe + drive.Turn, -1, 1);
            drive.rightFrontPower = Range.clip(drive.Speed + drive.Strafe - drive.Turn, -1, 1);
            drive.leftRearPower = Range.clip(drive.Speed + drive.Strafe + drive.Turn, -1, 1);
            drive.rightRearPower = Range.clip(drive.Speed - drive.Strafe - drive.Turn, -1, 1);
            drive.updateMotorPowers();

            // Start-pose resets, same buttons and poses as the TeleOp (testingtele).
            if (currentGamepad1.square && !previousGamepad1.square) {
                localizer.setPose(38, 72, Math.toRadians(0));
                statsRestart = true;
            }
            // G1 Triangle: switch which alliance's HIVE bounds the allowed tag set.
            if (currentGamepad1.triangle && !previousGamepad1.triangle) {
                RED_ALLIANCE = !RED_ALLIANCE;
            }
            if (currentGamepad2.circle && !previousGamepad2.circle) { // garden corner
                localizer.setPose(113, 72, Math.toRadians(180));
                statsRestart = true;
            }
            if (currentGamepad2.square && !previousGamepad2.square) { // hp corner
                localizer.setPose(113, 72, Math.toRadians(180));
                statsRestart = true;
            }

            turret.setTargetDegrees(0);
            turret.update();

            // Everything below is in the Pedro frame (inches, heading in degrees CCW from +X).
            Pose pp = localizer.getPose();
            telemetry.addData("Pinpoint x (in)", "%.2f", pp.x());
            telemetry.addData("Pinpoint y (in)", "%.2f", pp.y());
            telemetry.addData("Pinpoint heading (deg)", "%.2f", Math.toDegrees(pp.heading()));

            // Stats over the period since PLAY (or the last pose reset). Heading is unwrapped so
            // crossing +-180 deg does not break min/max/mean.
            if (statsRestart) {
                xStat.clear(); yStat.clear(); hStat.clear();
                statsTimer.reset();
                prevHeadingRad = pp.heading();
                unwrappedHeadingDeg = Math.toDegrees(pp.heading());
                statsRestart = false;
            } else {
                unwrappedHeadingDeg += Math.toDegrees(AngleUnit.normalizeRadians(pp.heading() - prevHeadingRad));
                prevHeadingRad = pp.heading();
            }
            xStat.add(pp.x());
            yStat.add(pp.y());
            hStat.add(unwrappedHeadingDeg);

            // Read the Limelight first so the tag count below belongs to the same frame as the pose.
            Pose ll = localizer.getLimelightPose();

            // Position + alliance decide which tag cluster the camera is allowed to count.
            zones.update(pp.x(), pp.y());
            Alliance alliance = RED_ALLIANCE ? Alliance.RED : Alliance.BLUE;
            int[] allowedTags = FieldTags.forZone(zones.getFirstZoneId(), alliance);
            boolean hiveTipped = localizer.isTipped(allowedTags); // TIP DETECTION

            // Pose comparison, computed once and mirrored to both telemetry sinks.
            double llHeadingDeg = ll == null ? Double.NaN : Math.toDegrees(ll.heading());
            double dX = ll == null ? Double.NaN : ll.x() - pp.x();
            double dY = ll == null ? Double.NaN : ll.y() - pp.y();
            double dHeadingDeg = ll == null ? Double.NaN
                    : AngleUnit.normalizeDegrees(llHeadingDeg - Math.toDegrees(pp.heading()));

            // FTC Dashboard (debug telemetry): mirrors the Driver Station telemetry below.
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Pinpoint x (in)", pp.x());
            packet.put("Pinpoint y (in)", pp.y());
            packet.put("Pinpoint heading (deg)", Math.toDegrees(pp.heading()));
            packet.put("Tags seen", localizer.getTagCount());
            packet.put("Tags used (botpose)", localizer.getBotposeTagCount());
            packet.put("Tag IDs", localizer.getTagIds());
            packet.put("Zone", zones.isInside() ? zones.getZoneIds().toString() : "none");
            packet.put("Alliance", alliance);
            packet.put("Allowed tags", Arrays.toString(allowedTags));
            packet.put("Tags in allowed set", localizer.getTagCount(allowedTags));
            packet.put("Tag IDs in allowed set", localizer.getTagIds(allowedTags));
            packet.put("HIVE tipped", hiveTipped);
            packet.put("LL valid", localizer.isResultValid());
            packet.put("LL MT2 available", localizer.hasMt2Result());
            packet.put("LL pipeline (last)", localizer.getLastPipelineIndex());
            packet.put("LL result age (ms)", (double) localizer.getResultAgeMs());
            packet.put("Limelight x (in)", ll == null ? Double.NaN : ll.x());
            packet.put("Limelight y (in)", ll == null ? Double.NaN : ll.y());
            packet.put("Limelight heading (deg)", llHeadingDeg);
            packet.put("dX (LL - Pinpoint, in)", dX);
            packet.put("dY (LL - Pinpoint, in)", dY);
            packet.put("dHeading (LL - Pinpoint, deg)", dHeadingDeg);
            packet.put("Stats period (s)", statsTimer.seconds());
            packet.put("Stats samples", xStat.n);
            putStats(packet, "x (in)", xStat);
            putStats(packet, "y (in)", yStat);
            putStats(packet, "heading (deg)", hStat);
            dashboard.sendTelemetryPacket(packet);

            // Limelight diagnostics: "seen" is the fiducial list, "used" is what the pose solver took.
            telemetry.addData("Tags seen", localizer.getTagCount());
            telemetry.addData("Tags used (botpose)", localizer.getBotposeTagCount());
            telemetry.addData("Tag IDs", localizer.getTagIds());
            telemetry.addData("Zone", zones.isInside() ? zones.getZoneIds().toString() : "none");
            telemetry.addData("Alliance (G1 triangle toggles)", alliance);
            telemetry.addData("Allowed tags", Arrays.toString(allowedTags));
            telemetry.addData("Tags in allowed set", localizer.getTagCount(allowedTags));
            telemetry.addData("HIVE tipped", hiveTipped);
            telemetry.addData("Tag IDs in allowed set", localizer.getTagIds(allowedTags));
            telemetry.addData("LL valid", localizer.isResultValid());
            telemetry.addData("LL MT2 available", localizer.hasMt2Result());
            telemetry.addData("LL pipeline (last)", localizer.getLastPipelineIndex());
            telemetry.addData("LL result age (ms)", localizer.getResultAgeMs());

            if (ll != null) {
                telemetry.addData("Limelight x (in)", "%.2f", ll.x());
                telemetry.addData("Limelight y (in)", "%.2f", ll.y());
                telemetry.addData("Limelight heading (deg)", "%.2f", llHeadingDeg);
                telemetry.addData("dX (LL - Pinpoint, in)", "%.2f", dX);
                telemetry.addData("dY (LL - Pinpoint, in)", "%.2f", dY);
                telemetry.addData("dHeading (LL - Pinpoint, deg)", "%.2f", dHeadingDeg);
            } else {
                telemetry.addData("Limelight", "no valid pose");
            }

            telemetry.update();
        }
    }

    private void putStats(TelemetryPacket packet, String name, Stat st) {
        packet.put("Mean " + name, st.mean());
        packet.put("Min " + name, st.n == 0 ? 0 : st.min);
        packet.put("Max " + name, st.n == 0 ? 0 : st.max);
        packet.put("Range " + name, st.range());
    }
}