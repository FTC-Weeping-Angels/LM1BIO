package org.firstinspires.ftc.teamcode.Opmodes.testings;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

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
    // Camera pose relative to robot center (inches, degrees); editable in Dashboard.
    public static double CAM_X_IN = 0;
    public static double CAM_Y_IN = 0;
    public static double CAM_YAW_DEG = 0;
    /** Alliance whose HIVE this robot scores in; narrows the allowed tag set. */
    public static boolean RED_ALLIANCE = true;

    // Dashboard-only Pinpoint stats window; restarts when the pose is reset.
    private static class Stat {
        int n = 0;
        double sum = 0, min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY;

        void add(double v) {
            n++;
            sum += v;
            min = Math.min(min, v);
            max = Math.max(max, v);
        }

        double mean() {
            return n == 0 ? 0 : sum / n;
        }

        double range() {
            return n == 0 ? 0 : max - min;
        }

        void clear() {
            n = 0;
            sum = 0;
            min = Double.POSITIVE_INFINITY;
            max = Double.NEGATIVE_INFINITY;
        }
    }

    private final Stat xStat = new Stat();
    private final Stat yStat = new Stat();
    private final Stat hStat = new Stat();
    private final ElapsedTime statsTimer = new ElapsedTime();
    private boolean statsRestart = true;
    private double prevHeadingRad = 0;
    private double unwrappedHeadingDeg = 0;
    private RayCasting zones;

    @Override
    public void runOpMode() {
        Drivetrain drive = new Drivetrain(hardwareMap);
        Turret turret = new Turret(hardwareMap, true);
        turret.setMode(Turret.Mode.fixed);
        turret.setTargetDegrees(0);
        Localizer localizer = new Localizer(hardwareMap);
        localizer.setStartPose(15, 92.1, Math.toRadians(-90));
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

        try {
            while (opModeIsActive() && !isStopRequested()) {
                localizer.update();
                localizer.setCameraPose(CAM_X_IN, CAM_Y_IN, CAM_YAW_DEG);

                previousGamepad1.copy(currentGamepad1);
                previousGamepad2.copy(currentGamepad2);
                currentGamepad1.copy(gamepad1);
                currentGamepad2.copy(gamepad2);

                drive.drive(gamepad1.left_stick_y, gamepad1.left_stick_x,
                        -gamepad1.right_stick_x * 0.9);

                // Same pose-reset buttons and presets as testingtele.
                if (currentGamepad1.square && !previousGamepad1.square) {
                    localizer.setPose(38, 72, Math.toRadians(0));
                    statsRestart = true;
                }
                if (currentGamepad1.triangle && !previousGamepad1.triangle) {
                    RED_ALLIANCE = !RED_ALLIANCE;
                }
                if (currentGamepad2.circle && !previousGamepad2.circle) { // Garden corner preset.
                    localizer.setPose(7.7, 8.8, Math.toRadians(0));
                    statsRestart = true;
                }
                if (currentGamepad2.square && !previousGamepad2.square) { // HP corner preset.
                    localizer.setPose(10, 134.5, Math.toRadians(0));
                    statsRestart = true;
                }

                turret.setTargetDegrees(0);
                turret.update();

                // Everything below uses Pedro coordinates (inches, CCW heading from +X).
                double x = localizer.getX();
                double y = localizer.getY();
                double headingRad = localizer.getHeading();
                double headingDeg = Math.toDegrees(headingRad);
                telemetry.addData("Pinpoint x (in)", "%.2f", x);
                telemetry.addData("Pinpoint y (in)", "%.2f", y);
                telemetry.addData("Pinpoint heading (deg)", "%.2f", headingDeg);

                // Stats cover the period since PLAY or the last pose reset; heading is unwrapped.
                if (statsRestart) {
                    xStat.clear();
                    yStat.clear();
                    hStat.clear();
                    statsTimer.reset();
                    prevHeadingRad = headingRad;
                    unwrappedHeadingDeg = headingDeg;
                    statsRestart = false;
                } else {
                    unwrappedHeadingDeg += Math.toDegrees(
                            AngleUnit.normalizeRadians(headingRad - prevHeadingRad));
                    prevHeadingRad = headingRad;
                }
                xStat.add(x);
                yStat.add(y);
                hStat.add(unwrappedHeadingDeg);

                zones.update(x, y);
                Alliance alliance = RED_ALLIANCE ? Alliance.RED : Alliance.BLUE;
                int[] allowedTags = FieldTags.forZone(zones.getFirstZoneId(), alliance);

                // Poll once per loop so pose and tag/tip checks share one Limelight frame.
                Localizer.Snapshot snapshot = localizer.pollPose(headingRad);
                Pose ll = localizer.getPedroPose(snapshot, headingRad);
                boolean hiveTipped = localizer.isTipped(snapshot, allowedTags);

                double llHeadingDeg = ll == null ? Double.NaN : Math.toDegrees(ll.heading());
                double dX = ll == null ? Double.NaN : ll.x() - x;
                double dY = ll == null ? Double.NaN : ll.y() - y;
                double dHeadingDeg = ll == null ? Double.NaN
                        : AngleUnit.normalizeDegrees(llHeadingDeg - headingDeg);

                TelemetryPacket packet = new TelemetryPacket();
                packet.put("Pinpoint x (in)", x);
                packet.put("Pinpoint y (in)", y);
                packet.put("Pinpoint heading (deg)", headingDeg);
                packet.put("Tags seen", localizer.getTagCount(snapshot));
                packet.put("Tags used (botpose)", localizer.getBotposeTagCount(snapshot));
                packet.put("Tag IDs", localizer.getTagIds(snapshot));
                packet.put("Zone", zones.isInside() ? zones.getZoneIds().toString() : "none");
                packet.put("Alliance", alliance);
                packet.put("Allowed tags", Arrays.toString(allowedTags));
                packet.put("Tags in allowed set", localizer.getTagCount(snapshot, allowedTags));
                packet.put("Tag IDs in allowed set", localizer.getTagIds(snapshot, allowedTags));
                packet.put("HIVE tipped", hiveTipped);
                packet.put("LL valid", localizer.isResultValid(snapshot));
                packet.put("LL MT2 available", localizer.hasMt2Result(snapshot));
                packet.put("LL pipeline (last)", localizer.getLastPipelineIndex(snapshot));
                packet.put("LL result age (ms)", (double) localizer.getResultAgeMs(snapshot));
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

                telemetry.addData("Tags seen", localizer.getTagCount(snapshot));
                telemetry.addData("Tags used (botpose)", localizer.getBotposeTagCount(snapshot));
                telemetry.addData("Tag IDs", localizer.getTagIds(snapshot));
                telemetry.addData("Zone", zones.isInside() ? zones.getZoneIds().toString() : "none");
                telemetry.addData("Alliance (G1 triangle toggles)", alliance);
                telemetry.addData("Allowed tags", Arrays.toString(allowedTags));
                telemetry.addData("Tags in allowed set", localizer.getTagCount(snapshot, allowedTags));
                telemetry.addData("HIVE tipped", hiveTipped);
                telemetry.addData("Tag IDs in allowed set", localizer.getTagIds(snapshot, allowedTags));
                telemetry.addData("LL valid", localizer.isResultValid(snapshot));
                telemetry.addData("LL MT2 available", localizer.hasMt2Result(snapshot));
                telemetry.addData("LL pipeline (last)", localizer.getLastPipelineIndex(snapshot));
                telemetry.addData("LL result age (ms)", localizer.getResultAgeMs(snapshot));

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
        } finally {
            drive.stop();
            localizer.stop();
            FieldTags.setBlueFlip(false);
        }
    }

    private void putStats(TelemetryPacket packet, String name, Stat st) {
        packet.put("Mean " + name, st.mean());
        packet.put("Min " + name, st.n == 0 ? 0 : st.min);
        packet.put("Max " + name, st.n == 0 ? 0 : st.max);
        packet.put("Range " + name, st.range());
    }
}
