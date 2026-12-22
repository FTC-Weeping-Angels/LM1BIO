package org.firstinspires.ftc.teamcode.Config;
import com.pedropathing.follower.Follower;

import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.FieldTags;
import org.firstinspires.ftc.teamcode.Util.RayCasting;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Arrays;
import java.util.List;

public class Robot {

    public final Follower f;
    private final LynxModule hub;
    public final Shooter s;
    public final Intake i;
    public final Turret t;
    /**
     * Field-half zones, updated every {@link #periodic(boolean)} with the follower pose.
     * Zone IDs are "redGarden" (y below the midline) and "blueGarden" (y above it).
     */
    public final RayCasting rayCast;
    public Alliance a;
    final Timer loop = new Timer();
    public static Pose endPose;

    private boolean debug = false;
    private double loopMs = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean autoTimerStarted = false;
    private boolean autoTimerPaused = false;
    private double autoTimerPausedSeconds = 0;
    private double autoTimerOffsetSeconds = 0;



    public Robot(HardwareMap h, Alliance a) {
        this.a = a;

        f = Constants.create(h);
        s = new Shooter(h);
        i = new Intake(h);
        t = new Turret(h, false);

        hub = h.getAll(LynxModule.class).get(0);
        hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        this.rayCast = createFieldHalves();

        loop.reset();
    }

    public void periodic() {
        periodic(true);
    }

    /**
     * Builds the standard two-half field zone set (ray casting): {@link FieldTags#RED_GARDEN}
     * below {@link RobotConstants#FIELD_MIDLINE_Y_IN}, {@link FieldTags#BLUE_GARDEN} above it.
     * Autos get one from {@link #rayCast}; TeleOp modes can call this directly since they do not
     * build a Robot.
     *
     * <p>A pose exactly on the midline reports {@link FieldTags#BLUE_GARDEN} because the upper
     * polygon includes its vertical edges at that Y, matching the {@code y >= midline} HP-hive rule.
     */
    public static RayCasting createFieldHalves() {
        List<RayCasting.Polygon> zones = Arrays.asList(
                RayCasting.Polygon.builder(FieldTags.RED_GARDEN)
                        .addPoint(0, 0)
                        .addPoint(0, RobotConstants.FIELD_MIDLINE_Y_IN)
                        .addPoint(RobotConstants.FIELD_SIZE_IN, RobotConstants.FIELD_MIDLINE_Y_IN)
                        .addPoint(RobotConstants.FIELD_SIZE_IN, 0)
                        .build(),
                RayCasting.Polygon.builder(FieldTags.BLUE_GARDEN)
                        .addPoint(0, RobotConstants.FIELD_SIZE_IN)
                        .addPoint(0, RobotConstants.FIELD_MIDLINE_Y_IN)
                        .addPoint(RobotConstants.FIELD_SIZE_IN, RobotConstants.FIELD_MIDLINE_Y_IN)
                        .addPoint(RobotConstants.FIELD_SIZE_IN, RobotConstants.FIELD_SIZE_IN)
                        .build()
        );
        return new RayCasting(zones, RobotConstants.FIELD_SIZE_IN);
    }

    /**
     * True when the current pose is in the high-Y half ({@link FieldTags#BLUE_GARDEN}), where the
     * HP hive sits. See {@link #createFieldHalves()} for the midline tie-break.
     *
     * <p>{@link #rayCast} is refreshed in {@link #periodic(boolean)}, which autos run from init_loop
     * on, so this is current by the time {@code start()} runs. It is one loop behind any pose jump
     * made after that until the next periodic.
     */
    public boolean isHpHalf() {
        return FieldTags.BLUE_GARDEN.equals(rayCast.getFirstZoneId());
    }

    /**
     * AprilTags the Limelight may count from the current pose and alliance: the four-tag cluster
     * under the visible CELL (see {@link FieldTags#forZone}). Pass it to
     * {@code localizer.isTipped(snapshot, r.allowedTagIds())} or tag-count checks.
     */
    public int[] allowedTagIds() {
        return FieldTags.forZone(rayCast.getFirstZoneId(), a);
    }

    /** Runs the robot updates, optionally leaving shooter motor control to the caller. */
    public void periodic(boolean updateShooter) {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        if(loop.milliseconds() % 5 == 0) {
            hub.clearBulkCache();
        }
        f.update();
        rayCast.update(f.pose().x(), f.pose().y());
        i.update();
        i.updateBallDetectionLed();
        t.setTargetingHpHive(isHpHalf());
        t.setPose(f.pose().x(), f.pose().y(), Math.toDegrees(f.pose().heading()));
        t.update();
        double shooterDistance = t.distanceToGoal(f.pose().x(), f.pose().y());
        s.setTargetVelocity(LookUpTable.getRPM(shooterDistance));
        if (updateShooter) {
            s.update();
        }


    }

    public void stop() {
        endPose = f.pose();
        s.stop();
        i.stop();
    }

    /**
     * Restarts the auto match timer. Only needed if an opmode calls {@link #autoTelemetry} before
     * {@code start()}; otherwise the timer anchors itself to the first telemetry update, so the
     * wait between init and start is not counted.
     */
    public void resetAutoTimer() {
        autoTimer.reset();
        autoTimerStarted = true;
        autoTimerPaused = false;
        autoTimerPausedSeconds = 0;
        autoTimerOffsetSeconds = 0;
    }

    /**
     * Freezes the auto timer at its current reading, e.g. once the last path finishes and the robot
     * is only holding. {@link #autoTimeSeconds()} and the telemetry keep reporting the frozen
     * value until {@link #resumeAutoTimer()} or {@link #resetAutoTimer()} is called.
     */
    public void pauseAutoTimer() {
        if (!autoTimerStarted || autoTimerPaused) {
            return;
        }
        autoTimerPausedSeconds = autoTimerOffsetSeconds + autoTimer.seconds();
        autoTimerPaused = true;
    }

    /** Keeps counting from where {@link #pauseAutoTimer()} froze the auto timer. */
    public void resumeAutoTimer() {
        if (!autoTimerPaused) {
            return;
        }
        autoTimerOffsetSeconds = autoTimerPausedSeconds;
        autoTimer.reset();
        autoTimerPaused = false;
    }

    public boolean isAutoTimerPaused() {
        return autoTimerPaused;
    }

    /** Seconds since this auto run's timer was anchored (see {@link #resetAutoTimer()}). */
    public double autoTimeSeconds() {
        if (!autoTimerStarted) {
            return 0.0;
        }
        return autoTimerPaused ? autoTimerPausedSeconds : autoTimerOffsetSeconds + autoTimer.seconds();
    }

    /** Adds the standard auto telemetry fields and anchors the timer on first use. */
    public void autoTelemetry(Telemetry tel, String pathName) {
        if (!autoTimerStarted) {
            resetAutoTimer();
        }
        double autoSeconds = autoTimeSeconds();
        tel.addData("auto time", "%.1f s (%.1f left of 30)%s",
                autoSeconds, Math.max(0.0, 30.0 - autoSeconds),
                autoTimerPaused ? " [paused]" : "");
        tel.addData("path", pathName);
        tel.addData("x", f.pose().x());
        tel.addData("y", f.pose().y());
        tel.addData("heading", Math.toDegrees(f.pose().heading()));
        tel.addData("zone(s)", rayCast.isInside() ? rayCast.getZoneIds().toString() : "none");
        tel.addData("tags allowed", Arrays.toString(allowedTagIds()));
        tel.addData("path finished", "%.1f%%", f.parametricCompletion() * 100.0);
        // Show measured drivetrain speed so the WaitForStop gate can be checked on video.
        tel.addData("speed (in/s, rad/s)", "%.2f, %.3f",
                f.velocity().toVector2D().magnitude(), Math.abs(f.velocity().omega));
    }

    /** Adds the standard TeleOp telemetry; static because TeleOp does not build a Robot. */
    public static void teleTelemetry(Telemetry tel, double x, double y, double heading,
                                     boolean turretOn, double aimOffsetDeg, double velOffset) {
        tel.addData("x:", x);
        tel.addData("y:", y);
        tel.addData("heading:", heading);
        tel.addData("turret", turretOn ? "ON" : "OFF");
        tel.addData("turret aim offset (G2 bumpers)", "%.1f deg", aimOffsetDeg);
        tel.addData("shooter velocity offset (G2 dpad up/down)", "%+.0f ticks/s", velOffset);
    }

    public void setDebug(boolean set) { debug = set; }

    /** Adds debug lines if debug is on. Caller does telemetry.update(). */
    public void debug(Telemetry telemetry) {
        if (debug) addDebug(telemetry, loopMs, t.distanceToGoal(f.pose().x(), f.pose().y()), s, t, i);
    }

    /** Debug lines for any set of subsystems (also used by opmodes that don't build a Robot). */
    public static void addDebug(Telemetry tel, double loopMs, double distanceIn,
                                Shooter sh, Turret tu, Intake in) {
        tel.addLine("Time Control:");
        tel.addData("Loop Time (ms): ", loopMs);
        tel.addLine();

        tel.addLine("Shooter:");
        tel.addData("Distance to goal (in): ", distanceIn);
        tel.addData("Target (ticks/s): ", sh.getTargetVelocity());
        tel.addData("Bottom measured: ", sh.getBottomVelocity());
        tel.addData("Front measured: ", sh.getFrontVelocity());
        tel.addData("Bottom power: ", sh.getBottomPower());
        tel.addData("Front power: ", sh.getFrontPower());
        tel.addData("Hood position: ", sh.getHoodPosition());
        tel.addData("Voltage comp: ", "%.3f", sh.getVoltageCompensation());
        tel.addData("PID P/I/D: ", "%.6f / %.6f / %.6f", Shooter.P, Shooter.I, Shooter.D);
        tel.addData("FF kV/kS: ", "%.6f / %.6f", Shooter.kV, Shooter.kS);
        tel.addLine();

        tel.addLine("Turret:");
        tel.addData("Target hive: ", tu.getTargetName());
        tel.addData("Target angle (deg): ", tu.getTargetAngle());
        tel.addData("Commanded angle (deg): ", tu.getCommandedAngleDeg());
        tel.addData("Servo position: ", tu.getServoPosition());
        tel.addData("Aim offset (deg): ", tu.getAimOffsetDeg());
        tel.addData("Wrapping: ", tu.isWrapping());
        tel.addLine();

        tel.addLine("Intake:");
        tel.addData("Flower position: ", in.getFlowerPosition());
        tel.addData("Nectar position: ", in.getNectarPosition());
        tel.addData("Blocker position: ", in.getBlockerPosition());
        tel.addData("Top ball sensor: ", in.isTopBallDetected());
        tel.addData("Intake current (A): ", "%.2f", in.getIntakeAmps());
        tel.addData("Unjamming: ", in.isUnjamming());
        tel.addLine();
    }
}
