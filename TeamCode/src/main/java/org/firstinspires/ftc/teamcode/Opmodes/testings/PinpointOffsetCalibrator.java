package org.firstinspires.ftc.teamcode.Opmodes.testings;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Config.HardwareConfig;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Util.FieldTags;

import java.util.ArrayList;
import java.util.List;

/**
 * Pinpoint pod direction and offset calibration. Standalone: it does not use Localizer or need
 * existing Pinpoint offsets. It reads raw pod encoder ticks and heading directly from Pinpoint
 * and drives with Drivetrain.
 *
 * <h3>Steps</h3>
 * 1. Forward test: starts right after PLAY and drives forward a few inches. The X pod must move.
 *    Cross confirms forward; Circle reverses the command and retries. This derives X pod direction.
 * 2. Left test: same, strafing left, with the Y pod.
 * 3. A short turn probe, then the drive motors go limp so you can move the robot by hand back onto
 *    the floor mark (position and heading) and press Cross. Pinpoint position and IMU are reset,
 *    then the spin test starts from that pose.
 * 4. Spin: robot spins in place N turns, alternating CCW and CW, RUNS times. For a pod at position
 *    (forward f, left l) from the rotation center, a pure rotation of theta gives
 *        X pod travel = -l * theta      ->  xOffset (X pod, + = left)    = -dX / theta
 *        Y pod travel = +f * theta      ->  yOffset (Y pod, + = forward) = +dY / theta
 *    Travel is signed so forward is +X and left is +Y from steps 1 and 2; theta is CCW positive,
 *    matching Pinpoint's convention. A least-squares slope over every sample is used, then runs
 *    are averaged.
 *
 * <h3>Heading scale k</h3>
 * Pinpoint's heading comes from its gyro, so a scale error scales the offsets by the same amount.
 * With ALIGN_TO_MARK the robot is nudged back onto a floor mark after each run, making the true
 * rotation exactly N*360 deg and k = reported / true.
 *
 * <h3>Rotation center vs drivebase center</h3>
 * Offsets are relative to the point the robot spins about. If that is not the drivebase center,
 * set ROT_CENTER_*. Default 0 means the robot spins about the drivebase center.
 *
 * <h3>Setup</h3>
 * Use a flat floor, keep the robot completely still during INIT (Pinpoint IMU reset), and leave a
 * few feet of room. If ALIGN_TO_MARK, put a tape line on the floor and line up a drivebase edge
 * with it before PLAY.
 *
 * <h3>Controls</h3>
 * PS5 controller (gamepad1): Cross means yes, aligned, or on the mark; Circle means no or skip.
 * Manual realign: move the robot by hand, then press Cross. After each spin run, right stick X
 * nudges onto the mark (right is CW).
 */
@Config
@TeleOp(name = "Pinpoint Offset Auto-Calibrate", group = "Testing")
public class PinpointOffsetCalibrator extends LinearOpMode {

    public static String PINPOINT_NAME = HardwareConfig.PINPOINT_NAME;
    /** goBILDA 4-bar pod: 2000 ticks / (32 mm * pi). Change if you use another pod. */
    public static double TICKS_PER_MM = 19.89436789;

    public static double ROT_CENTER_FWD_OF_BASE_CENTER_IN = 0.0;
    public static double ROT_CENTER_LEFT_OF_BASE_CENTER_IN = 0.0;

    public static double MOVE_POWER_FORWARD = 0.20;
    public static double MOVE_POWER_LEFT = 0.30;
    public static double MOVE_TICKS = 4000;   // ~8 in on a 4-bar pod.
    public static double MOVE_TIMEOUT_S = 3.0;
    public static double AXIS_DOMINANCE = 3.0; // Main pod must move this many times more than the other.

    public static int RUNS = 6;                 // Alternates CCW and CW.
    public static int TURNS = 5;                // Full turns per run.
    public static double TURN_POWER = 0.38;      // Must be >= MIN_POWER.
    public static double MIN_POWER = 0.20;       // Start/end power of every spin.
    public static double RAMP_UP_S = 3.0;
    public static double DECEL_RAD = 3.0;        // Slowing starts this far (reported) from target.
    public static double BREAK_BETWEEN_RUNS_S = 3.0; // Rest between runs so wheels and pods settle.
    public static boolean ALIGN_TO_MARK = true;
    public static double ALIGN_POWER = 0.10;
    public static double MAX_K_DEVIATION = 0.02;
    public static double MAX_FIT_RMS_IN = 0.03;

    private static final String TAG = "PinpointOffsetCal";
    private static final double MM_PER_IN = 25.4;
    private static final int MAX_SAMPLES = 200000;

    private GoBildaPinpointDriver pinpoint;
    private Drivetrain drive;

    // Latest raw readings (ticks, radians wrapped).
    private double rawX, rawY, rawH;

    private int turnSign = 1;   // Motor command sign that produces +heading.
    private int signX = 1;      // Multiplies raw X ticks to make forward positive.
    private int signY = 1;      // Multiplies raw Y ticks to make left positive.

    private static class RunResult {
        int dir;
        double xOffset, yOffset, k, rmsX, rmsY;
        boolean skippedAlign, ok;
    }

    @Override
    public void runOpMode() {
        drive = new Drivetrain(hardwareMap);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Raw baseline uses FORWARD on both axes; recommended directions are derived from it.
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        while (!isStarted() && !isStopRequested()) {
            pinpoint.update();
            telemetry.addLine("Pinpoint offset auto-calibration (raw encoders, no Localizer)");
            telemetry.addLine("Keep robot STILL during init. Clear ~6 ft around it.");
            telemetry.addLine("Align a drivebase edge to the floor mark, then press PLAY.");
            telemetry.addData("Raw ticks X / Y", "%d / %d", pinpoint.getEncoderX(), pinpoint.getEncoderY());
            telemetry.update();
        }
        if (isStopRequested()) {
            FieldTags.setBlueFlip(false);
            return;
        }

        List<RunResult> results = new ArrayList<>();
        String dirReport = "";
        try {
            signX = directionTest(true);
            if (signX == 0) return;

            signY = directionTest(false);
            if (signY == 0) return;

            dirReport = String.format("X pod: %s   Y pod: %s",
                    signX > 0 ? "FORWARD" : "REVERSED", signY > 0 ? "FORWARD" : "REVERSED");
            RobotLog.ii(TAG, "directions -> " + dirReport);
            telemetry.addLine("Directions found:  " + dirReport);
            telemetry.addLine("Turn probe next...");
            telemetry.update();
            sleep(1000);

            if (!detectTurnSign()) {
                abort("Robot did not rotate during the turn probe (check power / Pinpoint heading).");
                return;
            }
            if (!manualRealign()) return;

            for (int r = 0; r < RUNS && opModeIsActive() && !isStopRequested(); r++) {
                RunResult res = doRun(r, (r % 2 == 0) ? 1 : -1);
                if (res != null) results.add(res);
                if (r < RUNS - 1) restBreak(r + 1);
            }
        } finally {
            stopDrive();
            FieldTags.setBlueFlip(false);
        }

        showSummary(results, dirReport, true);
        while (opModeIsActive() && !isStopRequested()) {
            showSummary(results, dirReport, false);
            sleep(250);
        }
    }

    /**
     * Moves the robot forward (or left), asks for confirmation, and returns the pod sign (+1/-1)
     * that makes that direction positive, or 0 if aborted. Cross accepts; Circle retries opposite.
     */
    private int directionTest(boolean forward) {
        final String name = forward ? "FORWARD" : "LEFT";
        final String wrong = forward ? "it went backward" : "it went right";
        int cmd = 1; // +1 is Drivetrain's nominal command; -1 is opposite.
        for (int attempt = 0; attempt < 2; attempt++) {
            double[] d = moveTest(forward, cmd);
            if (d == null) return 0;
            double main = forward ? d[0] : d[1];
            double other = forward ? d[1] : d[0];
            if (Math.abs(main) < AXIS_DOMINANCE * Math.abs(other)) {
                abort(name + " test: " + (forward ? "X" : "Y") + " pod moved " + (int) main
                        + " ticks but the other pod moved " + (int) other
                        + ". The " + (forward ? "X" : "Y") + " pod must dominate. Pods swapped/mis-wired? Fix and rerun.");
                return 0;
            }
            Boolean ok = askYesNo("Did the robot move " + name + "?  CROSS = yes, CIRCLE = no (" + wrong + ")",
                    String.format("X ticks %d, Y ticks %d", (int) d[0], (int) d[1]));
            if (ok == null) return 0;
            if (ok) {
                return main >= 0 ? 1 : -1;              // This motion really was forward/left.
            }
            cmd = -cmd;
        }
        abort(name + " test: both directions were marked wrong. Check motor directions and rerun.");
        return 0;
    }

    /** Drives forward or left (cmd = -1 reverses it); returns raw {dX, dY} ticks, or null if stopped. */
    private double[] moveTest(boolean forward, int cmd) {
        read();
        double x0 = rawX, y0 = rawY;
        ElapsedTime t = new ElapsedTime();
        t.reset();
        while (opModeIsActive() && !isStopRequested() && t.seconds() < MOVE_TIMEOUT_S) {
            read();
            if (Math.hypot(rawX - x0, rawY - y0) >= MOVE_TICKS) break;
            if (forward) setDrive(cmd * MOVE_POWER_FORWARD, 0);
            else setDrive(0, -cmd * MOVE_POWER_LEFT); // Negative strafe drives left in Drivetrain's convention.
            telemetry.addLine((forward ? "FORWARD" : "LEFT") + " test" + (cmd < 0 ? " (opposite direction)" : "") + "...");
            telemetry.addData("dX / dY ticks", "%d / %d", (int) (rawX - x0), (int) (rawY - y0));
            telemetry.update();
        }
        stopDrive();
        sleep(500);
        read();
        return new double[]{rawX - x0, rawY - y0};
    }

    /** Returns true for Cross, false for Circle, or null if stopped. */
    private Boolean askYesNo(String question, String info) {
        boolean prevA = gamepad1.cross, prevB = gamepad1.circle;
        while (opModeIsActive() && !isStopRequested()) {
            read();
            telemetry.addLine(question);
            telemetry.addLine(info);
            telemetry.update();
            boolean a = gamepad1.cross, b = gamepad1.circle;
            if (a && !prevA) return true;
            if (b && !prevB) return false;
            prevA = a;
            prevB = b;
        }
        return null;
    }

    /**
     * Motors go limp (FLOAT) so you can push the robot back onto its mark. Cross brakes again and
     * resets Pinpoint position and IMU so the spin test starts from a clean zero. Returns false if
     * stopped.
     */
    private boolean manualRealign() {
        stopDrive();
        setDriveZeroPower(DcMotor.ZeroPowerBehavior.FLOAT);

        boolean prevA = gamepad1.cross;
        while (opModeIsActive() && !isStopRequested()) {
            read();
            boolean a = gamepad1.cross;
            boolean aEdge = a && !prevA;
            prevA = a;
            if (aEdge) break;

            telemetry.addLine("REALIGN BY HAND: move the robot back onto its mark (position + heading).");
            telemetry.addLine("The drive is limp. Press CROSS when done, then keep hands off.");
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(rawH));
            telemetry.update();
        }
        setDriveZeroPower(DcMotor.ZeroPowerBehavior.BRAKE);
        if (!opModeIsActive() || isStopRequested()) return false;

        // The robot must be still while the IMU is recalibrated.
        telemetry.addLine("Hands off - zeroing Pinpoint position + IMU...");
        telemetry.update();
        sleep(800);
        pinpoint.resetPosAndIMU();
        sleep(600);
        for (int i = 0; i < 5; i++) { // Let the first readings after reset arrive.
            read();
            sleep(100);
        }
        telemetry.addData("Pinpoint after reset", "X %d  Y %d ticks, heading %.2f deg",
                (int) rawX, (int) rawY, Math.toDegrees(rawH));
        telemetry.update();
        sleep(800);
        return true;
    }

    private void setDriveZeroPower(DcMotor.ZeroPowerBehavior behavior) {
        drive.setZeroPowerBehavior(behavior);
    }

    private void abort(String msg) {
        stopDrive();
        while (opModeIsActive() && !isStopRequested()) {
            telemetry.addLine("ABORTED: " + msg);
            telemetry.update();
            sleep(250);
        }
    }

    private RunResult doRun(int runIndex, int dir) {
        read();
        final double x0 = rawX, y0 = rawY, h0 = rawH;
        double prevH = h0, phi = 0;
        final double ticksPerInch = TICKS_PER_MM * MM_PER_IN;

        List<double[]> s = new ArrayList<>(); // {phi, xIn, yIn}
        s.add(new double[]{0, 0, 0});

        final double targetPhi = TURNS * 2.0 * Math.PI;
        ElapsedTime timer = new ElapsedTime();
        timer.reset();

        while (opModeIsActive() && !isStopRequested()) {
            read();
            phi += AngleUnit.normalizeRadians(rawH - prevH);
            prevH = rawH;
            record(s, phi, x0, y0, ticksPerInch);

            double remaining = targetPhi - dir * phi;
            if (remaining <= 0) break;

            // Smoothstep in time and out by remaining angle gives gentle acceleration and no jerk.
            double up = smooth(timer.seconds() / RAMP_UP_S);
            double down = smooth(remaining / DECEL_RAD);
            double cruise = Math.max(TURN_POWER, MIN_POWER);
            double mag = MIN_POWER + (cruise - MIN_POWER) * Math.min(up, down);
            setTurn(dir * mag);

            telemetry.addData("Run", "%d / %d (%s)", runIndex + 1, RUNS, dir > 0 ? "CCW" : "CW");
            telemetry.addData("Turns (reported)", "%.3f / %d", dir * phi / (2 * Math.PI), TURNS);
            telemetry.update();
        }
        setTurn(0);

        ElapsedTime still = new ElapsedTime(), settle = new ElapsedTime();
        still.reset();
        settle.reset();
        while (opModeIsActive() && !isStopRequested() && settle.seconds() < 4.0) {
            read();
            phi += AngleUnit.normalizeRadians(rawH - prevH);
            prevH = rawH;
            record(s, phi, x0, y0, ticksPerInch);
            if (Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS)) > 0.02) still.reset();
            if (still.seconds() > 0.5) break;
            telemetry.addLine("Settling...");
            telemetry.update();
        }

        boolean skipped = !ALIGN_TO_MARK;
        boolean prevA = gamepad1.cross, prevB = gamepad1.circle;
        while (ALIGN_TO_MARK && opModeIsActive() && !isStopRequested()) {
            read();
            phi += AngleUnit.normalizeRadians(rawH - prevH);
            prevH = rawH;
            record(s, phi, x0, y0, ticksPerInch);
            setTurn(-gamepad1.right_stick_x * ALIGN_POWER); // Stick right turns clockwise.

            boolean a = gamepad1.cross, b = gamepad1.circle;
            boolean aEdge = a && !prevA, bEdge = b && !prevB;
            prevA = a;
            prevB = b;
            if (aEdge) break;
            if (bEdge) { skipped = true; break; }
            telemetry.addData("Run", "%d / %d - ALIGN", runIndex + 1, RUNS);
            telemetry.addLine("Right stick: nudge onto the mark. CROSS = on mark, CIRCLE = skip (k=1).");
            telemetry.addData("Reported turns", "%.4f", dir * phi / (2 * Math.PI));
            telemetry.update();
        }
        setTurn(0);
        if (!opModeIsActive() || isStopRequested()) return null;

        sleep(300);
        read();
        phi += AngleUnit.normalizeRadians(rawH - prevH);
        record(s, phi, x0, y0, ticksPerInch);

        double k = skipped ? 1.0 : (dir * phi) / (TURNS * 2.0 * Math.PI); // Reported / true.
        RunResult res = solve(s, k, dir);
        res.skippedAlign = skipped;
        RobotLog.ii(TAG, "run %d dir %+d: x=%.5f y=%.5f k=%.5f rmsX=%.5f rmsY=%.5f%s", runIndex + 1, dir,
                res.xOffset, res.yOffset, res.k, res.rmsX, res.rmsY, skipped ? " (no align)" : "");
        return res;
    }

    /** Smoothstep: 0 -> 0, 1 -> 1, zero slope at both ends. */
    private static double smooth(double x) {
        x = Math.max(0.0, Math.min(1.0, x));
        return x * x * (3.0 - 2.0 * x);
    }

    /** Motors off, wait, so the robot is fully at rest before the next run. */
    private void restBreak(int completedRuns) {
        stopDrive();
        ElapsedTime t = new ElapsedTime();
        t.reset();
        while (opModeIsActive() && !isStopRequested() && t.seconds() < BREAK_BETWEEN_RUNS_S) {
            read();
            telemetry.addData("Resting", "%d / %d runs done - next in %.1f s",
                    completedRuns, RUNS, BREAK_BETWEEN_RUNS_S - t.seconds());
            telemetry.update();
        }
    }

    private void record(List<double[]> s, double phi, double x0, double y0, double ticksPerInch) {
        if (s.size() >= MAX_SAMPLES) return;
        s.add(new double[]{phi, signX * (rawX - x0) / ticksPerInch, signY * (rawY - y0) / ticksPerInch});
    }

    /** Least-squares slopes (through the origin) of pod travel vs heading. */
    private RunResult solve(List<double[]> s, double k, int dir) {
        double spp = 0, spx = 0, spy = 0;
        for (double[] v : s) {
            spp += v[0] * v[0];
            spx += v[0] * v[1];
            spy += v[0] * v[2];
        }
        RunResult r = new RunResult();
        r.dir = dir;
        r.k = k;
        if (spp < 1e-6) return r;
        double slopeX = spx / spp, slopeY = spy / spp;

        double sx = 0, sy = 0;
        for (double[] v : s) {
            double ex = v[1] - slopeX * v[0], ey = v[2] - slopeY * v[0];
            sx += ex * ex;
            sy += ey * ey;
        }
        r.rmsX = Math.sqrt(sx / s.size());
        r.rmsY = Math.sqrt(sy / s.size());

        // X pod travel = -(left position) * theta; Y pod travel = +(forward position) * theta.
        r.xOffset = -k * slopeX + ROT_CENTER_LEFT_OF_BASE_CENTER_IN;
        r.yOffset = k * slopeY + ROT_CENTER_FWD_OF_BASE_CENTER_IN;
        r.ok = true;
        return r;
    }

    private void read() {
        pinpoint.update();
        rawX = pinpoint.getEncoderX();
        rawY = pinpoint.getEncoderY();
        rawH = pinpoint.getHeading(AngleUnit.RADIANS);
    }

    /** Positive speed drives forward and positive strafe drives right (same mix as testingtele). */
    private void setDrive(double speed, double strafe) {
        drive.setWheelPowers(speed - strafe, speed + strafe, speed + strafe, speed - strafe);
    }

    /** Positive ccw turns the robot counter-clockwise (+heading). */
    private void setTurn(double ccw) {
        double t = turnSign * ccw;
        drive.setWheelPowers(t, t, -t, -t);
    }

    private void stopDrive() {
        drive.stop();
    }

    /** Short probe spin to learn which motor sign gives +heading. */
    private boolean detectTurnSign() {
        turnSign = 1;
        read();
        double prev = rawH, acc = 0;
        ElapsedTime t = new ElapsedTime();
        t.reset();
        while (opModeIsActive() && !isStopRequested() && t.seconds() < 0.5) {
            setTurn(Math.max(0.20, MIN_POWER));
            read();
            acc += AngleUnit.normalizeRadians(rawH - prev);
            prev = rawH;
        }
        setTurn(0);
        ElapsedTime w = new ElapsedTime();
        w.reset();
        while (opModeIsActive() && !isStopRequested() && w.seconds() < 3.0) {
            read();
            acc += AngleUnit.normalizeRadians(rawH - prev);
            prev = rawH;
            if (w.seconds() > 0.4 && Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS)) < 0.02) break;
        }
        if (Math.abs(acc) < 0.02) return false;
        turnSign = acc > 0 ? 1 : -1;
        return true;
    }

    private void showSummary(List<RunResult> results, String dirReport, boolean log) {
        telemetry.addLine("=== RESULTS (inches) ===");
        telemetry.addLine("Pod directions: " + dirReport);

        int n = 0;
        double sx = 0, sy = 0;
        for (RunResult r : results) if (r.ok) { n++; sx += r.xOffset; sy += r.yOffset; }
        double mx = n > 0 ? sx / n : Double.NaN, my = n > 0 ? sy / n : Double.NaN;
        double vx = 0, vy = 0;
        for (RunResult r : results) if (r.ok) {
            vx += (r.xOffset - mx) * (r.xOffset - mx);
            vy += (r.yOffset - my) * (r.yOffset - my);
        }
        double stdx = n > 1 ? Math.sqrt(vx / (n - 1)) : Double.NaN;
        double stdy = n > 1 ? Math.sqrt(vy / (n - 1)) : Double.NaN;

        int i = 0;
        for (RunResult r : results) {
            i++;
            if (!r.ok) { telemetry.addData("Run " + i, "FAILED"); continue; }
            StringBuilder flags = new StringBuilder();
            if (Math.max(r.rmsX, r.rmsY) > MAX_FIT_RMS_IN) flags.append(" [poor fit - slip?]");
            if (!r.skippedAlign && Math.abs(r.k - 1.0) > MAX_K_DEVIATION) flags.append(" [k off - bad align?]");
            if (r.skippedAlign) flags.append(" [no align, k=1]");
            telemetry.addData("Run " + i + (r.dir > 0 ? " CCW" : " CW"),
                    "x=%.4f y=%.4f k=%.5f%s", r.xOffset, r.yOffset, r.k, flags.toString());
        }

        if (n > 0) {
            telemetry.addData("MEAN xOffset", "%.4f in (std %.4f)", mx, stdx);
            telemetry.addData("MEAN yOffset", "%.4f in (std %.4f)", my, stdy);
            telemetry.addLine(String.format("pinpoint.setOffsets(%.4f, %.4f, DistanceUnit.INCH);", mx, my));
            if (log) RobotLog.ii(TAG, "FINAL x=%.5f (std %.5f) y=%.5f (std %.5f) n=%d  %s",
                    mx, stdx, my, stdy, n, dirReport);
        } else {
            telemetry.addLine("No valid runs.");
        }
        telemetry.update();
    }
}