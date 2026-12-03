package org.firstinspires.ftc.teamcode.Opmodes.Tele;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;

import java.util.ArrayList;
import java.util.List;

/**
 * Pinpoint pod direction + offset calibration. Standalone: does NOT use Localizer and does NOT use
 * or need any existing Pinpoint offsets. It reads the RAW pod encoders (ticks) and heading straight
 * from the Pinpoint and drives with Drivetrain.
 *
 * <h3>Steps</h3>
 * 1. FORWARD test: starts right after PLAY, robot drives forward a few inches. The X pod must be
 *    the one that moves. CROSS = it went forward -> the X pod direction is derived and it moves on.
 *    CIRCLE = it went the wrong way -> it runs again the opposite way and is checked again.
 * 2. LEFT test: same, strafing left, with the Y pod.
 * 3. The robot drives back to the spot where PLAY was pressed (no turning, so the heading you aligned
 *    in INIT is kept), does a short turn probe, then you nudge it back onto the floor mark and
 *    press CROSS. The spin test starts from that aligned pose.
 * 4. SPIN: robot spins in place N turns, alternating CCW / CW, RUNS times. For a pod at position
 *    (forward f, left l) from the rotation center, a pure rotation of theta gives
 *        X pod travel = -l * theta      ->  xOffset (X pod, + = left)    = -dX / theta
 *        Y pod travel = +f * theta      ->  yOffset (Y pod, + = forward) = +dY / theta
 *    (travel signed so forward = +X, left = +Y from steps 1 and 2; theta CCW positive, Pinpoint's
 *    convention). A least-squares slope over every sample is used, then runs are averaged.
 *
 * <h3>Heading scale k</h3>
 * Pinpoint's heading comes from its gyro; a scale error there scales the offsets by the same
 * amount. With ALIGN_TO_MARK the robot is nudged back onto a floor mark after each run, so the
 * true rotation is exactly N*360 deg and k = reported / true is measured and applied.
 *
 * <h3>Rotation center vs drivebase center</h3>
 * Offsets come out relative to the point the robot really spins about. If that is not the
 * drivebase center, set ROT_CENTER_*. Default 0 = robot spins about the drivebase center.
 *
 * <h3>Setup</h3>
 * Flat floor, robot completely still during INIT (Pinpoint IMU reset). Leave a few feet of room.
 * If ALIGN_TO_MARK: put a tape line on the floor and line up a drivebase edge with it before PLAY.
 *
 * <h3>Controls</h3>
 * PS5 controller (gamepad1): CROSS = yes / on the mark, CIRCLE = no / skip alignment.
 * Right stick X nudges during ALIGN (right = CW).
 */
@Config
@TeleOp(name = "Pinpoint Offset Auto-Calibrate", group = "Testing")
public class PinpointOffsetCalibrator extends LinearOpMode {

    // ---- hardware ----
    public static String PINPOINT_NAME = "pinpoint";
    /** goBILDA 4-bar pod: 2000 ticks / (32 mm * pi). Change if you use another pod. */
    public static double TICKS_PER_MM = 19.89436789;

    // ---- rotation center relative to the DRIVEBASE CENTER (inches) ----
    public static double ROT_CENTER_FWD_OF_BASE_CENTER_IN = 0.0;
    public static double ROT_CENTER_LEFT_OF_BASE_CENTER_IN = 0.0;

    // ---- direction tests ----
    public static double MOVE_POWER = 0.25;
    public static double MOVE_TICKS = 4000;   // ~8 in on a 4-bar pod
    public static double MOVE_TIMEOUT_S = 3.0;
    public static double AXIS_DOMINANCE = 3.0; // main pod must move this many times more than the other

    // ---- return to start after the direction tests ----
    public static boolean RETURN_TO_START = true;   // drive back to where PLAY was pressed
    public static double RETURN_POWER = 0.30;       // max power (never below MIN_POWER)
    public static double RETURN_SLOWDOWN_TICKS = 2500; // start slowing this far from home (~5 in)
    public static double RETURN_TOL_TICKS = 200;    // ~0.4 in
    public static double RETURN_TIMEOUT_S = 4.0;    // per axis

    // ---- spin test ----
    public static int RUNS = 6;                 // alternates CCW, CW, ...
    public static int TURNS = 5;                // full turns per run (more = more accurate)
    public static double TURN_POWER = 0.50;      // cruise power (must be >= MIN_POWER)
    public static double MIN_POWER = 0.25;       // start/end power of every spin
    public static double RAMP_UP_S = 3.0;        // smooth (S-curve) speed-up time
    public static double DECEL_RAD = 3.0;        // smooth slow-down starts this far (reported) from target
    public static double BREAK_BETWEEN_RUNS_S = 3.0; // rest between runs so the wheels/pods settle
    public static boolean ALIGN_TO_MARK = true;
    public static double ALIGN_POWER = 0.10;
    public static double MAX_K_DEVIATION = 0.02;
    public static double MAX_FIT_RMS_IN = 0.03;

    private static final String TAG = "PinpointOffsetCal";
    private static final double MM_PER_IN = 25.4;
    private static final int MAX_SAMPLES = 200000;

    private GoBildaPinpointDriver pinpoint;
    private Drivetrain drive;

    // latest raw readings (ticks, radians wrapped)
    private double rawX, rawY, rawH;

    private int turnSign = 1;   // motor turn command sign that produces +heading
    private int signX = 1;      // multiply raw X ticks by this -> forward positive
    private int signY = 1;      // multiply raw Y ticks by this -> left positive
    private int fwdCmd = 1;     // direction-test command sign that moves the robot physically forward
    private int leftCmd = 1;    // direction-test command sign that moves the robot physically left
    private double homeX, homeY; // raw pod ticks where PLAY was pressed

    private static class RunResult {
        int dir;
        double xOffset, yOffset, k, rmsX, rmsY;
        boolean skippedAlign, ok;
    }

    @Override
    public void runOpMode() {
        drive = new Drivetrain();
        drive.init(hardwareMap);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Raw baseline: both FORWARD. The recommended directions are derived from this baseline.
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
        if (isStopRequested()) return;

        List<RunResult> results = new ArrayList<>();
        String dirReport = "";
        try {
            read();
            homeX = rawX;
            homeY = rawY;

            // ---------------- step 1: forward (auto-runs right after PLAY)
            signX = directionTest(true);
            if (signX == 0) return;

            // ---------------- step 2: left
            signY = directionTest(false);
            if (signY == 0) return;

            dirReport = String.format("X pod: %s   Y pod: %s",
                    signX > 0 ? "FORWARD" : "REVERSED", signY > 0 ? "FORWARD" : "REVERSED");
            RobotLog.ii(TAG, "directions -> " + dirReport);
            telemetry.addLine("Directions found:  " + dirReport);
            telemetry.addLine("Returning to the start spot...");
            telemetry.update();
            sleep(1000);

            // ---------------- step 3: back to the start spot, probe, align to the mark
            returnToStart();
            if (!detectTurnSign()) {
                abort("Robot did not rotate during the turn probe (check power / Pinpoint heading).");
                return;
            }
            if (ALIGN_TO_MARK && !alignStart()) return;

            // ---------------- step 4: spin
            for (int r = 0; r < RUNS && opModeIsActive() && !isStopRequested(); r++) {
                RunResult res = doRun(r, (r % 2 == 0) ? 1 : -1);
                if (res != null) results.add(res);
                if (r < RUNS - 1) restBreak(r + 1);
            }
        } finally {
            stopDrive();
        }

        showSummary(results, dirReport, true);
        while (opModeIsActive() && !isStopRequested()) {
            showSummary(results, dirReport, false);
            sleep(250);
        }
    }

    // ------------------------------------------------------------------ direction tests

    /**
     * Moves the robot forward (or left), asks for confirmation, and returns the pod sign
     * (+1 / -1) that makes that direction positive; 0 if the test was aborted/stopped.
     * CROSS = it went the right way -> done. CIRCLE = wrong way -> it runs again in the
     * opposite direction and that run is checked the same way.
     */
    private int directionTest(boolean forward) {
        final String name = forward ? "FORWARD" : "LEFT";
        final String wrong = forward ? "it went backward" : "it went right";
        int cmd = 1; // +1 = Drivetrain's nominal command, -1 = opposite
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
                if (forward) fwdCmd = cmd; else leftCmd = cmd; // this command moves forward/left
                return main >= 0 ? 1 : -1;              // this motion really was forward/left
            }
            cmd = -cmd; // wrong way: run again the opposite way
        }
        abort(name + " test: both directions were marked wrong. Check motor directions and rerun.");
        return 0;
    }

    /** Drives forward or left (cmd = -1 reverses the command). Returns raw {dX, dY} ticks, null if stopped. */
    private double[] moveTest(boolean forward, int cmd) {
        read();
        double x0 = rawX, y0 = rawY;
        ElapsedTime t = new ElapsedTime();
        t.reset();
        while (opModeIsActive() && !isStopRequested() && t.seconds() < MOVE_TIMEOUT_S) {
            read();
            if (Math.hypot(rawX - x0, rawY - y0) >= MOVE_TICKS) break;
            if (forward) setDrive(cmd * MOVE_POWER, 0);
            else setDrive(0, -cmd * MOVE_POWER); // negative strafe command = left in Drivetrain's convention
            telemetry.addLine((forward ? "FORWARD" : "LEFT") + " test" + (cmd < 0 ? " (opposite direction)" : "") + "...");
            telemetry.addData("dX / dY ticks", "%d / %d", (int) (rawX - x0), (int) (rawY - y0));
            telemetry.update();
        }
        stopDrive();
        sleep(500);
        read();
        return new double[]{rawX - x0, rawY - y0};
    }

    /** Returns TRUE for CROSS, FALSE for CIRCLE, null if stopped. */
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

    /** Drives back to the pod position recorded at PLAY (translation only, heading untouched). */
    private void returnToStart() {
        if (!RETURN_TO_START) return;
        for (int axis = 0; axis < 2; axis++) { // 0 = forward axis (X pod), 1 = left axis (Y pod)
            ElapsedTime t = new ElapsedTime();
            t.reset();
            double prevPos = Double.NaN;
            while (opModeIsActive() && !isStopRequested() && t.seconds() < RETURN_TIMEOUT_S) {
                read();
                // + = ahead of (axis 0) / left of (axis 1) the start spot
                double pos = axis == 0 ? signX * (rawX - homeX) : signY * (rawY - homeY);
                if (Math.abs(pos) <= RETURN_TOL_TICKS) break;
                if (!Double.isNaN(prevPos) && prevPos * pos < 0) break; // crossed home
                prevPos = pos;

                double mag = Math.min(RETURN_POWER, RETURN_POWER * Math.abs(pos) / RETURN_SLOWDOWN_TICKS);
                mag = Math.max(MIN_POWER, mag);
                double towardHome = pos > 0 ? -1 : 1; // back / right if we are ahead / left of home
                if (axis == 0) setDrive(fwdCmd * towardHome * mag, 0);
                else setDrive(0, -leftCmd * towardHome * mag);

                telemetry.addLine("Returning to start spot...");
                telemetry.addData(axis == 0 ? "Forward offset (in)" : "Left offset (in)",
                        "%.2f", pos / (TICKS_PER_MM * MM_PER_IN));
                telemetry.update();
            }
            stopDrive();
            sleep(300);
        }
    }

    /** Nudge the robot onto the floor mark before the spin test. Returns false if stopped. */
    private boolean alignStart() {
        boolean prevA = gamepad1.cross;
        while (opModeIsActive() && !isStopRequested()) {
            read();
            setTurn(-gamepad1.right_stick_x * ALIGN_POWER); // stick right = clockwise
            boolean a = gamepad1.cross;
            boolean aEdge = a && !prevA;
            prevA = a;
            if (aEdge) break;
            telemetry.addLine("Line the robot up on the floor mark: right stick nudges.");
            telemetry.addLine("CROSS = aligned, start the spin test.");
            telemetry.update();
        }
        setTurn(0);
        if (!opModeIsActive() || isStopRequested()) return false;
        sleep(500); // let it stop before the first run records its baseline
        return true;
    }

    private void abort(String msg) {
        stopDrive();
        while (opModeIsActive() && !isStopRequested()) {
            telemetry.addLine("ABORTED: " + msg);
            telemetry.update();
            sleep(250);
        }
    }

    // ------------------------------------------------------------------ one spin run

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

        // ---- phase 1: automatic spin
        while (opModeIsActive() && !isStopRequested()) {
            read();
            phi += AngleUnit.normalizeRadians(rawH - prevH);
            prevH = rawH;
            record(s, phi, x0, y0, ticksPerInch);

            double remaining = targetPhi - dir * phi;
            if (remaining <= 0) break;

            // S-curve in (time) and out (remaining angle): gentle angular acceleration, no jerk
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

        // ---- phase 2: settle (keeps recording)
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

        // ---- phase 3: optional alignment to floor mark (measures heading scale k)
        boolean skipped = !ALIGN_TO_MARK;
        boolean prevA = gamepad1.cross, prevB = gamepad1.circle;
        while (ALIGN_TO_MARK && opModeIsActive() && !isStopRequested()) {
            read();
            phi += AngleUnit.normalizeRadians(rawH - prevH);
            prevH = rawH;
            record(s, phi, x0, y0, ticksPerInch);
            setTurn(-gamepad1.right_stick_x * ALIGN_POWER); // stick right = clockwise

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

        double k = skipped ? 1.0 : (dir * phi) / (TURNS * 2.0 * Math.PI); // reported / true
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

        // X pod travel = -(left position) * theta ; Y pod travel = +(forward position) * theta
        r.xOffset = -k * slopeX + ROT_CENTER_LEFT_OF_BASE_CENTER_IN;
        r.yOffset = k * slopeY + ROT_CENTER_FWD_OF_BASE_CENTER_IN;
        r.ok = true;
        return r;
    }

    // ------------------------------------------------------------------ helpers

    private void read() {
        pinpoint.update();
        rawX = pinpoint.getEncoderX();
        rawY = pinpoint.getEncoderY();
        rawH = pinpoint.getHeading(AngleUnit.RADIANS);
    }

    /** speed + = forward, strafe + = right (same mix as testingtele). */
    private void setDrive(double speed, double strafe) {
        drive.leftFrontPower = speed - strafe;
        drive.rightFrontPower = speed + strafe;
        drive.leftRearPower = speed + strafe;
        drive.rightRearPower = speed - strafe;
        drive.updateMotorPowers();
    }

    /** ccw > 0 turns the robot counter-clockwise (+heading). */
    private void setTurn(double ccw) {
        double t = turnSign * ccw;
        drive.leftFrontPower = t;
        drive.leftRearPower = t;
        drive.rightFrontPower = -t;
        drive.rightRearPower = -t;
        drive.updateMotorPowers();
    }

    private void stopDrive() {
        drive.leftFrontPower = 0;
        drive.leftRearPower = 0;
        drive.rightFrontPower = 0;
        drive.rightRearPower = 0;
        drive.updateMotorPowers();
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

    // ------------------------------------------------------------------ output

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