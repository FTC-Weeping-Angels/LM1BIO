package org.firstinspires.ftc.teamcode.Opmodes.Tele;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Turret 90-degree calibration + automatic angle sweep, ported from the LM1Robot
 * TurretCalibrator / TurretTest for a positional-servo turret.
 *
 * INIT (calibration):
 *   Left stick X (-1..1)  move the turret servos
 *   A                     mark ZERO (turret facing the direction you want as 0)
 *   B                     mark 90   (turret turned 90 deg CLOCKWISE). Ignored until A is set.
 *   X / Y                 jump to the marked ZERO / 90 position
 *   Right bumper / trigger  jump to servo position 1.0 (absolute max)
 *   Left bumper / trigger   jump to servo position 0.0 (absolute min)
 *   Options               restart (clears both marks)
 *
 * From the two marks it works out the servo-position <-> turret-angle relationship and the
 * turret's min/max angle from the servo's full 0..1 travel (the limits set themselves).
 *
 * PLAY: once calibrated, the turret automatically sweeps MIN -> 0 -> MAX -> 0 on repeat, holding
 * HOLD_MS at each. Options during Play goes back to calibration. If you press Play before
 * calibrating, you can still calibrate; the sweep starts as soon as both marks exist.
 *
 * Telemetry prints MIN_DEG / MAX_DEG / AT_MIN / AT_MAX to paste into your turret constants.
 * Both servos are driven to the same position (same assumption as the original calibrator).
 */
@Config
@TeleOp(name = "Turret Calibration + Sweep", group = "Testing")
public class TurretAutoCalibrate extends LinearOpMode {

    // Hardware map names. Change from FTC Dashboard if your turret servos are named differently.
    public static String SERVO_1_NAME = "servo1";
    public static String SERVO_2_NAME = "servo2";

    public static double HOLD_MS = 1500;
    /** Stay this many degrees inside the calculated limits during the sweep (0 = full travel). */
    public static double LIMIT_MARGIN_DEG = 0;

    private static final double REFERENCE_DEG = 90.0;
    private static final double MIN_SPAN = 0.01;          // A and B must differ by at least this
    private static final double START_POSITION = 0.5;
    private static final double STICK_RATE_PER_SEC = 0.15; // servo position per second at full stick
    private static final double STICK_DEADBAND = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final String[] LABELS = {"MIN", "ZERO", "MAX", "ZERO"};

    private Servo[] servos;
    private double position = START_POSITION;
    private double lastWritten = Double.NaN;
    private double zeroPos = Double.NaN;
    private double ninetyPos = Double.NaN;
    private String message = "";

    private final Gamepad cur = new Gamepad();
    private final Gamepad prev = new Gamepad();
    private final ElapsedTime dt = new ElapsedTime();

    @Override
    public void runOpMode() {
        servos = new Servo[]{
                hardwareMap.get(Servo.class, SERVO_1_NAME),
                hardwareMap.get(Servo.class, SERVO_2_NAME)
        };
        write();
        dt.reset();

        // ---- INIT: calibration ----
        while (!isStarted() && !isStopRequested()) {
            readGamepad();
            calibrate();
            report();
            telemetry.update();
        }
        if (isStopRequested()) return;

        // ---- PLAY: auto sweep once calibrated ----
        int index = 0;
        boolean sweeping = false;
        ElapsedTime hold = new ElapsedTime();

        while (opModeIsActive()) {
            readGamepad();

            if (cur.options && !prev.options) {
                zeroPos = Double.NaN;
                ninetyPos = Double.NaN;
                message = "Restarted. Mark ZERO with A.";
            }

            if (!isCalibrated()) {
                sweeping = false;
                calibrate();
                telemetry.addLine("Not calibrated yet: mark ZERO (A) and 90 CW (B) to start the sweep.");
                report();
                telemetry.update();
                continue;
            }

            double[] l = limits();
            double[] waypoints = {
                    l[0] + LIMIT_MARGIN_DEG, 0.0, l[1] - LIMIT_MARGIN_DEG, 0.0
            };

            if (!sweeping) {
                sweeping = true;
                index = 0;
                hold.reset();
                position = positionAt(waypoints[index]);
            } else if (hold.milliseconds() >= HOLD_MS) {
                index = (index + 1) % waypoints.length;
                position = positionAt(waypoints[index]);
                hold.reset();
            }
            position = Range.clip(position, 0.0, 1.0);
            write();

            telemetry.addData("Going to", "%s (%.1f deg)", LABELS[index], waypoints[index]);
            telemetry.addData("Servo position", "%.4f", position);
            telemetry.addData("Range", "%.1f to %.1f deg", l[0], l[1]);
            telemetry.addLine("Options: back to calibration");
            telemetry.update();
        }
    }

    // ================================================================
    //  CALIBRATION
    // ================================================================

    private void readGamepad() {
        prev.copy(cur);
        cur.copy(gamepad1);
    }

    private void calibrate() {
        double elapsed = dt.seconds();
        dt.reset();

        double stick = cur.left_stick_x;   // -1..1
        if (Math.abs(stick) > STICK_DEADBAND) position += stick * STICK_RATE_PER_SEC * elapsed;

        boolean rt = cur.right_trigger > TRIGGER_THRESHOLD && !(prev.right_trigger > TRIGGER_THRESHOLD);
        boolean lt = cur.left_trigger > TRIGGER_THRESHOLD && !(prev.left_trigger > TRIGGER_THRESHOLD);
        if ((cur.right_bumper && !prev.right_bumper) || rt) position = 1.0;
        if ((cur.left_bumper && !prev.left_bumper) || lt) position = 0.0;

        if (cur.x && !prev.x && hasZero()) position = zeroPos;
        if (cur.y && !prev.y && hasNinety()) position = ninetyPos;

        position = Range.clip(position, 0.0, 1.0);
        write();

        if (cur.a && !prev.a) {
            zeroPos = position;
            message = "Zero marked.";
        }
        if (cur.b && !prev.b) {
            if (hasZero()) {
                ninetyPos = position;
                message = "90 deg marked.";
            } else {
                message = "Press A first (mark ZERO).";
            }
        }
        if (cur.options && !prev.options) {
            zeroPos = Double.NaN;
            ninetyPos = Double.NaN;
            message = "Restarted. Mark ZERO with A.";
        }
    }

    private boolean hasZero() { return !Double.isNaN(zeroPos); }
    private boolean hasNinety() { return !Double.isNaN(ninetyPos); }

    private boolean isCalibrated() {
        return hasZero() && hasNinety() && Math.abs(ninetyPos - zeroPos) >= MIN_SPAN;
    }

    /** Turret angle (deg, + = clockwise from zero) at a servo position. Not clamped. */
    private double angleAt(double pos) {
        return mapRange(pos, zeroPos, ninetyPos, 0.0, REFERENCE_DEG);
    }

    /** Servo position at a turret angle. Not clamped. */
    private double positionAt(double deg) {
        return mapRange(deg, 0.0, REFERENCE_DEG, zeroPos, ninetyPos);
    }

    /** @return { minDeg, maxDeg, atMin, atMax } from the servo's full 0..1 travel. */
    private double[] limits() {
        double a0 = angleAt(0.0);
        double a1 = angleAt(1.0);
        double minDeg = Math.min(a0, a1);
        double maxDeg = Math.max(a0, a1);
        double atMin = Range.clip(positionAt(minDeg), 0.0, 1.0);
        double atMax = Range.clip(positionAt(maxDeg), 0.0, 1.0);
        return new double[]{minDeg, maxDeg, atMin, atMax};
    }

    private static double mapRange(double v, double inMin, double inMax, double outMin, double outMax) {
        if (inMax == inMin) return outMin;
        return outMin + (outMax - outMin) * (v - inMin) / (inMax - inMin);
    }

    private void write() {
        if (position == lastWritten) return;
        for (Servo s : servos) s.setPosition(position);
        lastWritten = position;
    }

    private void report() {
        telemetry.addLine("=== TURRET CALIBRATION ===");
        if (!hasZero()) telemetry.addLine("1) Move turret to the ZERO direction, press A");
        else if (!hasNinety()) telemetry.addLine("2) Turn turret 90 deg CLOCKWISE, press B");
        else telemetry.addLine("Done. A / B again to redo a point. Options = restart.");
        if (!message.isEmpty()) telemetry.addLine(message);

        telemetry.addData("Servo position", "%.4f", position);
        telemetry.addData("Zero (A)", hasZero() ? String.format("%.4f", zeroPos) : "not set");
        telemetry.addData("90 CW (B)", hasNinety() ? String.format("%.4f", ninetyPos) : "not set");

        boolean ok = isCalibrated();
        if (hasZero() && hasNinety() && !ok) {
            telemetry.addLine("A and B are too close together. Turn the turret further before B.");
        }
        double[] l = ok ? limits() : null;
        telemetry.addData("Max clockwise", ok ? String.format("%+.1f deg", l[1]) : "n/a");
        telemetry.addData("Max counterclockwise", ok ? String.format("%+.1f deg", l[0]) : "n/a");
        telemetry.addData("Turret now", ok ? String.format("%+.1f deg", angleAt(position)) : "n/a");
        telemetry.addLine("--- Turret constants ---");
        telemetry.addData("MIN_DEG", ok ? String.format("%.1f", l[0]) : "n/a");
        telemetry.addData("MAX_DEG", ok ? String.format("%.1f", l[1]) : "n/a");
        telemetry.addData("AT_MIN", ok ? String.format("%.3f", l[2]) : "n/a");
        telemetry.addData("AT_MAX", ok ? String.format("%.3f", l[3]) : "n/a");
    }
}