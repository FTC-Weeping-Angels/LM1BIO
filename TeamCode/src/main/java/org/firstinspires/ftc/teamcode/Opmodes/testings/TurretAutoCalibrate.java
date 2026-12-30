package org.firstinspires.ftc.teamcode.Opmodes.testings;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Config.HardwareConfig;
import org.firstinspires.ftc.teamcode.Util.FieldTags;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;

import java.util.Locale;

/**
 * Turret calibration + automatic angle sweep.
 *
 * INIT / calibration:
 *   Left stick X            move the turret servos (slowly)
 *   A                       mark ZERO (angle 0)
 *   B                       mark 90 degrees CLOCKWISE from ZERO (requires A)
 *   D-pad Down              record current position as SAFE_MIN_POS (lower servo limit)
 *   D-pad Up                record current position as SAFE_MAX_POS (higher servo limit)
 *   D-pad Left / Right      decrease / increase the servo slew rate
 *   X / Y                   jump to the marked ZERO / 90 position
 *   Right bumper / trigger  jump to servo position 1.0 (absolute max)
 *   Left bumper / trigger   jump to servo position 0.0 (absolute min)
 *   Options                 restart (clears all four marks)
 *
 * The two angle marks give the servo-position <-> turret-angle relationship (zero position
 * and signed units per degree). The two safe-endpoint marks are recorded manually where the
 * turret is safe to stop; the sweep only travels between those positions.
 *
 * PLAY: once all four marks are valid, the turret sweeps between SAFE_MIN and SAFE_MAX through
 * ZERO, stopping at the 90-degree positions on each leg (90 CW and 90 CCW from ZERO), holding
 * HOLD_MS at each waypoint. Each waypoint angle is converted using the calibrated ZERO/90 marks.
 * Options during Play returns to calibration. Pressing Play early keeps the calibration controls
 * active until all four marks exist.
 *
 * Telemetry prints values matching the calibration block in Turret.java. Both servos receive the
 * same position.
 */
@Config
@TeleOp(name = "Turret Calibration + Sweep", group = "Testing")
public class TurretAutoCalibrate extends LinearOpMode {

    // Editable from FTC Dashboard if the turret servos use different hardware names.
    public static String SERVO_1_NAME = HardwareConfig.TURRET_SERVO_1_NAME;
    public static String SERVO_2_NAME = HardwareConfig.TURRET_SERVO_2_NAME;

    public static double HOLD_MS = 1500;
    /** Stay this many degrees inside the recorded safe limits during the sweep (0 = full travel). */
    public static double LIMIT_MARGIN_DEG = 0;
    /** A and B marks must differ by at least this many servo units. */
    public static double MIN_MARK_SPAN = 0.05;
    /** Maximum commanded servo-position change per second (same slew as Turret.java). */
    public static double MAX_SERVO_RATE_UNITS_PER_SECOND = Turret.MAX_SERVO_RATE_UNITS_PER_SECOND;
    /** D-pad Left/Right step applied to MAX_SERVO_RATE_UNITS_PER_SECOND. */
    public static double SLEW_ADJUST_STEP_UNITS_PER_SECOND = 0.1;

    private static final double MIN_SLEW_RATE_UNITS_PER_SECOND = 0.05;
    private static final double MAX_SLEW_RATE_UNITS_PER_SECOND_LIMIT = 5.0;

    private static final double REFERENCE_DEG = 90.0;
    private static final double START_POSITION = 0.5;
    private static final double STICK_RATE_PER_SEC = 0.15; // servo position per second at full stick
    private static final double STICK_DEADBAND = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double MAX_STICK_DT_SECONDS = 0.1;
    private static final double POSITION_EPSILON = 1e-6;
    private static final double NOMINAL_UNITS_PER_DEGREE = Turret.NOMINAL_UNITS_PER_DEGREE;
    private static final String[] LABELS = {
            "SAFE_MIN", "90_LOW", "ZERO", "90_HIGH",
            "SAFE_MAX", "90_HIGH", "ZERO", "90_LOW"
    };

    private Servo[] servos;
    private double position = START_POSITION;
    private double targetPosition = START_POSITION;
    private double lastWritten = Double.NaN;
    private double zeroPos = Double.NaN;
    private double ninetyPos = Double.NaN;
    private double safeMinPos = Double.NaN;
    private double safeMaxPos = Double.NaN;
    private String message = "";

    private final Gamepad cur = new Gamepad();
    private final Gamepad prev = new Gamepad();
    private final ElapsedTime dt = new ElapsedTime();
    private final ElapsedTime slewTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        servos = new Servo[]{
                hardwareMap.get(Servo.class, SERVO_1_NAME),
                hardwareMap.get(Servo.class, SERVO_2_NAME)
        };
        write();
        dt.reset();
        slewTimer.reset();

        while (!isStarted() && !isStopRequested()) {
            readGamepad();
            adjustSlew();
            calibrate();
            updateSlew();
            report();
            telemetry.update();
        }
        if (isStopRequested()) {
            FieldTags.setBlueFlip(false);
            return;
        }

        int index = 0;
        boolean sweeping = false;
        ElapsedTime hold = new ElapsedTime();

        while (opModeIsActive()) {
            readGamepad();
            adjustSlew();

            if (cur.options && !prev.options) {
                clearMarks();
                message = "Restarted. Mark ZERO with A.";
            }

            if (!isCalibrated()) {
                sweeping = false;
                calibrate();
                updateSlew();
                telemetry.addLine("Not calibrated yet: complete ZERO, 90 CW, SAFE_MIN, SAFE_MAX.");
                report();
                telemetry.update();
                continue;
            }

            double marginPos = Math.abs(unitsPerDegree()) * Math.max(0.0, LIMIT_MARGIN_DEG);
            double maxMarginPos = Math.max(0.0,
                    Math.min(zeroPos - safeMinPos, safeMaxPos - zeroPos));
            marginPos = Math.min(marginPos, maxMarginPos);
            double lowWaypointPos = safeMinPos + marginPos;
            double highWaypointPos = safeMaxPos - marginPos;

            // Sweep stops are angles converted through the calibrated ZERO/90 marks.
            double lowEndAngle = angleAt(lowWaypointPos);
            double highEndAngle = angleAt(highWaypointPos);
            double angleLowBound = Math.min(lowEndAngle, highEndAngle);
            double angleHighBound = Math.max(lowEndAngle, highEndAngle);

            // Order the +90 and -90 stops by position so the sweep works whether increasing
            // position turns CW or CCW.
            double lowSide90Angle = interpolateAngle(REFERENCE_DEG) <= interpolateAngle(-REFERENCE_DEG)
                    ? REFERENCE_DEG : -REFERENCE_DEG;
            double highSide90Angle = -lowSide90Angle;
            lowSide90Angle = Range.clip(lowSide90Angle, angleLowBound, angleHighBound);
            highSide90Angle = Range.clip(highSide90Angle, angleLowBound, angleHighBound);

            double[] waypointAngles = {
                    lowEndAngle, lowSide90Angle, 0.0, highSide90Angle,
                    highEndAngle, highSide90Angle, 0.0, lowSide90Angle
            };

            if (!sweeping) {
                sweeping = true;
                index = 0;
                targetPosition = interpolateAngle(waypointAngles[index]);
                hold.reset();
            } else if (Math.abs(position - targetPosition) <= POSITION_EPSILON) {
                if (hold.milliseconds() >= HOLD_MS) {
                    index = (index + 1) % waypointAngles.length;
                    targetPosition = interpolateAngle(waypointAngles[index]);
                    hold.reset();
                }
            } else {
                // Still slewing toward the waypoint: only start counting HOLD_MS on arrival.
                hold.reset();
            }
            targetPosition = Range.clip(targetPosition, lowWaypointPos, highWaypointPos);
            updateSlew();

            double angleAtMin = angleAt(safeMinPos);
            double angleAtMax = angleAt(safeMaxPos);
            telemetry.addData("Going to", "%s (%.1f deg)", LABELS[index], angleAt(position));
            telemetry.addData("Servo position", "%.4f", position);
            telemetry.addData("Slew rate", "%.2f units/s", MAX_SERVO_RATE_UNITS_PER_SECOND);
            telemetry.addData("Range", "%.1f to %.1f deg",
                    Math.min(angleAtMin, angleAtMax), Math.max(angleAtMin, angleAtMax));
            telemetry.addLine("Options: back to calibration");
            telemetry.update();
        }
        FieldTags.setBlueFlip(false);
    }


    private void readGamepad() {
        prev.copy(cur);
        cur.copy(gamepad1);
    }

    private void adjustSlew() {
        if (cur.dpad_left && !prev.dpad_left) {
            MAX_SERVO_RATE_UNITS_PER_SECOND = Range.clip(
                    MAX_SERVO_RATE_UNITS_PER_SECOND - SLEW_ADJUST_STEP_UNITS_PER_SECOND,
                    MIN_SLEW_RATE_UNITS_PER_SECOND, MAX_SLEW_RATE_UNITS_PER_SECOND_LIMIT);
        }
        if (cur.dpad_right && !prev.dpad_right) {
            MAX_SERVO_RATE_UNITS_PER_SECOND = Range.clip(
                    MAX_SERVO_RATE_UNITS_PER_SECOND + SLEW_ADJUST_STEP_UNITS_PER_SECOND,
                    MIN_SLEW_RATE_UNITS_PER_SECOND, MAX_SLEW_RATE_UNITS_PER_SECOND_LIMIT);
        }
    }

    private void calibrate() {
        double elapsed = Math.min(dt.seconds(), MAX_STICK_DT_SECONDS);
        dt.reset();

        double stick = cur.left_stick_x;
        if (Math.abs(stick) > STICK_DEADBAND) targetPosition += stick * STICK_RATE_PER_SEC * elapsed;

        boolean rt = cur.right_trigger > TRIGGER_THRESHOLD && !(prev.right_trigger > TRIGGER_THRESHOLD);
        boolean lt = cur.left_trigger > TRIGGER_THRESHOLD && !(prev.left_trigger > TRIGGER_THRESHOLD);
        if ((cur.right_bumper && !prev.right_bumper) || rt) targetPosition = 1.0;
        if ((cur.left_bumper && !prev.left_bumper) || lt) targetPosition = 0.0;

        if (cur.x && !prev.x && hasZero()) targetPosition = zeroPos;
        if (cur.y && !prev.y && hasNinety()) targetPosition = ninetyPos;

        targetPosition = Range.clip(targetPosition, 0.0, 1.0);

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
        if (cur.dpad_down && !prev.dpad_down) {
            safeMinPos = position;
            message = "Safe MIN marked.";
        }
        if (cur.dpad_up && !prev.dpad_up) {
            safeMaxPos = position;
            message = "Safe MAX marked.";
        }
        if (cur.options && !prev.options) {
            clearMarks();
            message = "Restarted. Mark ZERO with A.";
        }
    }

    private void clearMarks() {
        zeroPos = Double.NaN;
        ninetyPos = Double.NaN;
        safeMinPos = Double.NaN;
        safeMaxPos = Double.NaN;
    }

    private boolean hasZero() { return !Double.isNaN(zeroPos); }
    private boolean hasNinety() { return !Double.isNaN(ninetyPos); }
    private boolean hasSafeMin() { return !Double.isNaN(safeMinPos); }
    private boolean hasSafeMax() { return !Double.isNaN(safeMaxPos); }

    private boolean angleMarksValid() {
        return hasZero() && hasNinety()
                && Math.abs(ninetyPos - zeroPos) >= MIN_MARK_SPAN;
    }

    private boolean safeLimitsValid() {
        return hasSafeMin() && hasSafeMax() && safeMaxPos > safeMinPos + POSITION_EPSILON;
    }

    private boolean zeroWithinSafeLimits() {
        if (!angleMarksValid() || !safeLimitsValid()) return false;
        return zeroPos >= safeMinPos - POSITION_EPSILON && zeroPos <= safeMaxPos + POSITION_EPSILON;
    }

    private boolean isCalibrated() {
        return angleMarksValid() && safeLimitsValid() && zeroWithinSafeLimits();
    }

    /** Signed servo units per turret degree. Positive means increasing position turns CW. */
    private double unitsPerDegree() {
        return (ninetyPos - zeroPos) / REFERENCE_DEG;
    }

    /** Turret angle (deg, + = clockwise from zero) at a servo position. Not clamped. */
    private double angleAt(double pos) {
        double units = unitsPerDegree();
        if (units == 0.0 || Double.isNaN(units)) return 0.0;
        return (pos - zeroPos) / units;
    }

    /** Servo position at a turret angle (deg, + = clockwise from zero), interpolated from ZERO/90. */
    private double interpolateAngle(double angleDeg) {
        double units = unitsPerDegree();
        if (units == 0.0 || Double.isNaN(units)) return zeroPos;
        return zeroPos + angleDeg * units;
    }

    /** Slew the commanded servo position toward targetPosition at MAX_SERVO_RATE_UNITS_PER_SECOND. */
    private void updateSlew() {
        double elapsed = Math.min(slewTimer.seconds(), MAX_STICK_DT_SECONDS);
        slewTimer.reset();
        double maxStep = Math.max(0.0, MAX_SERVO_RATE_UNITS_PER_SECOND) * elapsed;
        double error = targetPosition - position;
        if (Math.abs(error) <= maxStep) {
            position = targetPosition;
        } else {
            position += Math.copySign(maxStep, error);
        }
        position = Range.clip(position, 0.0, 1.0);
        write();
    }

    private void write() {
        if (position == lastWritten) return;
        for (Servo s : servos) s.setPosition(position);
        lastWritten = position;
    }

    private void report() {
        telemetry.addLine("=== TURRET CALIBRATION ===");
        telemetry.addLine("1) Move to ZERO direction, press A");
        telemetry.addLine("2) Turn 90 deg CW, press B");
        telemetry.addLine("3) Move to safe MIN stop, press D-pad DOWN");
        telemetry.addLine("4) Move to safe MAX stop, press D-pad UP");
        if (!message.isEmpty()) telemetry.addLine(message);

        telemetry.addData("Servo position", "%.4f", position);
        telemetry.addData("Slew rate", "%.2f units/s (D-pad Left/Right)", MAX_SERVO_RATE_UNITS_PER_SECOND);
        telemetry.addData("Zero (A)", hasZero() ? format4(zeroPos) : "not set");
        telemetry.addData("90 CW (B)", hasNinety() ? format4(ninetyPos) : "not set");
        telemetry.addData("Safe MIN (D-pad Down)", hasSafeMin() ? format4(safeMinPos) : "not set");
        telemetry.addData("Safe MAX (D-pad Up)", hasSafeMax() ? format4(safeMaxPos) : "not set");

        if (hasZero() && hasNinety()) {
            double span = ninetyPos - zeroPos;
            if (Math.abs(span) < MIN_MARK_SPAN) {
                telemetry.addLine("A and B are too close together. Turn the turret further before B.");
            } else {
                double slope = span / REFERENCE_DEG;
                telemetry.addData("Implied units/deg", "%.8f", slope);
                if (Math.abs(slope) < NOMINAL_UNITS_PER_DEGREE * 0.5
                        || Math.abs(slope) > NOMINAL_UNITS_PER_DEGREE * 2.0) {
                    telemetry.addLine("Warning: 0-90 span looks far from nominal - check B mark.");
                }
            }
        }
        if (hasSafeMin() && hasSafeMax() && !safeLimitsValid()) {
            telemetry.addLine("Safe MIN must be a lower servo position than Safe MAX.");
        }
        if (isCalibrated()) {
            double angleAtMin = angleAt(safeMinPos);
            double angleAtMax = angleAt(safeMaxPos);
            telemetry.addData("Max clockwise", format1(Math.max(angleAtMin, angleAtMax)));
            telemetry.addData("Max counterclockwise", format1(Math.min(angleAtMin, angleAtMax)));
            telemetry.addData("Turret now", format1(angleAt(position)));
            if (ninetyPos < safeMinPos - POSITION_EPSILON || ninetyPos > safeMaxPos + POSITION_EPSILON) {
                telemetry.addLine("Warning: 90 CW mark lies outside Safe MIN/MAX.");
            }
        } else if (angleMarksValid() && safeLimitsValid() && !zeroWithinSafeLimits()) {
            telemetry.addLine("ZERO must lie between Safe MIN and Safe MAX.");
        }

        telemetry.addLine("--- Turret constants ---");
        if (isCalibrated()) {
            telemetry.addLine("// ==== TURRET CALIBRATION (paste from TurretAutoCalibrate) ====");
            telemetry.addLine(String.format(Locale.US,
                    "public static double TURRET_ZERO_POS = %.4f;", zeroPos));
            telemetry.addLine(String.format(Locale.US,
                    "public static double SERVO_UNITS_PER_DEGREE = %.8f;", unitsPerDegree()));
            telemetry.addLine(String.format(Locale.US,
                    "public static double SAFE_MIN_POS = %.4f;", safeMinPos));
            telemetry.addLine(String.format(Locale.US,
                    "public static double SAFE_MAX_POS = %.4f;", safeMaxPos));
            telemetry.addLine("// Optional: copy if you tuned slew rate on Dashboard");
            telemetry.addLine(String.format(Locale.US,
                    "public static double MAX_SERVO_RATE_UNITS_PER_SECOND = %.4f;",
                    MAX_SERVO_RATE_UNITS_PER_SECOND));
            telemetry.addLine("// ==== END TURRET CALIBRATION ====");
        } else {
            telemetry.addLine("Complete all four marks to print constants.");
        }
    }

    private static String format1(double value) {
        return String.format(Locale.US, "%.1f", value);
    }

    private static String format4(double value) {
        return String.format(Locale.US, "%.4f", value);
    }
}
