package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.Config.HardwareConfig;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;

/**
 * Inputs are Pedro-frame inches/degrees (CCW positive from +X). The servo boundary converts a
 * turret angle into a clamped, wrapped servo position and applies slew limiting. The angle sign
 * matches the calibration convention; verify aim direction on the robot before changing it.
 */
@Config
public class Turret extends SubsystemBase {
    public static double MANUAL_TARGET_ANGLE_DEG = 0;

    /** Maximum commanded servo-position change per second (normalized 0.0-1.0 servo units). */
    public static double MAX_SERVO_RATE_UNITS_PER_SECOND = 1.45;
    /** Servo position jump used to recognize a command crossing the turret's wrap boundary. */
    public static double TURRET_WRAP_POSITION_JUMP_THRESHOLD = 0.8;
    /** Nominal calibration slope used to express defaults in degrees. */
    public static double NOMINAL_UNITS_PER_DEGREE = 1.0 / 368.0;

    // Calibration values pasted from TurretAutoCalibrate.
    public static double TURRET_ZERO_POS = 0.5;
    public static double SERVO_UNITS_PER_DEGREE = NOMINAL_UNITS_PER_DEGREE;
    public static double SAFE_MIN_POS = 0.5 - 170.7 / 368.0;
    public static double SAFE_MAX_POS = 0.5 + 180.0 / 368.0;

    /** Relation between the calibrated zero and robot-forward aiming. */
    private static final double TRACKED_FORWARD_OFFSET_DEG = 180.0;
    private static final double SERVO_CACHE_TOLERANCE = 0.001; // ~0.32 deg

    public enum Mode {
        fixed,
        odo,
        sotm
    }

    private final Servo s1;
    private final Servo s2;
    private final ElapsedTime servoRateTimer = new ElapsedTime();

    private Mode mode = Mode.fixed;
    private boolean targetingHpHive;

    private boolean hasPose;
    private double poseX;
    private double poseY;
    private double headingDeg;
    private double targetDeg;
    private double odoTarget;

    private double xOffset;
    private double yOffset;
    private double aimOffsetDeg;
    private double velocityX;
    private double velocityY;
    private double flightTimeSec;

    private double cachedServoPos = Double.NaN;
    private double previousTargetServoPos = Double.NaN;
    private boolean wrapping;

    public Turret(HardwareMap hardwareMap, boolean targetingHpHive) {
        s1 = hardwareMap.servo.get(HardwareConfig.TURRET_SERVO_1_NAME);
        s2 = hardwareMap.servo.get(HardwareConfig.TURRET_SERVO_2_NAME);
        this.targetingHpHive = targetingHpHive;
        cachedServoPos = s1.getPosition();
        servoRateTimer.reset();
    }

    public void setAimPointOffset(double xOffset, double yOffset) {
        this.xOffset = xOffset;
        this.yOffset = yOffset;
    }

    public Command setAimPointOffsetCommand(double xOffset, double yOffset) {
        return new InstantCommand(() -> setAimPointOffset(xOffset, yOffset), this);
    }

    public void adjustAimOffsetDeg(double deltaDeg) {
        aimOffsetDeg += deltaDeg;
    }

    public Command adjustAimOffsetDegCommand(double deltaDeg) {
        return new InstantCommand(() -> adjustAimOffsetDeg(deltaDeg), this);
    }

    public double getAimOffsetDeg() {
        return aimOffsetDeg;
    }

    public void setSotmVelocity(double velocityX, double velocityY) {
        this.velocityX = velocityX;
        this.velocityY = velocityY;
    }

    public Command setSotmVelocityCommand(double velocityX, double velocityY) {
        return new InstantCommand(() -> setSotmVelocity(velocityX, velocityY), this);
    }

    public void setSotmFlightTime(double distanceIn) {
        flightTimeSec = Math.max(0.0, LookUpTable.getTime(distanceIn));
    }

    public Command setSotmFlightTimeCommand(double distanceIn) {
        return new InstantCommand(() -> setSotmFlightTime(distanceIn), this);
    }

    public double getSotmFlightTime() {
        return flightTimeSec;
    }

    public void setTargetDegrees(double targetDegrees) {
        targetDeg = targetDegrees;
    }

    public Command setTargetDegreesCommand(double targetDegrees) {
        return new InstantCommand(() -> setTargetDegrees(targetDegrees), this);
    }

    public void setTargetingHpHive(boolean targetingHpHive) {
        this.targetingHpHive = targetingHpHive;
    }

    public Command setTargetingHpHiveCommand(boolean targetingHpHive) {
        return new InstantCommand(() -> setTargetingHpHive(targetingHpHive), this);
    }

    public boolean isTargetingHpHive() {
        return targetingHpHive;
    }

    public String getTargetName() {
        return targetingHpHive ? "HP Hive" : "Garden Hive";
    }

    public double getServoPosition() {
        return cachedServoPos;
    }

    /** Inputs are Pedro-frame: x/y inches, headingDeg CCW from +X. */
    public void setPose(double x, double y, double headingDeg) {
        poseX = x;
        poseY = y;
        this.headingDeg = Math.signum(headingDeg) < 0 ? 360 + headingDeg : headingDeg;
        hasPose = true;
    }

    public Command setPoseCommand(double x, double y, double headingDeg) {
        return new InstantCommand(() -> setPose(x, y, headingDeg), this);
    }

    public void update() {
        switch (mode) {
            case odo:
                if (!hasPose) {
                    return;
                }
                odoTarget = Math.atan2(goalY() - poseY, goalX() - poseX);
                targetDeg = Math.toDegrees(odoTarget) - headingDeg + TRACKED_FORWARD_OFFSET_DEG;
                break;

            case sotm:
                if (!hasPose) {
                    return;
                }
                double goalX = goalX();
                double goalY = goalY();
                setSotmFlightTime(Math.hypot(goalY - poseY, goalX - poseX));
                double predictedGoalX = goalX - velocityX * flightTimeSec;
                double predictedGoalY = goalY - velocityY * flightTimeSec;
                odoTarget = Math.atan2(predictedGoalY - poseY, predictedGoalX - poseX);
                targetDeg = Math.toDegrees(odoTarget) - headingDeg + TRACKED_FORWARD_OFFSET_DEG;
                break;

            case fixed:
            default:
                break;
        }

        setAngle(targetDeg + aimOffsetDeg);
    }

    private double goalX() {
        return (targetingHpHive ? RobotConstants.HP_HIVE_X : RobotConstants.GARDEN_HIVE_X) + xOffset;
    }

    private double goalY() {
        return (targetingHpHive ? RobotConstants.HP_HIVE_Y : RobotConstants.GARDEN_HIVE_Y) + yOffset;
    }

    public Command updateCommand() {
        return new InstantCommand(this::update, this);
    }

    /** Command-based equivalent of calling {@link #update()} every loop. */
    public Command runUpdateCommand() {
        return new RunCommand(this::update, this);
    }

    public double getTargetAngle() {
        return targetDeg;
    }

    public double getCommandedAngleDeg() {
        if (!Double.isFinite(cachedServoPos) || SERVO_UNITS_PER_DEGREE == 0.0) {
            return 0.0;
        }
        return (cachedServoPos - TURRET_ZERO_POS) / SERVO_UNITS_PER_DEGREE;
    }

    public boolean isWrapping() {
        return wrapping;
    }

    private void setAngle(double angle) {
        double posTemp = interpolateAngle(angle);
        if (Double.isNaN(posTemp)) {
            return;
        }

        if (!Double.isNaN(previousTargetServoPos)
                && Math.abs(posTemp - previousTargetServoPos) >= TURRET_WRAP_POSITION_JUMP_THRESHOLD) {
            wrapping = true;
        }
        previousTargetServoPos = posTemp;

        if (Double.isNaN(cachedServoPos)) {
            cachedServoPos = s1.getPosition();
            servoRateTimer.reset();
        }

        double maxStep = Math.max(0.0, MAX_SERVO_RATE_UNITS_PER_SECOND) * servoRateTimer.seconds();
        double positionError = posTemp - cachedServoPos;
        double nextPosition = cachedServoPos + Range.clip(positionError, -maxStep, maxStep);
        servoRateTimer.reset();

        if (Math.abs(nextPosition - cachedServoPos) > SERVO_CACHE_TOLERANCE) {
            s1.setPosition(nextPosition);
            s2.setPosition(nextPosition);
            cachedServoPos = nextPosition;
        }
        if (wrapping && Math.abs(posTemp - cachedServoPos) <= SERVO_CACHE_TOLERANCE) {
            wrapping = false;
        }
    }

    private double interpolateAngle(double angle) {
        if (Double.isNaN(angle) || Double.isNaN(TURRET_ZERO_POS)
                || Double.isNaN(SERVO_UNITS_PER_DEGREE) || SERVO_UNITS_PER_DEGREE == 0.0) {
            return Double.NaN;
        }

        double minPos = Math.min(SAFE_MIN_POS, SAFE_MAX_POS);
        double maxPos = Math.max(SAFE_MIN_POS, SAFE_MAX_POS);

        // Angles at the two servo-position limits (order depends on the sign of the calibrated slope).
        double angleAtMinPos = (minPos - TURRET_ZERO_POS) / SERVO_UNITS_PER_DEGREE;
        double angleAtMaxPos = (maxPos - TURRET_ZERO_POS) / SERVO_UNITS_PER_DEGREE;
        double rangeLowDeg = Math.min(angleAtMinPos, angleAtMaxPos);
        double rangeHighDeg = Math.max(angleAtMinPos, angleAtMaxPos);

        // Reference angle to keep a wrapped target on the same side as the previous command.
        double referenceAngle;
        if (!Double.isNaN(previousTargetServoPos)) {
            referenceAngle = (previousTargetServoPos - TURRET_ZERO_POS) / SERVO_UNITS_PER_DEGREE;
        } else if (!Double.isNaN(cachedServoPos)) {
            referenceAngle = (cachedServoPos - TURRET_ZERO_POS) / SERVO_UNITS_PER_DEGREE;
        } else {
            referenceAngle = angle;
        }

        double chosenAngle;
        double kMin = Math.ceil((rangeLowDeg - angle - 1e-9) / 360.0);
        double kMax = Math.floor((rangeHighDeg - angle + 1e-9) / 360.0);
        if (kMin <= kMax) {
            // Pick the reachable 360-degree equivalent closest to the reference angle.
            double k = Math.rint((referenceAngle - angle) / 360.0);
            k = Math.max(kMin, Math.min(kMax, k));
            chosenAngle = angle + 360.0 * k;
        } else {
            // No equivalent angle is reachable (turret travel < 360 deg): take the nearer end.
            double distanceToLow = Math.abs(Math.IEEEremainder(angle - rangeLowDeg, 360.0));
            double distanceToHigh = Math.abs(Math.IEEEremainder(angle - rangeHighDeg, 360.0));
            chosenAngle = distanceToHigh < distanceToLow ? rangeHighDeg : rangeLowDeg;
        }

        double targetPos = TURRET_ZERO_POS + chosenAngle * SERVO_UNITS_PER_DEGREE;
        return Range.clip(targetPos, minPos, maxPos);
    }

    public void setMode(Mode mode) {
        this.mode = mode;
    }

    public Command setModeCommand(Mode mode) {
        return new InstantCommand(() -> setMode(mode), this);
    }

    public Mode getMode() {
        return mode;
    }

    public double distanceToGoal(double xPosition, double yPosition) {
        return Math.hypot(goalX() - xPosition, goalY() - yPosition);
    }

}
