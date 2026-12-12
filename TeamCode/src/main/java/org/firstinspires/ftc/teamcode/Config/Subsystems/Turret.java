
package org.firstinspires.ftc.teamcode.Config.Subsystems;

import static java.lang.Math.PI;

import android.util.Pair;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;

@Config
public class Turret extends SubsystemBase {
    public static double MANUAL_TARGET_ANGLE_DEG = 0;

    private Servo s1, s2;

    Mode mode = Mode.fixed;
    LookUpTable timeDistthing = new LookUpTable();

    //TODO: Add turret offsets for driver 2 to update in tele

    public static double p = 0.023, maxDelta;
    /** Maximum commanded servo-position change per second (normalized 0.0–1.0 servo units). */
    public static double MAX_SERVO_RATE_UNITS_PER_SECOND = 1.45;
    /** Servo position jump used to recognize a command crossing the turret's wrap boundary. */
    public static double TURRET_WRAP_POSITION_JUMP_THRESHOLD = 0.8;

    private double servoUnitsPerDegree = 1.0 / 368;
    private final ElapsedTime servoRateTimer = new ElapsedTime();

    // Keep the existing target selector and aiming math; source both goals from constants.
    private Pair<Double, Double> hpHiveGoal = new Pair<>(
            RobotConstants.HP_HIVE_X, RobotConstants.HP_HIVE_Y);
    private Pair<Double, Double> gardenHiveGoal = new Pair<>(
            RobotConstants.GARDEN_HIVE_X, RobotConstants.GARDEN_HIVE_Y);
    private Pair<Double, Double> pose;
    private double headingDeg = 0, targetDeg = 0, odoTarget = 0, turretAngle = 0, error = 0, trueTarget = 0, ltd = 0;

    public enum Mode {
        fixed,
        odo,
        sotm,
        limelight
    }

    // Aim-point shift added to the Pedro hive target (inches, field frame) - not a robot-relative turret offset.
    private double xOffset = 0, yOffset = 0;
    private double aimOffsetDeg = 0;

    // SOTM velocity inputs (Pedro field-centric inches/second).
    private double velocityX = 0, velocityY = 0;
    private double flightTimeSec = 0;

    public void setAimPointOffset(double xOffset, double yOffset) {
        this.xOffset = xOffset; this.yOffset = yOffset;
    }

    public void adjustAimOffsetDeg(double deltaDeg) {
        aimOffsetDeg += deltaDeg;
    }

    public double getAimOffsetDeg() {
        return aimOffsetDeg;
    }

    public void setSotmVelocity(double velocityX, double velocityY) {
        this.velocityX = velocityX; this.velocityY = velocityY;
    }

    public void setSotmFlightTime(double hypotnuse) {
        this.flightTimeSec = Math.max(0, timeDistthing.getTime(hypotnuse));
    }

    public double getSotmFlightTime() {
        return flightTimeSec;
    }

    private boolean targetingHpHive = false;
    public void setTargetDegrees(double targetDegrees) {
        targetDeg = targetDegrees;
    }

    public void setTargetingHpHive(boolean targetingHpHive) {
        this.targetingHpHive = targetingHpHive;
    }

    public boolean isTargetingHpHive() {
        return targetingHpHive;
    }

    public String getTargetName() {
        return targetingHpHive ? "HP Hive" : "Garden Hive";
    }

    public double getOffset() {
        return offset;
    }

    public double getServoPosition() {
        return cachedServoPos;
    }

    public Turret(HardwareMap hardwareMap, boolean targetingHpHive) {
        s1 = hardwareMap.servo.get("servo1");
        s2 = hardwareMap.servo.get("servo2");

        this.targetingHpHive = targetingHpHive;
        cachedServoPos = s1.getPosition();
        servoRateTimer.reset();
    }

    /**
     * Inputs are Pedro-frame: pose = (x, y) inches, headingDeg = CCW from +X. HP/Garden targets
     * (RobotConstants) are Pedro too, so no field conversion happens here. The field-bearing
     * atan2(dy, dx) minus robot heading is a CCW-positive field-frame angle; the clockwise-positive
     * mechanical sign is handled at the servo boundary (INVERT / setAngle).
     */
    public void setPose(Pair<Double, Double> pose, double headingDeg) {
        this.pose = pose;
        if (Math.signum(headingDeg) < 0) {
            this.headingDeg = 360+headingDeg;
        } else {
            this.headingDeg = headingDeg;
        }
    }

    public double offset = 0;
    public double faroffset = 0 + offset;


    public double closeoffset = 0 + offset;





    public double secondaryoffsert = 3.3;

    public void setOffset(double offset) {
        this.offset = offset;
    }

    public void update() {

        switch (mode) {
            case odo:
                if (targetingHpHive) {
                    odoTarget = Math.atan2(
                            ((hpHiveGoal.second+yOffset) - pose.second), ((hpHiveGoal.first+xOffset) - pose.first)
                    );
                } else {
                    odoTarget = Math.atan2(
                            ((gardenHiveGoal.second+yOffset) - pose.second),((gardenHiveGoal.first+xOffset) - pose.first)
                    );
                }

                targetDeg = Math.toDegrees(odoTarget)-headingDeg + 180;
                break;
            case sotm:
                double goalX = targetingHpHive ? hpHiveGoal.first+xOffset : gardenHiveGoal.first+xOffset;
                double goalY = targetingHpHive ? hpHiveGoal.second+yOffset : gardenHiveGoal.second+yOffset;
                setSotmFlightTime(Math.hypot(goalY - pose.second, goalX - pose.first));
                double predictedGoalX = goalX - velocityX*flightTimeSec;
                double predictedGoalY = goalY - velocityY*flightTimeSec;
                odoTarget = Math.atan2(predictedGoalY-pose.second, predictedGoalX-pose.first);
                targetDeg = Math.toDegrees(odoTarget)-headingDeg + 180;
                break;

            case fixed:
                break;
        }


        setAngle(targetDeg + closeoffset + faroffset + aimOffsetDeg);//`180` is rotating the turret by 180deg forward.
    }


    public void faroffset(){
        faroffset = offset +1;
        closeoffset = 0;
    }

    public void closeoffset(){
        faroffset = 0;
        closeoffset = 3+offset;
    }


    public Command autoTurretAngle(double angle) {
        return new InstantCommand(() -> setTargetDegrees(angle));
    }

    public double getTargetAngle() {
        return targetDeg;
    }

    public double getOdoTarget() {
        return odoTarget;
    }

    public double getError() {
        return error;
    }

    public double getTurretAngle() {
        return turretAngle;
    }

    public double getCalculatedAngleByPosition() {
        return Math.toDegrees(odoTarget);
    }

    private double pos = 0;

    public static final double servoCacheTolerance = 0.001; // ~0.32 deg
    private double cachedServoPos = Double.NaN;

    private double posTemp = 0;
    private double previousTargetServoPos = Double.NaN;
    private boolean wrapping = false;

    public boolean isWrapping() {
        return wrapping;
    }

    private void setAngle(double angle) {
        posTemp = interpolateAngle(angle);
        if (Double.isNaN(posTemp)) return;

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

        if (Math.abs(nextPosition - cachedServoPos) > servoCacheTolerance) {
            s1.setPosition(nextPosition);
            s2.setPosition(nextPosition);

            cachedServoPos = nextPosition;
        }
        if (wrapping && Math.abs(posTemp - cachedServoPos) <= servoCacheTolerance) {
            wrapping = false;
        }
    }


    public void invalidateServoCache() {
        cachedServoPos = Double.NaN;
    }

    private double interpolateAngle(double angle) {
        double inputAngle = AngleUnit.normalizeDegrees(angle) + closeoffset;

        inputAngle = Range.clip(inputAngle, -170.7 + closeoffset, 197.7 + closeoffset);
//-170.7 / 197.7
        double initialPos = servoUnitsPerDegree * inputAngle;

        return pos = 0.5 + initialPos;
    }


    public void setMode(Mode mode) {
        this.mode = mode;
    }

    public double distanceToGoal(double xPosition, double yPosition) {
        if (targetingHpHive) {
            return Math.hypot(((hpHiveGoal.first+xOffset)-xPosition), ((hpHiveGoal.second+yOffset)-yPosition));
        } else {
            return Math.hypot(((gardenHiveGoal.first+xOffset)-xPosition), ((gardenHiveGoal.second+yOffset)-yPosition));
        }
    }

    public void incrementOffset(boolean up) {
        offset = up ? offset + 2 : offset - 2;
    }

}
