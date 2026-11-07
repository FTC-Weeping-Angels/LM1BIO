package org.firstinspires.ftc.teamcode.Config;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Shooter;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Control.KalmanFilter;
import org.firstinspires.ftc.teamcode.Control.LookUpTable;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.RobotConstants;

import java.util.List;

public class MetaRobot {
    public Drivetrain drivetrain;
    public Intake intake;
    public Shooter shooter;
    public Turret turret;
    public LookUpTable storage;
    public KalmanFilter kf;

    private final GoBildaPinpointDriver pinpoint;
    private final List<LynxModule> allHubs;
    private final Alliance alliance;

    private Pose fusionPose;
    private Pose odomPose;
    private Pose trackPose;
    private Pose goalPose;
    private boolean targetingGardenHive;
    private boolean customGoalPose;
    private boolean sotm;
    private boolean kfStatus;
    private double xOffset;
    private double yOffset;
    private double appliedFlightTimeSec;
    private double distanceToGoal;

    public MetaRobot(HardwareMap hardwareMap, Alliance alliance, Pose startPose) {
        this.alliance = alliance;
        drivetrain = new Drivetrain();
        drivetrain.init(hardwareMap);
        storage = new LookUpTable();
        kf = new KalmanFilter(startPose, RobotConstants.KALMAN_Q, RobotConstants.KALMAN_R);
        shooter = new Shooter(hardwareMap, storage);
        turret = new Turret(hardwareMap, 0, RobotConstants.ENCODER_WRAP_OFFSET_DEG);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        fusionPose = startPose;
        odomPose = startPose;
        targetingGardenHive = false;
        refreshGoalPoseFromConstants();
        trackPose = goalPose;
    }

    public Pose getFusionPose() {
        return fusionPose;
    }

    public void sotmOn() {
        sotm = true;
    }

    public void sotmOff() {
        sotm = false;
    }

    public void kfOn() {
        kfStatus = true;
    }

    public void kfOff() {
        kfStatus = false;
    }

    public Pose getTrackPose() {
        return trackPose;
    }

    public double getAppliedFlightTimeSec() {
        return appliedFlightTimeSec;
    }

    public double getDistanceToGoal() {
        return distanceToGoal;
    }

    public boolean getSOTM() {
        return sotm;
    }

    public void clearCache() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    public double round(double x) {
        return Math.round(x * 100.0) / 100.0;
    }

    public Pose getGoalPose() {
        return goalPose;
    }

    /** Sets a custom field target until switchGoal() selects one of the configured hives. */
    public void setGoalPose(Pose goalPose) {
        this.goalPose = goalPose;
        this.trackPose = goalPose;
        customGoalPose = true;
    }

    public String getTargetName() {
        if (customGoalPose) {
            return alliance + " CUSTOM GOAL";
        }
        return alliance + (targetingGardenHive ? " GARDEN HIVE" : " HP HIVE");
    }

    /** Switches between the HP Hive and Garden Hive coordinates in RobotConstants. */
    public void switchGoal() {
        setTargetGardenHive(!targetingGardenHive);
    }

    public void setTargetGardenHive(boolean targetGardenHive) {
        targetingGardenHive = targetGardenHive;
        customGoalPose = false;
        refreshGoalPoseFromConstants();
    }

    private void refreshGoalPoseFromConstants() {
        if (targetingGardenHive) {
            goalPose = new Pose(RobotConstants.GARDEN_HIVE_X, RobotConstants.GARDEN_HIVE_Y);
        } else {
            goalPose = new Pose(RobotConstants.HP_HIVE_X, RobotConstants.HP_HIVE_Y);
        }
    }

    public void resetPosAndIMU() {
        pinpoint.resetPosAndIMU();
    }

    public void update(Pose pose) {
        odomPose = pose;

        if (kfStatus) {
            // The project currently has no vision pose source wired into MetaRobot, so this
            // filter can only propagate odometry until an external measurement is supplied.
            kf.predict(pose);
            fusionPose = kf.getFusionPose(odomPose.heading());
            xOffset = fusionPose.x() - odomPose.x();
            yOffset = fusionPose.y() - odomPose.y();
        } else {
            fusionPose = new Pose(odomPose.x() + xOffset, odomPose.y() + yOffset,
                    odomPose.heading());
        }

        if (!customGoalPose) {
            refreshGoalPoseFromConstants();
        }

        // Account for the turret's physical offset from the robot center.
        double cos = Math.cos(fusionPose.heading());
        double sin = Math.sin(fusionPose.heading());
        double turretFieldX = fusionPose.x()
                + (RobotConstants.TURRET_X_OFFSET * cos - RobotConstants.TURRET_Y_OFFSET * sin);
        double turretFieldY = fusionPose.y()
                + (RobotConstants.TURRET_X_OFFSET * sin + RobotConstants.TURRET_Y_OFFSET * cos);

        double staticDx = goalPose.x() - turretFieldX;
        double staticDy = goalPose.y() - turretFieldY;
        double staticDistance = Math.hypot(staticDx, staticDy);
        boolean distanceInSotmRange = staticDistance >= RobotConstants.SOTM_MIN_DISTANCE_IN
                && staticDistance <= RobotConstants.SOTM_MAX_DISTANCE_IN;

        appliedFlightTimeSec = 0;
        if (sotm && distanceInSotmRange) {
            double flightTime = storage.getTime(staticDistance);
            appliedFlightTimeSec = flightTime;
            // Pinpoint reports field-relative X/Y velocity in the requested distance unit per second.
            double velocityX = pinpoint.getVelX(DistanceUnit.INCH);
            double velocityY = pinpoint.getVelY(DistanceUnit.INCH);
            trackPose = new Pose(
                    goalPose.x() - velocityX * flightTime,
                    goalPose.y() - velocityY * flightTime,
                    goalPose.heading());
        } else {
            trackPose = goalPose;
        }

        double dx = trackPose.x() - turretFieldX;
        double dy = trackPose.y() - turretFieldY;
        distanceToGoal = Math.hypot(dx, dy);

        double voltage = 12.0;
        if (!allHubs.isEmpty()) {
            voltage = allHubs.get(0).getInputVoltage(VoltageUnit.VOLTS);
        }

        shooter.update(distanceToGoal, voltage);
        turret.update(dx, dy, fusionPose.heading(),
                pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS), voltage);
    }
}
