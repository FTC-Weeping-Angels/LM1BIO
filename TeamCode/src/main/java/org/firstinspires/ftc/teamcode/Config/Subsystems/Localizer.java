package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Config.HardwareConfig;
import org.firstinspires.ftc.teamcode.Util.CustomMaths;

import java.util.ArrayList;
import java.util.List;

/**
 * Field localization: GoBilda Pinpoint odometry + Limelight AprilTag vision in Pedro coordinates
 * (inches, radians, heading 0 = +X, CCW positive). Pinpoint hardware is configured lazily so a
 * vision-only user does not reconfigure a Pinpoint already owned by Pedro.
 *
 * <p>Limelight reports the FTC centered field frame; it is converted once here via
 * {@link CustomMaths}. The camera starts lazily on first vision use and is stopped by
 * {@link #stop()} during OpMode cleanup.
 *
 * <p>Every state-changing operation has a direct method and a matching {@code ...Command()}
 * factory so both normal and command-based OpModes have the same capabilities.
 */
public class Localizer {
    /** Tags from the allowed set that indicate the HIVE is tipped. */
    public static int TIPPED_MIN_TAGS = 2;
    /** Max parsed-result age accepted as usable. */
    public static long MAX_STALENESS_MS = 100;

    private final GoBildaPinpointDriver pinpoint;
    private final Limelight3A limelight;

    private boolean pinpointConfigured;
    private boolean startFromPinpointPose;
    private boolean hasStartPose;
    private double startX;
    private double startY;
    private double startHeadingRad;
    private boolean pinpointReset;
    private boolean startPoseSet;
    private boolean ready;

    private boolean pipelineConfigured;
    private boolean active;
    private double camX;
    private double camY;
    private double camYaw;

    public Localizer(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, HardwareConfig.PINPOINT_NAME);
        limelight = hardwareMap.get(Limelight3A.class, HardwareConfig.LIMELIGHT_NAME);
    }

    private void ensurePinpointConfigured() {
        if (pinpointConfigured) {
            return;
        }
        pinpoint.setEncoderResolution(HardwareConfig.PINPOINT_POD);
        pinpoint.setEncoderDirections(HardwareConfig.PINPOINT_X_DIRECTION, HardwareConfig.PINPOINT_Y_DIRECTION);
        pinpoint.setOffsets(HardwareConfig.PINPOINT_X_OFFSET_IN, HardwareConfig.PINPOINT_Y_OFFSET_IN,
                DistanceUnit.INCH);
        pinpointConfigured = true;
    }

    /** When true, {@link #initLoop()} keeps whatever pose Pinpoint already holds. */
    public void setStartFromPinpoint(boolean keepExistingPose) {
        startFromPinpointPose = keepExistingPose;
    }

    public Command setStartFromPinpointCommand(boolean keepExistingPose) {
        return new InstantCommand(() -> setStartFromPinpoint(keepExistingPose));
    }

    /** Explicit Pedro-frame start pose (inches, radians). */
    public void setStartPose(double x, double y, double headingRad) {
        startX = x;
        startY = y;
        startHeadingRad = headingRad;
        hasStartPose = true;
    }

    public Command setStartPoseCommand(double x, double y, double headingRad) {
        return new InstantCommand(() -> setStartPose(x, y, headingRad));
    }

    /** Call every init-loop iteration; resets/writes the start pose once when configured. */
    public void initLoop() {
        ensurePinpointConfigured();
        if (!pinpointReset) {
            if (!startFromPinpointPose && hasStartPose) {
                pinpoint.resetPosAndIMU();
            }
            pinpointReset = true;
        }
        pinpoint.update();
        if (!startPoseSet && pinpoint.getLoopTime() > 0) {
            if (!startFromPinpointPose && hasStartPose) {
                setPose(startX, startY, startHeadingRad);
                pinpoint.update();
            }
            startPoseSet = true;
            ready = true;
        }
    }

    public Command initLoopCommand() {
        return new InstantCommand(this::initLoop);
    }

    public void update() {
        ensurePinpointConfigured();
        pinpoint.update();
    }

    public Command updateCommand() {
        return new InstantCommand(this::update);
    }

    /** Pose inputs are Pedro coordinates: inches, radians. */
    public void setPose(double x, double y, double headingRad) {
        ensurePinpointConfigured();
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, headingRad));
    }

    public Command setPoseCommand(double x, double y, double headingRad) {
        return new InstantCommand(() -> setPose(x, y, headingRad));
    }

    public boolean isReady() {
        return ready;
    }

    /** Pinpoint pose in Pedro coordinates (inches, radians). */
    public Pose getPose() {
        return new Pose(getX(), getY(), getHeading());
    }

    public double getX() {
        return pinpoint.getPosX(DistanceUnit.INCH);
    }

    public double getY() {
        return pinpoint.getPosY(DistanceUnit.INCH);
    }

    public double getHeading() {
        return pinpoint.getHeading(AngleUnit.RADIANS);
    }

    public double getVelocityXInchesPerSecond() {
        return pinpoint.getVelX(DistanceUnit.INCH);
    }

    public double getVelocityYInchesPerSecond() {
        return pinpoint.getVelY(DistanceUnit.INCH);
    }

    public double getAngularVelocity() {
        return pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }

    /** Starts the camera if needed; safe to call repeatedly. */
    public void start() {
        ensureActive();
    }

    public Command startCommand() {
        return new InstantCommand(this::start);
    }

    /** Pauses polling without shutting down the camera. */
    public void pause() {
        limelight.pause();
        active = false;
    }

    public Command pauseCommand() {
        return new InstantCommand(this::pause);
    }

    /** Stops the camera/executor. Call from OpMode cleanup. */
    public void stop() {
        limelight.stop();
        active = false;
        pipelineConfigured = false;
    }

    public Command stopCommand() {
        return new InstantCommand(this::stop);
    }

    private boolean ensureActive() {
        if (!pipelineConfigured) {
            if (!limelight.pipelineSwitch(HardwareConfig.APRILTAG_PIPELINE)) {
                return false;
            }
            pipelineConfigured = true;
        }
        if (!active) {
            limelight.start();
            active = true;
        }
        return true;
    }

    /** Camera pose relative to robot center: x forward, y left, yaw CCW, in inches/degrees. */
    public void setCameraPose(double xIn, double yIn, double yawDeg) {
        camX = xIn;
        camY = yIn;
        camYaw = yawDeg;
    }

    public Command setCameraPoseCommand(double xIn, double yIn, double yawDeg) {
        return new InstantCommand(() -> setCameraPose(xIn, yIn, yawDeg));
    }

    /** Reads a fresh frame for tag/tip checks without blocking HTTP orientation updates. */
    public Snapshot pollTags() {
        if (!ensureActive()) {
            return new Snapshot(null);
        }
        return new Snapshot(limelight.getLatestResult());
    }

    /** Updates robot orientation then reads a fresh frame for pose solves. */
    public Snapshot pollPose(double robotHeadingRad) {
        if (!ensureActive()) {
            return new Snapshot(null);
        }
        limelight.updateRobotOrientation(limelightFieldHeadingDeg(robotHeadingRad) + camYaw);
        return new Snapshot(limelight.getLatestResult());
    }

    /** True when the HIVE is tipped in a fresh frame. Polls the camera once. */
    public boolean isTipped(int... allowedIds) {
        return isTipped(pollTags(), allowedIds);
    }

    public boolean isTipped(Snapshot snapshot, int... allowedIds) {
        if (snapshot == null || !snapshot.isUsable()) {
            return false;
        }
        return snapshot.getTagCount(allowedIds) >= TIPPED_MIN_TAGS;
    }

    public int getTagCount(Snapshot snapshot, int... allowedIds) {
        return snapshot == null ? 0 : snapshot.getTagCount(allowedIds);
    }

    public List<Integer> getTagIds(Snapshot snapshot, int... allowedIds) {
        return snapshot == null ? new ArrayList<Integer>() : snapshot.getTagIds(allowedIds);
    }

    public int getBotposeTagCount(Snapshot snapshot) {
        return snapshot == null || snapshot.result == null ? 0 : snapshot.result.getBotposeTagCount();
    }

    public boolean isResultValid(Snapshot snapshot) {
        return snapshot != null && snapshot.result != null && snapshot.result.isValid();
    }

    public boolean hasMt2Result(Snapshot snapshot) {
        return snapshot != null && snapshot.result != null && snapshot.isUsable() && snapshot.hasMt2();
    }

    public long getResultAgeMs(Snapshot snapshot) {
        return snapshot == null || snapshot.result == null ? -1 : snapshot.result.getStaleness();
    }

    public int getLastPipelineIndex(Snapshot snapshot) {
        return snapshot == null || snapshot.result == null ? -1 : snapshot.result.getPipelineIndex();
    }

    /**
     * Read-test pose in Pedro (inches, radians), or null. Position comes from MT2 and heading from
     * MT1. Requires a usable frame with a botpose tag count and a real MT2 solve.
     */
    public Pose getPedroPose(Snapshot snapshot, double robotHeadingRad) {
        if (snapshot == null || snapshot.result == null || !snapshot.isUsable()) {
            return null;
        }
        LLResult result = snapshot.result;
        if (result.getBotposeTagCount() == 0 || !snapshot.hasMt2()) {
            return null;
        }
        Pose3D mt2 = result.getBotpose_MT2();
        Pose3D mt1 = result.getBotpose();
        if (mt2 == null || mt1 == null) {
            return null;
        }

        double ftcHeadingRad = Math.toRadians(mt1.getOrientation().getYaw(AngleUnit.DEGREES) - camYaw);
        Pose2d h = CustomMaths.fieldToPedro(new Pose2d(0, 0, ftcHeadingRad));
        Pose p = mt2ToPedro(mt2, robotHeadingRad);
        return new Pose(p.x(), p.y(), AngleUnit.normalizeRadians(h.getHeading()));
    }

    /** Converts an MT2 position to a Pedro pose with the given heading in radians. */
    private Pose mt2ToPedro(Pose3D mt2, double pedroHeadingRad) {
        Position pos = mt2.getPosition().toUnit(DistanceUnit.INCH);

        double ftcHeadingRad = Math.toRadians(limelightFieldHeadingDeg(pedroHeadingRad));
        double c = Math.cos(ftcHeadingRad);
        double s = Math.sin(ftcHeadingRad);
        double x = pos.x - (camX * c - camY * s);
        double y = pos.y - (camX * s + camY * c);

        Pose2d p = CustomMaths.fieldToPedro(new Pose2d(x, y, pedroHeadingRad + Math.PI / 2));
        return new Pose(p.getX(), p.getY(), AngleUnit.normalizeRadians(p.getHeading()));
    }

    /** Converts a Pedro heading in radians to Limelight's FTC-centered field heading in degrees. */
    private double limelightFieldHeadingDeg(double pedroHeadingRad) {
        Pose2d ftc = CustomMaths.pedroToField(new Pose2d(0, 0, pedroHeadingRad));
        return AngleUnit.normalizeDegrees(Math.toDegrees(ftc.getHeading()));
    }

    public void debugTelemetry(Telemetry tel, Snapshot snapshot, int... allowedIds) {
        tel.addLine("Limelight:");
        tel.addData("Tags seen: ", getTagCount(snapshot));
        tel.addData("Tags used (botpose): ", getBotposeTagCount(snapshot));
        tel.addData("Tag IDs: ", getTagIds(snapshot));
        if (allowedIds != null && allowedIds.length > 0) {
            tel.addData("Tags allowed: ", getTagCount(snapshot, allowedIds));
            tel.addData("Allowed IDs seen: ", getTagIds(snapshot, allowedIds));
        }
        tel.addData("Valid / MT2: ", isResultValid(snapshot) + " / " + hasMt2Result(snapshot));
        tel.addData("Pipeline / age (ms): ", getLastPipelineIndex(snapshot) + " / " + getResultAgeMs(snapshot));
        tel.addLine();
    }

    private static boolean isAllowed(int id, int[] allowedIds) {
        if (allowedIds == null || allowedIds.length == 0) {
            return true;
        }
        for (int allowed : allowedIds) {
            if (allowed == id) {
                return true;
            }
        }
        return false;
    }

    /** One Limelight frame; derive tag/tip/pose queries from this snapshot. */
    public static final class Snapshot {
        private final LLResult result;

        private Snapshot(LLResult result) {
            this.result = result;
        }

        public boolean isUsable() {
            return result != null
                    && result.isValid()
                    && result.getPipelineIndex() == HardwareConfig.APRILTAG_PIPELINE
                    && result.getStaleness() <= MAX_STALENESS_MS;
        }

        public int getTagCount(int... allowedIds) {
            if (result == null || result.getFiducialResults() == null) {
                return 0;
            }
            if (allowedIds == null || allowedIds.length == 0) {
                return result.getFiducialResults().size();
            }
            int count = 0;
            for (LLResultTypes.FiducialResult r : result.getFiducialResults()) {
                if (isAllowed(r.getFiducialId(), allowedIds)) {
                    count++;
                }
            }
            return count;
        }

        public List<Integer> getTagIds(int... allowedIds) {
            List<Integer> ids = new ArrayList<>();
            if (result == null || result.getFiducialResults() == null) {
                return ids;
            }
            for (LLResultTypes.FiducialResult r : result.getFiducialResults()) {
                if (isAllowed(r.getFiducialId(), allowedIds)) {
                    ids.add(r.getFiducialId());
                }
            }
            return ids;
        }

        private boolean hasMt2() {
            if (result == null || result.getBotpose_MT2() == null) {
                return false;
            }
            Position pos = result.getBotpose_MT2().getPosition();
            if (pos.x != 0 || pos.y != 0 || pos.z != 0) {
                return true;
            }
            for (double sd : result.getStddevMt2()) {
                if (sd != 0) {
                    return true;
                }
            }
            return false;
        }
    }
}
