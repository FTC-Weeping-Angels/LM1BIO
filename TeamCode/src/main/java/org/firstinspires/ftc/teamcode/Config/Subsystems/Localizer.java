package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Util.CustomMaths;

import java.util.ArrayList;
import java.util.List;

/**
 * Field frame: PedroPathing (origin bottom-left, +X right, +Y up, heading 0 = +X, CCW positive,
 * inches, radians).
 * <ul>
 *   <li>Pinpoint is read and written in Pedro coordinates directly (no conversion).</li>
 *   <li>Limelight reports in the FTC centered field frame; it is converted to Pedro exactly once,
 *       here, via {@link CustomMaths#fieldToPedro}. Everything that leaves this class is Pedro.</li>
 * </ul>
 * Pinpoint hardware config must stay identical to pedro/Constants.java localizerConfig.
 */
@Config
public class Localizer {
    // Start pose in Pedro coordinates (inches, degrees).
    public static final double START_X_IN = 15, START_Y_IN = 92.1, START_HEADING_DEG = -90;

    /**
     * TIP DETECTION: tags from the allowed set that mean the HIVE is tipped: more than one CELL
     * face is visible, i.e. the cluster no longer reads as a single face. Dashboard-tunable.
     */
    public static int TIPPED_MIN_TAGS = 2;

    private final CustomMaths maths = new CustomMaths();
    private boolean startPoseSet = false;
    private boolean pinpointReset = false;
    /** When true, initLoop() keeps whatever pose Pinpoint already holds instead of START_*. */
    private boolean startFromPinpointPose = false;

    private GoBildaPinpointDriver pinpoint;
    private double appliedPinpointXOffsetIn = Double.NaN;
    private double appliedPinpointYOffsetIn = Double.NaN;
    private Limelight3A limelight;
    public boolean pinpointReady = false;
    private int currentPipeline = 9;
    // TODO: add this if I can pause and continue instead of start and stop
    private boolean limelightActive = false;
    // Most recent frame read by pollResult(), and the AprilTag count in it (pipeline-agnostic).
    private LLResult lastResult;
    private int lastTagCount = 0;

    private double camX, camY, camYaw; //camera pose relative to robot center (inches, degrees)

    public Localizer(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setOffsets(3.1982,-6.7594, DistanceUnit.INCH);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(9); // your AprilTag pipeline index: Default: ALL
        limelight.start();
        limelight.pause();
    }

    /**
     * Selects where the first {@link #initLoop()} gets its start pose. Call before the first
     * {@link #initLoop()}; after that both branches are already latched.
     *
     * <ul>
     *   <li>{@code false} (default): reset Pinpoint and write {@link #START_X_IN},
     *       {@link #START_Y_IN}, {@link #START_HEADING_DEG}.</li>
     *   <li>{@code true}: keep the pose Pinpoint is already holding, i.e. start where the last run
     *       left off. Pinpoint keeps counting through the end-of-auto glide and survives the
     *       OpMode switch (nothing resets it on construction), and Pedro writes its pose into
     *       Pinpoint in Pedro coordinates, so no conversion is needed here.</li>
     * </ul>
     */
    public void setStartFromPinpoint(boolean keepExistingPose) {
        startFromPinpointPose = keepExistingPose;
    }

    /**
     * Call every init-loop iteration. Resets Pinpoint once and assigns the start pose once (see
     * {@link #setStartFromPinpoint(boolean)} for where that pose comes from).
     */
    public void initLoop() {
        if (!pinpointReset) {
            if (!startFromPinpointPose) {
                pinpoint.resetPosAndIMU();
            }
            pinpointReset = true;
        }
        pinpoint.update();
        if (!startPoseSet && pinpoint.getLoopTime() > 0) {
            if (!startFromPinpointPose) {
                setPose(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG)); // Pedro frame
                pinpoint.update();
            }
            // startFromPinpointPose: Pinpoint already holds the pose to start from (Pedro inches /
            // radians), so there is nothing to write.
            startPoseSet = true;
            pinpointReady = true;
        }
    }

    public void update() {
        pinpoint.update();
    }

    /** Pose inputs are Pedro coordinates: inches, radians. */
    public void setPose(double x, double y, double headingRad) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, headingRad));
    }

    public void LLoffset(double x, double y, double yaw) {
        camX = x; camY = y; camYaw = yaw;
    }

    /** Limelight's expected field heading (FTC centered frame) in degrees, from Pedro heading. */
    private double limelightFieldHeadingDeg() {
        Pose2d ftc = maths.pedroToField(new Pose2d(0, 0, getHeading()));
        return AngleUnit.normalizeDegrees(Math.toDegrees(ftc.getHeading()));
    }

    /** Starts the Limelight if it is not already running (it is paused in the constructor). */
    private void ensureActive() {
        if (!limelightActive) {
            limelight.start();
            limelightActive = true;
        }
    }

    /**
     * Polls the Limelight, caches the frame and its AprilTag count, and returns it unless the
     * frame is unusable (invalid, wrong pipeline, stale). No pose-solver filtering happens here.
     */
    private LLResult pollResult() {
        ensureActive();
        limelight.updateRobotOrientation(limelightFieldHeadingDeg() + camYaw);

        lastResult = limelight.getLatestResult();
        // Cached before the filters below, so the count survives a rejected pose.
        lastTagCount = (lastResult == null || lastResult.getFiducialResults() == null)
                ? 0 : lastResult.getFiducialResults().size();

        if (lastResult == null || !lastResult.isValid() || lastResult.getPipelineIndex() != currentPipeline
                || lastResult.getStaleness() > 100) {
            return null;
        }
        return lastResult;
    }

    /** Frame that also carries a MegaTag1 botpose solve (read-test pose only). */
    private LLResult validResult() {
        LLResult result = pollResult();
        return (result == null || result.getBotposeTagCount() == 0) ? null : result;
    }

    /** MT2 position -> Pedro Pose (inches), with the given heading (radians, Pedro) attached. */
    private Pose mt2ToPedro(Pose3D mt2, double pedroHeadingRad) {
        // 1. position in inches (FTC SDK unit conversion), FTC centered field frame
        Position pos = mt2.getPosition().toUnit(DistanceUnit.INCH);

        // 2. camera mounting correction, in the FTC frame (camX/camY default to 0; leave at 0
        //    if the camera pose is already configured in the Limelight UI, or it is applied twice)
        double ftcHeadingRad = Math.toRadians(limelightFieldHeadingDeg());
        double c = Math.cos(ftcHeadingRad), s = Math.sin(ftcHeadingRad);
        double x = pos.x - (camX * c - camY * s);
        double y = pos.y - (camX * s + camY * c);

        // 3. the one FTC -> Pedro conversion (heading below is passed through the same transform)
        Pose2d p = maths.fieldToPedro(new Pose2d(x, y, pedroHeadingRad + Math.PI / 2));
        return new Pose(p.getX(), p.getY(), AngleUnit.normalizeRadians(p.getHeading()));
    }

    /**
     * True when the frame contains a real MegaTag2 solve. The SDK returns a zero pose (never null)
     * when botpose_orb is absent, so null checks alone are not enough. A genuine pose at the field
     * origin still reports non-zero MT2 standard deviations.
     */
    private static boolean hasMt2(LLResult result) {
        Position pos = result.getBotpose_MT2().getPosition();
        if (pos.x != 0 || pos.y != 0 || pos.z != 0) return true;
        for (double sd : result.getStddevMt2()) {
            if (sd != 0) return true;
        }
        return false;
    }

    /**
     * MT2 only: applies the Limelight MegaTag2 position (converted to Pedro) to Pinpoint and keeps
     * Pinpoint's own heading. MT2's yaw is the heading fed to the Limelight, so using it would be
     * circular. Returns false when the frame has no usable MT2 solve.
     */
    public boolean relocalize() {
        LLResult result = pollResult();
        if (result == null || !hasMt2(result)) return false;

        Pose p = mt2ToPedro(result.getBotpose_MT2(), getHeading());
        setPose(p.x(), p.y(), getHeading());
        return true;
    }

    /** True when the most recent frame carried a usable MegaTag2 solve. */
    public boolean hasMt2Result() {
        return lastResult != null && hasMt2(lastResult);
    }

    /**
     * Read-test pose in Pedro (inches, radians), or null. Position from MT2; heading from MT1
     * (independent of Pinpoint). Not used by relocalize().
     */
    public Pose getLimelightPose() {
        ensureActive();
        LLResult result = validResult();
        if (result == null) return null;
        Pose3D mt2 = result.getBotpose_MT2();
        Pose3D mt1 = result.getBotpose();
        if (mt2 == null || mt1 == null) return null;

        double ftcHeadingRad = Math.toRadians(mt1.getOrientation().getYaw(AngleUnit.DEGREES) - camYaw);
        Pose2d h = maths.fieldToPedro(new Pose2d(0, 0, ftcHeadingRad));
        Pose p = mt2ToPedro(mt2, getHeading());
        return new Pose(p.x(), p.y(), AngleUnit.normalizeRadians(h.getHeading()));
    }

    /** Pinpoint pose in Pedro coordinates (inches, radians). */
    public Pose getPose() {
        return new Pose(getX(), getY(), getHeading());
    }

    public void setPipeline(int index) {
        if (index == currentPipeline) return;
        limelight.pipelineSwitch(index);
        currentPipeline = index;
    }

    public int getPipeline() {return limelight.getStatus().getPipelineIndex();}

    /**
     * True when {@code id} passes the allowed-ID filter. A null or empty filter allows every tag.
     */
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

    /**
     * AprilTags in the most recent Limelight frame, with no pipeline-index or pose-validity filter.
     * The frame is the one read by {@link #pollResult()}, so call {@link #relocalize()} or
     * {@link #getLimelightPose()} first; a non-AprilTag pipeline reports no fiducials and yields 0.
     * Returns 0 when nothing is visible or no frame has been read yet.
     *
     * @param allowedIds IDs to count, in any order; empty means every tag. Pass
     *                   {@code FieldTags.forZone(zone, alliance)} to count only the cluster the
     *                   robot can actually see. A fresh array per call is fine: the loop is over
     *                   the handful of fiducials in one frame.
     */
    public int getTagCount(int... allowedIds) {
        if (lastResult == null) {
            return 0;
        }
        List<LLResultTypes.FiducialResult> fiducials = lastResult.getFiducialResults();
        if (fiducials == null) {
            return 0;
        }
        if (allowedIds == null || allowedIds.length == 0) {
            return lastTagCount;
        }
        int count = 0;
        for (LLResultTypes.FiducialResult r : fiducials) {
            if (isAllowed(r.getFiducialId(), allowedIds)) {
                count++;
            }
        }
        return count;
    }

    /**
     * True when the most recent frame had at least {@code minTags} AprilTags.
     *
     * @param minTags   number of tags required
     * @param allowedIds IDs to count; empty means every tag
     */
    public boolean seesTags(int minTags, int... allowedIds) {
        return getTagCount(allowedIds) >= minTags;
    }

    /**
     * TIP DETECTION: true when the HIVE is tipped: at least {@link #TIPPED_MIN_TAGS} tags from the
     * allowed set are visible, i.e. the camera sees more than one CELL face.
     *
     * <p>Reads a fresh Limelight frame on every call, unlike {@link #getTagCount(int...)}, which
     * reports whichever frame {@link #relocalize()} / {@link #getLimelightPose()} last polled.
     * Callers that only need the tip state never have to poll the camera themselves, and nothing
     * is polled unless this is called.
     *
     * <p>Returns false when there is no usable frame (invalid, wrong pipeline, stale), so a dropped
     * or frozen camera cannot latch this true.
     *
     * @param allowedIds the tag set that belongs to this HIVE, e.g.
     *                   {@code FieldTags.forZone(zone, alliance)}; empty means any tag counts
     * @return true if the HIVE reads as tipped in a frame captured by this call
     */
    public boolean isTipped(int... allowedIds) {
        LLResult result = pollResult();
        if (result == null || result.getFiducialResults() == null) {
            return false;
        }
        int count = 0;
        for (LLResultTypes.FiducialResult r : result.getFiducialResults()) {
            if (isAllowed(r.getFiducialId(), allowedIds) && ++count >= TIPPED_MIN_TAGS) {
                return true;
            }
        }
        return false;
    }

    /** AprilTags the Limelight actually used in the last botpose solve (0 if no solve ran). */
    public int getBotposeTagCount() {
        return lastResult == null ? 0 : lastResult.getBotposeTagCount();
    }

    /** Limelight's validity flag for the most recent frame (its "v" field). */
    public boolean isResultValid() {
        return lastResult != null && lastResult.isValid();
    }

    /**
     * Time since the Control Hub parsed the most recent result, ms. This is not the camera capture
     * age: the poller re-parses every ~10 ms, so a frozen pipeline can still look fresh.
     * Returns -1 before the first frame.
     */
    public long getResultAgeMs() {
        return lastResult == null ? -1 : lastResult.getStaleness();
    }

    /** Pipeline index reported by the most recent frame, or -1 before the first frame. */
    public int getLastPipelineIndex() {
        return lastResult == null ? -1 : lastResult.getPipelineIndex();
    }

    /**
     * IDs of the AprilTags in the most recent frame, in Limelight order.
     *
     * @param allowedIds IDs to report; empty means every tag
     * @return the matching IDs, empty if none
     */
    public List<Integer> getTagIds(int... allowedIds) {
        List<Integer> ids = new ArrayList<>();
        if (lastResult == null || lastResult.getFiducialResults() == null) return ids;
        for (LLResultTypes.FiducialResult r : lastResult.getFiducialResults()) {
            if (isAllowed(r.getFiducialId(), allowedIds)) {
                ids.add(r.getFiducialId());
            }
        }
        return ids;
    }

    /**
     * Polls the Limelight once and caches the frame. Use before {@link #getTagCount(int...)} or
     * {@link #debugTelemetry(Telemetry, int...)} when nothing else polls (e.g. a driver mode).
     */
    public void pollLimelight() {
        pollResult();
    }

    /**
     * Pauses Limelight polling, e.g. after a one-shot tip check. The last frame stays cached (and
     * gets staler), so {@link #isTipped(int...)} / {@link #getLimelightPose()} will start it again.
     */
    public void pauseLimelight() {
        limelight.pause();
        limelightActive = false;
    }

    /**
     * Adds a "Limelight:" debug section from the most recently polled frame. Call
     * {@link #pollLimelight()} (or {@link #getLimelightPose()} / {@link #isTipped(int...)}) first
     * or the values describe no frame. Pass the allowed tag set to also show the filtered count.
     */
    public void debugTelemetry(Telemetry tel, int... allowedIds) {
        tel.addLine("Limelight:");
        tel.addData("Tags seen: ", getTagCount());
        tel.addData("Tags used (botpose): ", getBotposeTagCount());
        tel.addData("Tag IDs: ", getTagIds());
        if (allowedIds != null && allowedIds.length > 0) {
            tel.addData("Tags allowed: ", getTagCount(allowedIds));
            tel.addData("Allowed IDs seen: ", getTagIds(allowedIds));
        }
        tel.addData("Valid / MT2: ", isResultValid() + " / " + hasMt2Result());
        tel.addData("Pipeline / age (ms): ", getLastPipelineIndex() + " / " + getResultAgeMs());
        tel.addLine();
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
}