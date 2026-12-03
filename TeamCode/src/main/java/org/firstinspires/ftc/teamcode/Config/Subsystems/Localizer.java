package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Util.CustomMaths;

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
    public static double PINPOINT_X_OFFSET_IN = 3.1;
    public static double PINPOINT_Y_OFFSET_IN = -6.514;

    private final CustomMaths maths = new CustomMaths();
    private boolean startPoseSet = false;
    private boolean pinpointReset = false;

    private GoBildaPinpointDriver pinpoint;
    private double appliedPinpointXOffsetIn = Double.NaN;
    private double appliedPinpointYOffsetIn = Double.NaN;
    private Limelight3A limelight;
    public boolean pinpointReady = false;
    private int currentPipeline = 9;
    // TODO: add this if I can pause and continue instead of start and stop
    private boolean limelightActive = false;

    private double camX, camY, camYaw; //camera pose relative to robot center (inches, degrees)

    public Localizer(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
       pinpoint.setOffsets(3.1,-6.8, DistanceUnit.INCH);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(9); // your AprilTag pipeline index: Default: ALL
        limelight.start();
        limelight.pause();
    }

    /** Call every init-loop iteration. Resets Pinpoint once and assigns the start pose once. */
    public void initLoop() {

        if (!pinpointReset) {
            pinpoint.resetPosAndIMU();
            pinpointReset = true;
        }
        pinpoint.update();
        if (!startPoseSet && pinpoint.getLoopTime() > 0) {
            setPose(START_X_IN, START_Y_IN, Math.toRadians(START_HEADING_DEG)); // Pedro frame
            pinpoint.update();
            startPoseSet = true;
            pinpointReady = true;
        }
    }

    public void update() {

        pinpoint.update();
    }

    /** Applies Dashboard-edited Pinpoint pod offsets when their values change. */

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

    /** Sends Pedro heading to the Limelight (FTC frame), returns the latest valid result or null. */
    private LLResult validResult() {
        limelight.updateRobotOrientation(limelightFieldHeadingDeg() + camYaw);

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getPipelineIndex() != currentPipeline
                || result.getBotposeTagCount() == 0 || result.getStaleness() > 100) {
            return null;
        }
        return result;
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

    /** MT2 only. Applies the Limelight position (Pedro) to Pinpoint; keeps Pinpoint's own heading. */
    public boolean relocalize() {
        LLResult result = validResult();
        if (result == null) return false;
        Pose3D mt2 = result.getBotpose_MT2();
        if (mt2 == null) return false;

        Pose p = mt2ToPedro(mt2, getHeading());
        setPose(p.x(), p.y(), getHeading());
        return true;
    }

    /**
     * Read-test pose in Pedro (inches, radians), or null. Position from MT2; heading from MT1
     * (independent of Pinpoint). Not used by relocalize().
     */
    public Pose getLimelightPose() {
        if (!limelightActive) {
            limelight.start();
            limelightActive = true;
        }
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
