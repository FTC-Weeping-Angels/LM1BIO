package org.firstinspires.ftc.teamcode.Config.Subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class Localizer {
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;
    public boolean pinpointReady = false;
    private int currentPipeline = 0;
    // TODO: add this if I can pause and continue instead of start and stop
    private boolean limelightActive = false;

    private double camX, camY, camYaw; //camera pose relative to robot center (inches, degrees)

    public Localizer(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinpoint.setOffsets(3.1,-6.9,DistanceUnit.INCH);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0); // your AprilTag pipeline index
        limelight.start();
        limelight.pause();
    }

    public void initLoop() {
        if (!pinpointReady) {
            pinpoint.resetPosAndIMU();

            pinpoint.update();
        }
        if (pinpoint.getLoopTime() > 0) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 15, 92.1, AngleUnit.DEGREES, -90));
            if (pinpointReady) {
                pinpoint.update();
            }
            pinpointReady = true;
        }
    }

    public void update() {
        pinpoint.update();
    }

    public void setPose(double x, double y, double headingRad) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, headingRad));
    }

    public void LLoffset(double x, double y, double yaw) {
        camX = x; camY = y; camYaw = yaw;
    }

    public boolean relocalize() {
        double heading = getHeading();
        limelight.updateRobotOrientation(Math.toDegrees(heading) + camYaw);

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getPipelineIndex() != currentPipeline
                || result.getBotposeTagCount() == 0 || result.getStaleness() > 100) {
            return false;
        }

        Pose3D botpose = result.getBotpose_MT2();
        if (botpose == null) return false;

        Position pos = botpose.getPosition().toUnit(DistanceUnit.INCH);

        double c = Math.cos(heading), s = Math.sin(heading);
        setPose(pos.x - (camX * c - camY * s), pos.y - (camX * s + camY * c), heading);
        return true;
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
    public double getAngularVelocity() {
        return pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }
}