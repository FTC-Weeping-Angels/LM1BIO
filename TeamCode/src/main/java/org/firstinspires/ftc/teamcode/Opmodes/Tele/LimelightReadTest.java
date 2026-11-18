package org.firstinspires.ftc.teamcode.Opmodes.Tele;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Localizer;
import org.firstinspires.ftc.teamcode.Config.Subsystems.Turret;

@Config
@TeleOp(name = "Limelight Read Test", group = "Testing")
public class LimelightReadTest extends LinearOpMode {
    // Camera pose relative to robot center (inches, degrees), tunable in Dashboard
    public static double CAM_X_IN = 0;
    public static double CAM_Y_IN = 0;
    public static double CAM_YAW_DEG = 0;

    @Override
    public void runOpMode() {
        Turret turret = new Turret(hardwareMap, true);
        turret.setMode(Turret.Mode.fixed);
        turret.setTargetDegrees(0);

        Localizer localizer = new Localizer(hardwareMap);

        boolean previousSquare = false;
        boolean previousCircle = false;

        while (!opModeIsActive() && opModeInInit()) {
            localizer.initLoop();
            telemetry.addLine("Press play. Turret holds zero, Limelight is read only.");
            telemetry.update();
        }

        localizer.setPipeline(9);

        while (opModeIsActive() && !isStopRequested()) {
            localizer.update();
            localizer.LLoffset(CAM_X_IN, CAM_Y_IN, CAM_YAW_DEG);

            if (gamepad1.square && !previousSquare) {
                localizer.setPose(63, 133, Math.toRadians(-90));
            }
            if (gamepad1.circle && !previousCircle) {
                localizer.setPose(59.5, 8.2, Math.toRadians(90));
            }
            previousSquare = gamepad1.square;
            previousCircle = gamepad1.circle;

            turret.setTargetDegrees(0);
            turret.update();

            // Everything below is in the Pedro frame (inches, heading in degrees CCW from +X).
            Pose pp = localizer.getPose();
            telemetry.addData("Pinpoint x (in)", "%.2f", pp.x());
            telemetry.addData("Pinpoint y (in)", "%.2f", pp.y());
            telemetry.addData("Pinpoint heading (deg)", "%.2f", Math.toDegrees(pp.heading()));

            Pose ll = localizer.getLimelightPose();
            if (ll != null) {
                double llHeadingDeg = Math.toDegrees(ll.heading());
                telemetry.addData("Limelight x (in)", "%.2f", ll.x());
                telemetry.addData("Limelight y (in)", "%.2f", ll.y());
                telemetry.addData("Limelight heading (deg)", "%.2f", llHeadingDeg);
                telemetry.addData("dX (LL - Pinpoint, in)", "%.2f", ll.x() - pp.x());
                telemetry.addData("dY (LL - Pinpoint, in)", "%.2f", ll.y() - pp.y());
                telemetry.addData("dHeading (LL - Pinpoint, deg)", "%.2f",
                        AngleUnit.normalizeDegrees(llHeadingDeg - Math.toDegrees(pp.heading())));
            } else {
                telemetry.addData("Limelight", "no valid tags");
            }

            telemetry.update();
        }
    }
}