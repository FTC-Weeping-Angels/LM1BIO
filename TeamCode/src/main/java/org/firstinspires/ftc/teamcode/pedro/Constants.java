package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return null;
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lb");
        c.backRightName.set("rb");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.1206007829801305);
        c.yPodOffset.set(-5.435134407103531);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4193996873216564);
                Controller secondaryTranslationalForward = Controller.proportional(0.1549569778993125);
                Controller primaryTranslationalLateral = Controller.proportional(0.6783452499654845);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2506304441433413);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01329228829120659));
                c.brake.set(Controller.proportionalFeedforward(0.0112984450475256));

                c.headingFeedback.set(Controller.proportional(7.777792032846216));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05919188353569228, 0.0033705293830098722));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09021080106302747, 0.05702362811776031));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016966810621552282, 0.0018566234444125519));

                c.maxAchievableForwardVelocity.set(73.90489446306633);
                c.maxAchievableStrafeVelocity.set(57.007982247949556);
                c.naturalForwardDeceleration.set(31.588767210396025);
                c.naturalStrafeDeceleration.set(68.47053719561815);
            }
    );


}