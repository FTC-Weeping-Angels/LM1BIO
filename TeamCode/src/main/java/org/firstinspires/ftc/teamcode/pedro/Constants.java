package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Config.HardwareConfig;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(HardwareConfig.LF_NAME);
        c.frontRightName.set(HardwareConfig.RF_NAME);
        c.backLeftName.set(HardwareConfig.LB_NAME);
        c.backRightName.set(HardwareConfig.RB_NAME);
        c.frontLeftDirection.set(HardwareConfig.LF_DIRECTION);
        c.frontRightDirection.set(HardwareConfig.RF_DIRECTION);
        c.backLeftDirection.set(HardwareConfig.LB_DIRECTION);
        c.backRightDirection.set(HardwareConfig.RB_DIRECTION);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(HardwareConfig.PINPOINT_NAME);
        c.podType.set(HardwareConfig.PINPOINT_POD);
        c.xPodOffset.set(HardwareConfig.PINPOINT_X_OFFSET_IN);
        c.yPodOffset.set(HardwareConfig.PINPOINT_Y_OFFSET_IN);
        c.xPodDirection.set(HardwareConfig.PINPOINT_X_DIRECTION);
        c.yPodDirection.set(HardwareConfig.PINPOINT_Y_DIRECTION);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.39836402574283325);
                Controller secondaryTranslationalForward = Controller.proportional(0.1471848630291668);
                Controller primaryTranslationalLateral = Controller.proportional(0.9546558152124381);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3527198148478098);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013875874558913915));
                c.brake.set(Controller.proportionalFeedforward(0.011794493375076827));

                c.headingFeedback.set(Controller.proportional(6.324276579192287));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.050139818644226807, 0.004846436502129578));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11164520815918412, 0.07157669730079404));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013307674057139458, 0.0016996957573086175));

                c.maxAchievableForwardVelocity.set(71.08691209635171);
                c.maxAchievableStrafeVelocity.set(54.48768294461288);
                c.naturalForwardDeceleration.set(30.922065692522096);
                c.naturalStrafeDeceleration.set(67.9566528998723);
            }
    );

}
