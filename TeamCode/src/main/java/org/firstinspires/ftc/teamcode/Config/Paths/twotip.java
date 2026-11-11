package org.firstinspires.ftc.teamcode.Config.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.CompoundPath;

import org.firstinspires.ftc.teamcode.Config.Robot;


public class twotip {
    private Follower follow;
    private final PoseFactory p = PoseFactory.degrees(); // add this

   // public Pose shootpreloadPose = new Pose(58,78,Math.toRadians(230));
    public final Pose startPose = p.of(55.7564, 7.4714, 180);
    private final Pose preloadtogarden = p.of(10.9, 7, 183);
    private final Pose preloadtogardenControl1 =p.of(50.3392, 10.2256, 0);
    private final Pose gardentohpflower = p.of(46, 118, 90);
    private final Pose gardentohpflowerControl1 = p.of(28.826, 27.3092, 0);
    private final Pose gardentohpflowerControl2 = p.of(18, 90, 0);
    private final Pose intakehpflower = p.of(46.675, 125.1, 90);
    private final Pose intakehpflowerControl1 = p.of(47.7207, 120.7789, 0);
    private final Pose togardenflower = p.of(14, 47.4985, 180);
    private final Pose togardenflowerControl1 = p.of(18.1491, 85.8628, 0);
    private final Pose togardenflowerControl2 = p.of(36.9134, 38.1343, 0);
    private final Pose depogardenflower = p.of(35.5899, 120, 90);
    private final Pose park = p.of(15, 92.1, -90);

    public Path preloadtogarden() {
        return curve(startPose, preloadtogardenControl1, preloadtogarden).linear(startPose, preloadtogarden).with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    public Path gardentoHPflower() {
        return curve(preloadtogarden, gardentohpflowerControl1,gardentohpflowerControl2, gardentohpflower).linear(preloadtogarden, gardentohpflower);
    }

    public Path intakeHPflower() {
        return curve(gardentohpflower, intakehpflowerControl1, intakehpflower).constant(intakehpflower).with(Constants.foresightConfig.maxPathSpeed.at(0.9));
    }

    public Path togardenflower() {
        return Paths.curve(intakehpflower, togardenflowerControl1, togardenflowerControl2, togardenflower).linear(intakehpflower, togardenflower);
    }

    public Path depogardenflower() {
        return line(togardenflower, depogardenflower).reverseTangent();
    }

    public Path park() {
        return line(depogardenflower, park).constant(park);
    }


   // private final Pose flowerPose = p.of(24, 24, 0);

    private int index = 0;
    private static final int PATH_COUNT = 7;

    public twotip(Robot r) {
        this.follow = r.f;
        index = 0;
    }

//    public Path preloadtoflower(){
//      return curve(startPose,flowerPose).linear(startPose,flowerPose);
//    }
//




    public Path next() {
        switch (index++) {
            case 0: return preloadtogarden();
            case 1: return gardentoHPflower();
            case 2: return intakeHPflower();
            case 3: return togardenflower();
            case 4: return depogardenflower();
            case 5: return park();
            case 6: return null;




            // Leave code below

            default: return null;
        }
    }

    public boolean hasNext() {return  index < PATH_COUNT; }

    public void reset() {index = 0; }

}
