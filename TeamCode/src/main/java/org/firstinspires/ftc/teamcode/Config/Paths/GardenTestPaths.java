package org.firstinspires.ftc.teamcode.Config.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/** Paths for the movement and turret-tracking autonomous. */
public class GardenTestPaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(39.5, 10.8, 270);
    private final Pose preloadShoot1ToGarden = poseFactory.of(7.0926, 10.4455, 270);
    private final Pose preloadShoot1ToGardenControl1 = poseFactory.of(7.5184, 31.4342, 0);
    private final Pose gardenToShoot2 = poseFactory.of(37.1159, 20.3837, 85);
    private final Pose gardenToShoot2Segment1Heading = poseFactory.of(37.1159, 20.3837, 270);
    private final Pose gardenToShoot2Segment2Start = poseFactory.of(37.1159, 20.3837, -90);
    private final Pose gardenToShoot2Segment2End = poseFactory.of(37.1159, 20.3837, 85);
    private final Pose shoot2ToCross = poseFactory.of(38.2689, 121.9106, 86.5634);
    private final Pose shoot2ToCrossControl1 = poseFactory.of(33.4095, 40.9891, 0);
    private final Pose crossToShoot3 = poseFactory.of(46.8484, 117.9734, 90);
    private final Pose shoot3ToFlowerShoot4 = poseFactory.of(46.9413, 128, 90);
    private final Pose shoot4ToBack = poseFactory.of(46.887, 121.6613, 90);
    private final Pose backToAlliance = poseFactory.of(26.4, 133.2199, 180);
    private final Pose backToAllianceControl1 = poseFactory.of(36.545, 126.702, 0);
    private final Pose backToAllianceControl2 = poseFactory.of(36.0426, 134.0303, 0);
    private final Pose allianceToBack2 = poseFactory.of(33.7423, 127.0188, 180);
    private final Pose back2ToShoot5 = poseFactory.of(37.3067, 20.3542, 90.5881);
    private final Pose back2ToShoot5Control1 = poseFactory.of(36.4954, 99.3991, 0);
    private final Pose shoot5ToPark = poseFactory.of(10.3598, 91.0844, 110.8559);

    private int index = 0;
    private static final int PATH_COUNT = 10;

    public Path preloadShoot1ToGarden() {
        return com.pedropathing.api.Paths.curve(startPose, preloadShoot1ToGardenControl1, preloadShoot1ToGarden)
                .linear(startPose, preloadShoot1ToGarden);
    }

    public Path gardenToShoot2() {
        return com.pedropathing.api.Paths.line(preloadShoot1ToGarden, gardenToShoot2)
                .heading(Interpolator.piecewise()
                        .until(0.6749, Interpolator.constant(gardenToShoot2Segment1Heading))
                        .until(1, Interpolator.linear(gardenToShoot2Segment2Start, gardenToShoot2Segment2End)));
    }

    public Path shoot2ToCross() {
        return com.pedropathing.api.Paths.curve(gardenToShoot2, shoot2ToCrossControl1, shoot2ToCross).tangent();
    }

    public Path crossToShoot3() {
        return com.pedropathing.api.Paths.line(shoot2ToCross, crossToShoot3).constant(crossToShoot3);
    }

    public Path shoot3ToFlowerShoot4() {
        return com.pedropathing.api.Paths.line(crossToShoot3, shoot3ToFlowerShoot4).constant(shoot3ToFlowerShoot4);
    }

    public Path shoot4ToBack() {
        return com.pedropathing.api.Paths.line(shoot3ToFlowerShoot4, shoot4ToBack).constant(shoot4ToBack);
    }

    public Path backToAlliance() {
        return com.pedropathing.api.Paths.curve(shoot4ToBack, backToAllianceControl1, backToAllianceControl2, backToAlliance)
                .constant(backToAlliance);
    }

    public Path allianceToBack2() {
        return com.pedropathing.api.Paths.line(backToAlliance, allianceToBack2).constant(allianceToBack2);
    }

    public Path back2ToShoot5() {
        return com.pedropathing.api.Paths.curve(allianceToBack2, back2ToShoot5Control1, back2ToShoot5).reverseTangent();
    }

    public Path shoot5ToPark() {
        return com.pedropathing.api.Paths.line(back2ToShoot5, shoot5ToPark).tangent();
    }

    public Path next() {
        switch (index++) {
            case 0: return preloadShoot1ToGarden();
            case 1: return gardenToShoot2();
            case 2: return shoot2ToCross();
            case 3: return crossToShoot3();
            case 4: return shoot3ToFlowerShoot4();
            case 5: return shoot4ToBack();
            case 6: return backToAlliance();
            case 7: return allianceToBack2();
            case 8: return back2ToShoot5();
            case 9: return shoot5ToPark();
            default: return null;
        }
    }

    public boolean hasNext() {
        return index < PATH_COUNT;
    }

    public void reset() {
        index = 0;
    }
}
