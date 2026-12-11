package org.firstinspires.ftc.teamcode.Config.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/** Paths used by the threetip autonomous. */
public class ThreetipPaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(38.2271, 8.85, 180);
    private final Pose preloadToShoot1 = poseFactory.of(36.9622, 14.7959, 180);
    private final Pose shoot1ToGardenStart = poseFactory.of(36.9622, 14.7959, 180);
    private final Pose shoot1ToGarden = poseFactory.of(8.0615, 8.8919, 180);
    private final Pose shoot1ToGardenControl1 = poseFactory.of(33.7977, 9.6533, 0);
    private final Pose gardenToShoot2 = poseFactory.of(36.9192, 14.8374, 85);
    private final Pose gardenToShoot2Segment1Heading = poseFactory.of(36.9192, 14.8374, 180);
    private final Pose gardenToShoot2Segment2Start = poseFactory.of(36.9192, 14.8374, 180);
    private final Pose gardenToShoot2Segment2End = poseFactory.of(36.9192, 14.8374, 85);
    private final Pose shoot2ToCrossShoot3 = poseFactory.of(38.9841, 122.7741, 86.1006);
    private final Pose shoot2ToCrossShoot3Control1 = poseFactory.of(33.4095, 40.9891, 0);
    private final Pose shoot3ToFlower = poseFactory.of(46.9413, 128.4, 90);
    private final Pose shoot3ToFlowerControl1 = poseFactory.of(47.8477, 118.1526, 0);
    private final Pose flowerToBackShoot4 = poseFactory.of(38.7327, 122.9992, 90);
    private final Pose back4ToAlliance = poseFactory.of(7.946, 135.6, 180);
    private final Pose back4ToAllianceControl1 = poseFactory.of(36.545, 126.702, 0);
    private final Pose back4ToAllianceControl2 = poseFactory.of(35.8385, 136.2678, 0);
    private final Pose allianceToBack2 = poseFactory.of(30.6248, 127.4964, 112);
    private final Pose allianceToBack2Segment1Heading = poseFactory.of(30.6248, 127.4964, 180);
    private final Pose allianceToBack2Segment2Start = poseFactory.of(30.6248, 127.4964, 180);
    private final Pose allianceToBack2Segment2End = poseFactory.of(30.6248, 127.4964, 112);
    private final Pose back2ToShoot5 = poseFactory.of(36.9418, 17, 110.0467);
    private final Pose back2ToShoot5Control1 = poseFactory.of(38.2808, 103.8859, 0);
    private final Pose back2ToShoot5Control2 = poseFactory.of(30.6843, 34.1487, 0);
    private final Pose shoot5ToAlign2 = poseFactory.of(24.69, 44.6194, 136.5809);
    private final Pose shoot5ToAlign2Control1 = poseFactory.of(31.7645, 37.9248, 0);
    private final Pose align2ToFlower2 = poseFactory.of(15.9, 47.7389, 180);
    private final Pose align2ToFlower2Control1 = poseFactory.of(18.7078, 49.0474, 0);
    private final Pose flower2ToShoot6Start = poseFactory.of(15.9, 47.7389, 180);
    private final Pose flower2ToShoot6 = poseFactory.of(37.1628, 15.1183, 120);
    private final Pose shoot6ToPark = poseFactory.of(11.417, 92.4263, 108.4193);

    private int index = 0;
    private static final int PATH_COUNT = 13;

    public Path preloadToShoot1() {
        return Paths.line(startPose, preloadToShoot1).constant(preloadToShoot1);
    }

    public Path shoot1ToGarden() {
        return Paths.curve(shoot1ToGardenStart, shoot1ToGardenControl1, shoot1ToGarden)
                .linear(shoot1ToGardenStart, shoot1ToGarden);
    }

    public Path gardenToShoot2() {
        return Paths.line(shoot1ToGarden, gardenToShoot2)
                .heading(Interpolator.piecewise()
                        .until(0.6749, Interpolator.constant(gardenToShoot2Segment1Heading))
                        .until(1, Interpolator.linear(
                                gardenToShoot2Segment2Start, gardenToShoot2Segment2End)));
    }

    public Path shoot2ToCrossShoot3() {
        return Paths.curve(gardenToShoot2, shoot2ToCrossShoot3Control1, shoot2ToCrossShoot3).tangent();
    }

    public Path shoot3ToFlower() {
        return Paths.curve(shoot2ToCrossShoot3, shoot3ToFlowerControl1, shoot3ToFlower)
                .constant(shoot3ToFlower);
    }

    public Path flowerToBackShoot4() {
        return Paths.line(shoot3ToFlower, flowerToBackShoot4).constant(flowerToBackShoot4);
    }

    public Path back4ToAlliance() {
        return Paths.curve(flowerToBackShoot4, back4ToAllianceControl1, back4ToAllianceControl2, back4ToAlliance)
                .constant(back4ToAlliance);
    }

    public Path allianceToBack2() {
        return Paths.line(back4ToAlliance, allianceToBack2)
                .heading(Interpolator.piecewise()
                        .until(0.6814, Interpolator.constant(allianceToBack2Segment1Heading))
                        .until(1, Interpolator.linear(
                                allianceToBack2Segment2Start, allianceToBack2Segment2End)));
    }

    public Path back2ToShoot5() {
        return Paths.curve(allianceToBack2, back2ToShoot5Control1, back2ToShoot5Control2, back2ToShoot5)
                .reverseTangent();
    }

    public Path shoot5ToAlign2() {
        return Paths.curve(back2ToShoot5, shoot5ToAlign2Control1, shoot5ToAlign2).tangent();
    }

    public Path align2ToFlower2() {
        return Paths.curve(shoot5ToAlign2, align2ToFlower2Control1, align2ToFlower2)
                .constant(align2ToFlower2);
    }

    public Path flower2ToShoot6() {
        return Paths.line(flower2ToShoot6Start, flower2ToShoot6)
                .linear(flower2ToShoot6Start, flower2ToShoot6);
    }

    public Path shoot6ToPark() {
        return Paths.line(flower2ToShoot6, shoot6ToPark).tangent();
    }

    public Path next() {
        switch (index++) {
            case 0: return preloadToShoot1();
            case 1: return shoot1ToGarden();
            case 2: return gardenToShoot2();
            case 3: return shoot2ToCrossShoot3();
            case 4: return shoot3ToFlower();
            case 5: return flowerToBackShoot4();
            case 6: return back4ToAlliance();
            case 7: return allianceToBack2();
            case 8: return back2ToShoot5();
            case 9: return shoot5ToAlign2();
            case 10: return align2ToFlower2();
            case 11: return flower2ToShoot6();
            case 12: return shoot6ToPark();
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
