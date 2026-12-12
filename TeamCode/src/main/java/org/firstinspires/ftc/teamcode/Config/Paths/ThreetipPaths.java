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
    private final Pose gardenToCrossShoot3 = poseFactory.of(49.7742, 126.9728, 55.397);
    private final Pose gardenToCrossShoot3Control1 = poseFactory.of(33.228, 40.2063, 0);
    private final Pose gardenToCrossShoot3Control2 = poseFactory.of(35.8159, 106.7413, 0);
    private final Pose gardenToCrossShoot3Segment1Heading = poseFactory.of(49.7742, 126.9728, 180);
    private final Pose shoot3ToFlowerShoot4 = poseFactory.of(46.9413, 128.4, 90);
    private final Pose shoot3ToFlowerShoot4Control1 = poseFactory.of(48.4696, 112.8074, 0);
    private final Pose flowerShoot4ToAlliance = poseFactory.of(8.0063, 136.1, 180);
    private final Pose flowerShoot4ToAllianceControl1 = poseFactory.of(48.8929, 106.8542, 0);
    private final Pose flowerShoot4ToAllianceControl2 = poseFactory.of(35.8132, 136.5, 0);
    private final Pose flowerShoot4ToAllianceSegment1Start = poseFactory.of(8.0063, 136.1, 90);
    private final Pose flowerShoot4ToAllianceSegment1End = poseFactory.of(8.0063, 136.1, 180);
    private final Pose flowerShoot4ToAllianceSegment2Heading = poseFactory.of(8.0063, 136.1, 180);
    private final Pose allianceToBack2 = poseFactory.of(39.1687, 127.5829, 125);
    private final Pose allianceToBack2Segment1Heading = poseFactory.of(39.1687, 127.5829, 180);
    private final Pose allianceToBack2Segment2Start = poseFactory.of(39.1687, 127.5829, 180);
    private final Pose allianceToBack2Segment2End = poseFactory.of(39.1687, 127.5829, 125);
    private final Pose back2ToShoot5 = poseFactory.of(44.9373, 16.8063, 129.4155);
    private final Pose back2ToShoot5Control1 = poseFactory.of(38.2808, 103.8859, 0);
    private final Pose back2ToShoot5Control2 = poseFactory.of(30.6843, 34.1487, 0);
    private final Pose shoot5ToFlower2 = poseFactory.of(15.9, 47.7389, 180);
    private final Pose shoot5ToFlower2Control1 = poseFactory.of(21.5368, 52.1732, 0);
    private final Pose shoot5ToFlower2Segment1Start = poseFactory.of(15.9, 47.7389, 110);
    private final Pose shoot5ToFlower2Segment1End = poseFactory.of(15.9, 47.7389, 180);
    private final Pose shoot5ToFlower2Segment2Heading = poseFactory.of(15.9, 47.7389, 180);
    private final Pose flower2ToShoot6Start = poseFactory.of(15.9, 47.7389, 180);
    private final Pose flower2ToShoot6 = poseFactory.of(44.5191, 17.1592, 120);
    private final Pose shoot6ToPark = poseFactory.of(15.3636, 93.4935, 110.9041);

    private int index = 0;
    private static final int PATH_COUNT = 10;

    public Path preloadToShoot1() {
        return Paths.line(startPose, preloadToShoot1).constant(preloadToShoot1);
    }

    public Path shoot1ToGarden() {
        return Paths.curve(shoot1ToGardenStart, shoot1ToGardenControl1, shoot1ToGarden)
                .linear(shoot1ToGardenStart, shoot1ToGarden);
    }

    public Path gardenToCrossShoot3() {
        return Paths.curve(shoot1ToGarden, gardenToCrossShoot3Control1,
                gardenToCrossShoot3Control2, gardenToCrossShoot3)
                .heading(Interpolator.piecewise()
                        .until(0.3, Interpolator.constant(gardenToCrossShoot3Segment1Heading))
                        .until(1, Interpolator.tangent));
    }

    public Path shoot3ToFlowerShoot4() {
        return Paths.curve(gardenToCrossShoot3, shoot3ToFlowerShoot4Control1, shoot3ToFlowerShoot4)
                .constant(shoot3ToFlowerShoot4);
    }

    public Path flowerShoot4ToAlliance() {
        return Paths.curve(shoot3ToFlowerShoot4, flowerShoot4ToAllianceControl1,
                flowerShoot4ToAllianceControl2, flowerShoot4ToAlliance)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(
                                flowerShoot4ToAllianceSegment1Start,
                                flowerShoot4ToAllianceSegment1End))
                        .until(1, Interpolator.constant(flowerShoot4ToAllianceSegment2Heading)));
    }

    public Path allianceToBack2() {
        return Paths.line(flowerShoot4ToAlliance, allianceToBack2)
                .heading(Interpolator.piecewise()
                        .until(0.6635, Interpolator.constant(allianceToBack2Segment1Heading))
                        .until(1, Interpolator.linear(
                                allianceToBack2Segment2Start, allianceToBack2Segment2End)));
    }

    public Path back2ToShoot5() {
        return Paths.curve(allianceToBack2, back2ToShoot5Control1,
                back2ToShoot5Control2, back2ToShoot5).reverseTangent();
    }

    public Path shoot5ToFlower2() {
        return Paths.curve(back2ToShoot5, shoot5ToFlower2Control1, shoot5ToFlower2)
                .heading(Interpolator.piecewise()
                        .until(0.8003, Interpolator.linear(
                                shoot5ToFlower2Segment1Start, shoot5ToFlower2Segment1End))
                        .until(1, Interpolator.constant(shoot5ToFlower2Segment2Heading)));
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
            case 2: return gardenToCrossShoot3();
            case 3: return shoot3ToFlowerShoot4();
            case 4: return flowerShoot4ToAlliance();
            case 5: return allianceToBack2();
            case 6: return back2ToShoot5();
            case 7: return shoot5ToFlower2();
            case 8: return flower2ToShoot6();
            case 9: return shoot6ToPark();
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
