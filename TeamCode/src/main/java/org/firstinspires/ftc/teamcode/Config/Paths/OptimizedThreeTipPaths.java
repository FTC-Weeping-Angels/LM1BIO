package org.firstinspires.ftc.teamcode.Config.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/** Path sequence for the optimized three tip autonomous. */
public class OptimizedThreeTipPaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose startPose = poseFactory.of(38.2271, 8.85, 180);
    private final Pose preloadToShoot1 = poseFactory.of(36.9622, 14.7959, 180);
    private final Pose shoot1ToGardenStart = poseFactory.of(36.9622, 14.7959, 180);
    private final Pose shoot1ToGarden = poseFactory.of(8.0615, 8.8649, 180);
    private final Pose shoot1ToGardenControl1 = poseFactory.of(33.7977, 9.6533, 0);
    private final Pose gardenToShoot2 = poseFactory.of(34.9524, 22.0424, 265);
    private final Pose gardenToShoot2Segment1Heading = poseFactory.of(34.9524, 22.0424, 180);
    private final Pose gardenToShoot2Segment2Start = poseFactory.of(34.9524, 22.0424, 180);
    private final Pose gardenToShoot2Segment2End = poseFactory.of(34.9524, 22.0424, 265);
    private final Pose shoot2ToCrossShoot3 = poseFactory.of(45.1836, 118.8964, -137.1353);
    private final Pose shoot2ToCrossShoot3Control1 = poseFactory.of(28.7521, 103.6462, 0);
    private final Pose shoot3ToFlowerShoot4 = poseFactory.of(46.7, 129.3, 90);
    private final Pose shoot3ToFlowerShoot4Control1 = poseFactory.of(46.6812, 110.3445, 0);
    private final Pose shoot4ToAlliance = poseFactory.of(8.6, 135.5, 180);
    private final Pose shoot4ToAllianceControl1 = poseFactory.of(41.3156, 109.2747, 0);
    private final Pose shoot4ToAllianceControl2 = poseFactory.of(42.3979, 136.1143, 0);
    private final Pose shoot4ToAllianceSegment1Start = poseFactory.of(8.6, 135.5, 90);
    private final Pose shoot4ToAllianceSegment1End = poseFactory.of(8.6, 135.5, 180);
    private final Pose shoot4ToAllianceSegment2Heading = poseFactory.of(8.6, 135.5, 180);
    private final Pose allianceToBack1Shoot5 = poseFactory.of(34.5838, 124.7106, 87);
    private final Pose allianceToBack1Shoot5Segment1Heading = poseFactory.of(34.5838, 124.7106, 180);
    private final Pose allianceToBack1Shoot5Segment2Start = poseFactory.of(34.5838, 124.7106, 180);
    private final Pose allianceToBack1Shoot5Segment2End = poseFactory.of(34.5838, 124.7106, 87);
    private final Pose back1Shoot5ToShoot6 = poseFactory.of(35.3947, 22.1863, 99.9451);
    private final Pose back1Shoot5ToShoot6Control1 = poseFactory.of(33.1967, 34.7221, 0);
    private final Pose shoot6ToFlower2 = poseFactory.of(14.3, 47.2267, 180);
    private final Pose shoot6ToFlower2Control1 = poseFactory.of(22.6479, 49.9063, 0);
    private final Pose shoot6ToFlower2Segment1Start = poseFactory.of(14.3, 47.2267, 110);
    private final Pose shoot6ToFlower2Segment1End = poseFactory.of(14.3, 47.2267, 180);
    private final Pose shoot6ToFlower2Segment2Heading = poseFactory.of(14.3, 47.2267, 180);
    private final Pose flower2ToShoot7Start = poseFactory.of(14.3, 47.2267, 180);
    private final Pose flower2ToShoot7 = poseFactory.of(34.9416, 21.6947, 120);
    private final Pose shoot7ToPark = poseFactory.of(11.6624, 91.9229, 108.3393);

    private int index = 0;
    private static final int PATH_COUNT = 11;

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
        return Paths.curve(gardenToShoot2, shoot2ToCrossShoot3Control1, shoot2ToCrossShoot3)
                .heading(Interpolator.piecewise()
                        .until(1, Interpolator.tangent.reverse()));
    }

    public Path shoot3ToFlowerShoot4() {
        return Paths.curve(shoot2ToCrossShoot3, shoot3ToFlowerShoot4Control1, shoot3ToFlowerShoot4)
                .constant(shoot3ToFlowerShoot4);
    }

    public Path shoot4ToAlliance() {
        return Paths.curve(shoot3ToFlowerShoot4, shoot4ToAllianceControl1,
                shoot4ToAllianceControl2, shoot4ToAlliance)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(
                                shoot4ToAllianceSegment1Start, shoot4ToAllianceSegment1End))
                        .until(1, Interpolator.constant(shoot4ToAllianceSegment2Heading)));
    }

    public Path allianceToBack1Shoot5() {
        return Paths.line(shoot4ToAlliance, allianceToBack1Shoot5)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.constant(allianceToBack1Shoot5Segment1Heading))
                        .until(1, Interpolator.linear(
                                allianceToBack1Shoot5Segment2Start,
                                allianceToBack1Shoot5Segment2End)));
    }

    public Path back1Shoot5ToShoot6() {
        return Paths.curve(allianceToBack1Shoot5,
                back1Shoot5ToShoot6Control1, back1Shoot5ToShoot6).reverseTangent();
    }

    public Path shoot6ToFlower2() {
        return Paths.curve(back1Shoot5ToShoot6,
                shoot6ToFlower2Control1, shoot6ToFlower2)
                .heading(Interpolator.piecewise()
                        .until(0.5, Interpolator.linear(
                                shoot6ToFlower2Segment1Start,
                                shoot6ToFlower2Segment1End))
                        .until(1, Interpolator.constant(shoot6ToFlower2Segment2Heading)));
    }

    public Path flower2ToShoot7() {
        return Paths.line(flower2ToShoot7Start, flower2ToShoot7)
                .linear(flower2ToShoot7Start, flower2ToShoot7);
    }

    public Path shoot7ToPark() {
        return Paths.line(flower2ToShoot7, shoot7ToPark).tangent();
    }

    public Path next() {
        switch (index++) {
            case 0: return preloadToShoot1();
            case 1: return shoot1ToGarden();
            case 2: return gardenToShoot2();
            case 3: return shoot2ToCrossShoot3();
            case 4: return shoot3ToFlowerShoot4();
            case 5: return shoot4ToAlliance();
            case 6: return allianceToBack1Shoot5();
            case 7: return back1Shoot5ToShoot6();
            case 8: return shoot6ToFlower2();
            case 9: return flower2ToShoot7();
            case 10: return shoot7ToPark();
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
