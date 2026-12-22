package org.firstinspires.ftc.teamcode.Util;

import com.seattlesolvers.solverslib.geometry.Pose2d;

public final class CustomMaths {
    private CustomMaths() {
    }

    /** FTC centered field frame (inches, CW heading) -> Pedro frame (CCW heading). */
    public static Pose2d fieldToPedro(Pose2d p) {
        return new Pose2d(
                p.getY() + RobotConstants.LIMELIGHT_FIELD_ORIGIN_X_IN,
                RobotConstants.LIMELIGHT_FIELD_ORIGIN_Y_IN - p.getX(),
                p.getHeading() - Math.PI / 2);
    }

    /** Pedro frame (CCW heading) -> FTC centered field frame (inches, CW heading). */
    public static Pose2d pedroToField(Pose2d p) {
        return new Pose2d(
                RobotConstants.LIMELIGHT_FIELD_ORIGIN_Y_IN - p.getY(),
                p.getX() - RobotConstants.LIMELIGHT_FIELD_ORIGIN_X_IN,
                p.getHeading() + Math.PI / 2);
    }
}
